//! Multi-channel routing, flow control, queue isolation and recovery.
use aoc_channel::{
    Channel, Config, Control, Controller, Endpoint, Error, Fault, Flow, Id, Invalid, Lane,
    MAX_PACKET, MAX_PAYLOAD, Readiness, Service, Slot, State, Step, Timeouts, Wait, wire::Message,
};
use aoc_channel_model::{Model, ModelConfig};
use hw::{Bound, NopHal, time::ms};
use ipc::Packet;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const HUB: Endpoint = Endpoint {
    service: Service::Chre,
    lane: Lane::Wake,
};
const SENSOR: Endpoint = Endpoint::USF;
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn table<const N: usize>(storage: &mut [[Slot<N>; 5]; 2]) -> [Channel<'_, N>; 2] {
    let [a, b] = storage;
    let flow = Flow::linux(2).unwrap();
    [
        Channel::new(a, flow).unwrap(),
        Channel::new(b, flow).unwrap(),
    ]
}
fn active<'a, 's, const N: usize>(
    channels: &'a mut [Channel<'s, N>],
    buf: &'a mut [u8; MAX_PACKET],
) -> Controller<'a, 's, N> {
    let bound = Bound::new(ms(3), ms(1));
    let cfg = Config {
        timeouts: Timeouts {
            management: bound,
            flow: bound,
        },
        ..Config::LINUX
    };
    let mut c = Controller::new(cfg, buf, channels).unwrap();
    c.start(&NopHal).unwrap();
    c
}
fn raw(id: Id, bytes: &[u8]) -> Vec<u8> {
    let mut out = [0; MAX_PACKET];
    let n = Message {
        id,
        payload: bytes,
        non_wake: false,
    }
    .encode(&mut out)
    .unwrap();
    out[..n].to_vec()
}
#[test]
fn multiplexed_lanes_and_packet_adapter() {
    let s = sim();
    let mut fw = Model::new(ModelConfig {
        echo: true,
        busy: 1,
    });
    let mut storage = [[Slot::<MAX_PAYLOAD>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let id = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    let other = s.run(c.open(&mut fw.link(HUB), &s, HUB, 1)).unwrap();
    assert_eq!((id.get(), other.get()), (2, 3));
    assert_eq!(
        c.try_open(&mut fw.link(HUB), &s, HUB, 0),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        c.try_open(&mut fw.link(HUB), &s, HUB, 2),
        Err(Error::Invalid(Invalid::Slot))
    );
    assert!(fw.deliver(HUB, other, false, b"other"));
    let mut out = [0; MAX_PAYLOAD];
    {
        let mut q = fw.link(HUB);
        let mut port = c.port(&mut q, &s, id).unwrap();
        assert_eq!(port.id(), id);
        assert_eq!(
            port.try_send(&[3; MAX_PAYLOAD + 1]),
            Err(Error::Invalid(Invalid::Length))
        );
        assert_eq!(port.try_send(&[7; MAX_PAYLOAD]), Ok(true));
        assert_eq!(port.try_recv(&mut out), Ok(None));
        assert_eq!(
            port.try_recv(&mut out[..2]),
            Err(Error::Invalid(Invalid::Length))
        );
        assert_eq!(port.try_recv(&mut out), Ok(Some(MAX_PAYLOAD)));
        assert_eq!(out, [7; MAX_PAYLOAD]);
        assert_eq!(port.try_send(&[]), Ok(true));
        assert_eq!(port.try_recv(&mut out), Ok(Some(0)));
    }
    assert_eq!(c.take_wakes(), 3);
    assert_eq!(c.take_wakes(), 0);
    assert_eq!(c.wake_duration(), ms(200));
    let info = c.receive(other, &mut out).unwrap().unwrap();
    assert!(info.wakes());
    assert_eq!(&out[..info.bytes], b"other");
    let secondary = HUB.sibling();
    for (ep, suppressed) in [(secondary, false), (HUB, true), (secondary, true)] {
        assert!(fw.deliver(ep, id, suppressed, b"quiet"));
        let Step::Received(meta) = c.pump(&mut fw.link(ep), &s, ep).unwrap() else {
            panic!()
        };
        assert_eq!(
            (meta.id, meta.endpoint, meta.non_wake),
            (id, ep, suppressed)
        );
        assert!(!meta.wakes());
        assert_eq!(c.receive(id, &mut out).unwrap(), Some(meta));
    }
    assert_eq!(c.take_wakes(), 0);
    assert_eq!(fw.sent.len(), 2);
    assert_eq!(fw.sent[0].2, [7; MAX_PAYLOAD]);
    for closed in [id, other] {
        s.run(c.close(&mut fw.link(HUB), &s, closed)).unwrap();
    }
    assert!(c.port(&mut fw.link(HUB), &s, id).is_err());
    c.stop(&s).unwrap();
}
#[test]
fn cross_lane_backpressure_and_threshold_hysteresis() {
    let s = sim();
    let mut fw = Model::default();
    let mut storage = [[Slot::<32>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let id = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    let ep = HUB.sibling();
    for n in 1..=4 {
        assert!(fw.deliver(ep, id, false, &[n]));
    }
    for _ in 0..3 {
        assert!(matches!(
            c.pump(&mut fw.link(ep), &s, ep),
            Ok(Step::Received(_))
        ));
    }
    assert_eq!(c.pending(ep), Some(Control::Block(id)));
    assert_eq!(c.pending(HUB), None);
    fw.cfg.busy = 1;
    assert_eq!(c.pump(&mut fw.link(ep), &s, ep), Ok(Step::Blocked));
    assert_eq!(c.channel(0).unwrap().queued(), 3);
    assert!(!c.channel(0).unwrap().blocked());
    assert_eq!(
        c.pump(&mut fw.link(ep), &s, ep),
        Ok(Step::Published(Control::Block(id)))
    );
    assert!(c.channel(0).unwrap().blocked());
    assert!(!fw.deliver(ep, id, false, &[5]));
    assert!(matches!(
        c.pump(&mut fw.link(ep), &s, ep),
        Ok(Step::Received(_))
    ));
    assert_eq!(c.channel(0).unwrap().queued(), 4);
    let mut out = [0];
    for n in 1..=3 {
        assert_eq!(c.receive(id, &mut out).unwrap().unwrap().endpoint, ep);
        assert_eq!(out, [n]);
        assert_eq!(c.pending(HUB), (n == 3).then_some(Control::Unblock(id)));
    }
    fw.cfg.busy = 10;
    let r = s
        .run_within(ms(6), c.flush(&mut fw.link(HUB), &s, HUB))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Control,
            ..
        })
    ));
    assert!(c.channel(0).unwrap().blocked());
    fw.cfg.busy = 0;
    s.run(c.flush(&mut fw.link(HUB), &s, HUB)).unwrap();
    assert_eq!(
        fw.controls,
        [
            (HUB, Control::Open(id)),
            (ep, Control::Block(id)),
            (HUB, Control::Unblock(id))
        ]
    );
    assert!(fw.deliver(ep, id, false, &[5]));
    assert!(!c.channel(0).unwrap().blocked());
}
#[test]
fn private_overflow_and_oversize_report_loss_once() {
    let s = sim();
    let mut fw = Model::default();
    let mut storage = [[Slot::<4>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let id = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    let other = s.run(c.open(&mut fw.link(HUB), &s, HUB, 1)).unwrap();
    for n in 1..=5 {
        assert!(fw.deliver(HUB, id, false, &[n]));
    }
    assert!(fw.deliver(HUB, id, false, &[6; 5]));
    assert!(fw.deliver(HUB, other, false, b"ok"));
    let mut dropped = 0;
    loop {
        match c.pump(&mut fw.link(HUB), &s, HUB).unwrap() {
            Step::Idle => break,
            Step::Dropped(i) => {
                assert_eq!(i, id);
                dropped += 1;
            }
            _ => {}
        }
    }
    assert_eq!(dropped, 2);
    assert_eq!(
        c.poll(id).unwrap(),
        Readiness {
            pending: 4,
            lost: 2,
            doorbells: 0
        }
    );
    let mut out = [0; 4];
    assert_eq!(c.receive(id, &mut out), Err(Error::Device(Fault::Loss(2))));
    assert_eq!(c.poll(id).unwrap().lost, 0);
    for n in 1..=4 {
        assert_eq!(c.receive(id, &mut out).unwrap().unwrap().bytes, 1);
        assert_eq!(out[0], n);
    }
    assert_eq!(c.receive(id, &mut out), Ok(None));
    assert_eq!(c.receive(other, &mut out).unwrap().unwrap().bytes, 2);
    assert_eq!(&out[..2], b"ok");
    s.run(c.flush(&mut fw.link(HUB), &s, HUB)).unwrap();
    assert_eq!(c.poll(id).unwrap().pending, 0);
    assert_eq!(c.poll(other).unwrap().lost, 0);
}
#[test]
fn stale_closes_cannot_target_newly_opened_ids() {
    let s = sim();
    let mut fw = Model::default();
    let mut storage = [[Slot::<16>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let future = Id::new(2).unwrap();
    let ep = HUB.sibling();
    fw.raw(ep, &raw(future, b"expired"));
    assert_eq!(c.pump(&mut fw.link(ep), &s, ep), Ok(Step::Unknown(future)));
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
    let id = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    assert_ne!(id, future);
    s.run(c.flush(&mut fw.link(ep), &s, ep)).unwrap();
    fw.raw(SENSOR, &raw(id, b"wrong service"));
    assert_eq!(
        c.pump(&mut fw.link(SENSOR), &s, SENSOR),
        Ok(Step::Unknown(id))
    );
    s.run(c.flush(&mut fw.link(SENSOR), &s, SENSOR)).unwrap();
    assert!(fw.channels.contains_key(&id));
    assert_eq!(c.channel(0).unwrap().queued(), 0);
    assert!(fw.controls.contains(&(ep, Control::Close(future))));
    assert!(fw.controls.contains(&(SENSOR, Control::Close(id))));
    assert_eq!(c.take_wakes(), 0);
    s.run(c.close(&mut fw.link(HUB), &s, id)).unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn power_and_shared_memory_doorbells() {
    let s = sim();
    let mut fw = Model::default();
    let mut storage = [[Slot::<8>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let a = s.run(c.open(&mut fw.link(SENSOR), &s, SENSOR, 0)).unwrap();
    let b = s.run(c.open(&mut fw.link(SENSOR), &s, SENSOR, 1)).unwrap();
    c.subscribe(a, true).unwrap();
    c.doorbell().unwrap();
    c.subscribe(b, true).unwrap();
    c.doorbell().unwrap();
    assert_eq!(c.poll(a).unwrap().doorbells, 2);
    assert_eq!(c.poll(a).unwrap().doorbells, 0);
    assert_eq!(c.poll(b).unwrap().doorbells, 1);
    c.subscribe(a, false).unwrap();
    c.doorbell().unwrap();
    assert_eq!(c.poll(a).unwrap().doorbells, 0);
    assert_eq!(c.poll(b).unwrap().doorbells, 1);
    assert_eq!(c.receive(a, &mut [0; 4]), Ok(None));
    s.run(c.power(&mut fw.link(SENSOR), &s, true)).unwrap();
    assert!(c.suspended() && fw.suspended);
    assert!(c.try_power(&mut fw.link(SENSOR), &s, true).unwrap());
    assert_eq!(fw.controls.len(), 3);
    for id in [a, b] {
        s.run(c.close(&mut fw.link(SENSOR), &s, id)).unwrap();
    }
    assert!(c.stop(&s).is_err());
    s.run(c.power(&mut fw.link(SENSOR), &s, false)).unwrap();
    assert!(!fw.suspended);
    c.stop(&s).unwrap();
}
#[test]
fn open_close_backpressure_and_reset_invalidation() {
    let s = sim();
    let mut fw = Model::default();
    let mut storage = [[Slot::<8>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    fw.cfg.busy = 10;
    let r = s
        .run_within(ms(5), c.open(&mut fw.link(HUB), &s, HUB, 0))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Open,
            ..
        })
    ));
    assert_eq!(c.channel(0).unwrap().binding(), None);
    fw.cfg.busy = 0;
    let id = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    assert_eq!(id.get(), 2);
    assert!(c.subscribe(id, true).is_err());
    fw.cfg.busy = 10;
    let r = s.run(c.close(&mut fw.link(HUB), &s, id));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Close,
            ..
        })
    ));
    assert_eq!(c.find(id), Some(0));
    fw.vanish_at(fw.accesses + 1);
    assert_eq!(c.pump(&mut fw.link(HUB), &s, HUB), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert!(c.port(&mut fw.link(HUB), &s, id).is_err());
    fw.reset();
    c.after_reset(&s);
    c.start(&s).unwrap();
    let new = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    assert_ne!(id, new);
    assert!(c.receive(id, &mut [0; 8]).is_err());
}
#[test]
fn malformed_frames_are_rejected_before_delivery() {
    let s = sim();
    let mut fw = Model::default();
    let mut storage = [[Slot::<8>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let id = s.run(c.open(&mut fw.link(HUB), &s, HUB, 0)).unwrap();
    fw.raw(HUB, &[0; 3]);
    fw.raw(HUB, &Control::Close(id).encode());
    assert_eq!(
        c.pump(&mut fw.link(HUB), &s, HUB),
        Err(Error::Device(Fault::Length(3)))
    );
    assert_eq!(
        c.pump(&mut fw.link(HUB), &s, HUB),
        Err(Error::Device(Fault::Envelope))
    );
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.channel(0).unwrap().queued(), 0);
}
#[test]
fn storage_constraints() {
    let flow = Flow {
        pause: 1,
        resume: 0,
    };
    assert!(Channel::new(&mut [Slot::<8>::EMPTY; 1], flow).is_err());
    assert!(Channel::new(&mut [Slot::<0>::EMPTY; 2], flow).is_err());
    assert!(Channel::new(&mut [Slot::<1021>::EMPTY; 2], flow).is_err());
    assert!(
        Channel::new(
            &mut [Slot::<8>::EMPTY; 2],
            Flow {
                pause: 2,
                resume: 0
            }
        )
        .is_err()
    );
    assert!(
        Channel::new(
            &mut [Slot::<8>::EMPTY; 2],
            Flow {
                pause: 1,
                resume: 1
            }
        )
        .is_err()
    );
}
#[test]
fn futures_are_send() {
    let h = NopHal;
    let mut queue = ipc_model::Queue::new(2, MAX_PACKET);
    let mut storage = [[Slot::<8>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let id = Id::new(2).unwrap();
    {
        let f = c.open(&mut queue, &h, HUB, 0);
        hw::testing::assert_send(&f);
        println!("open {}", size_of_val(&f));
    }
    {
        let f = c.close(&mut queue, &h, id);
        hw::testing::assert_send(&f);
        println!("close {}", size_of_val(&f));
    }
    {
        let f = c.power(&mut queue, &h, true);
        hw::testing::assert_send(&f);
        println!("power {}", size_of_val(&f));
    }
    {
        let f = c.flush(&mut queue, &h, HUB);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn per_channel_fifo_order(ops in prop::collection::vec((0_usize..2,any::<bool>(),any::<u8>()),1..96)){
        let s=sim();let mut fw=Model::default();
        let mut storage=[[Slot::<8>::EMPTY;5];2];let mut channels=table(&mut storage);let mut bytes=[0;MAX_PACKET];
        let mut c=active(&mut channels,&mut bytes);
        let ids=[s.run(c.open(&mut fw.link(HUB),&s,HUB,0)).unwrap(),s.run(c.open(&mut fw.link(HUB),&s,HUB,1)).unwrap()];
        let mut expected:[std::collections::VecDeque<u8>;2]=Default::default();
        for (i,write,value) in ops{
            let id=ids[i];
            if write{
                if fw.deliver(HUB,id,false,&[value]){
                    expected[i].push_back(value);
                    let result=c.pump(&mut fw.link(HUB),&s,HUB).unwrap();
                    prop_assert!(matches!(result,Step::Received(_)));
                }
            }else{
                let mut out=[0];
                let got=c.receive(id,&mut out).unwrap().map(|_|out[0]);
                prop_assert_eq!(got,expected[i].pop_front());
            }
            s.run(c.flush(&mut fw.link(HUB),&s,HUB)).unwrap();
            prop_assert_eq!(c.channel(i).unwrap().queued() as usize,expected[i].len());
            prop_assert_eq!(c.channel(i).unwrap().blocked(),fw.channels[&id].blocked);
        }
    }
}

#[test]
fn channel_and_cached_messages_are_bound_to_one_boot() {
    use ipc_model::Boot;
    let s = sim();
    let mut fw = Model::new(ModelConfig {
        echo: true,
        busy: 0,
    });
    let mut storage = [[Slot::<16>::EMPTY; 5]; 2];
    let mut channels = table(&mut storage);
    let mut bytes = [0; MAX_PACKET];
    let mut c = active(&mut channels, &mut bytes);
    let mut physical = Boot::new(fw.link(HUB), 4);
    let id = s.run(c.open(&mut physical, &s, HUB, 0)).unwrap();
    let mut p = c.port(&mut physical, &s, id).unwrap();
    assert_eq!(p.generation(), Some(4));
    assert!(p.try_send(b"old").unwrap());
    assert!(matches!(
        c.pump(&mut physical, &s, HUB),
        Ok(Step::Received(_))
    ));
    assert_eq!(c.channel(0).unwrap().queued(), 1);
    assert!(matches!(
        c.port(&mut Boot::new(fw.link(HUB), 5), &s, id),
        Err(Error::Gone)
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(c.receive(id, &mut [0; 16]).is_err());
    c.after_reset(&s);
    assert_eq!(c.channel(0).unwrap().queued(), 0);
    c.start(&s).unwrap();
    let mut fw = Model::new(ModelConfig {
        echo: true,
        busy: 0,
    });
    let id = s
        .run(c.open(&mut Boot::new(fw.link(HUB), 5), &s, HUB, 0))
        .unwrap();
    assert_eq!(c.try_close(&mut fw.link(HUB), &s, id), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.find(id), Some(0));
}
