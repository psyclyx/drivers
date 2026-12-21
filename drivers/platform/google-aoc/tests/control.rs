//! Live service queues and heap grants. Linux aoc_control_dev.c.
mod common;
use aoc_command::control::{Core, Format, Query, Reply, Request, Source, Transition};
use common::{Aoc, IPC, fast, update};
use google_aoc::{
    Controller, Error, Fault, Image, Invalid, Kind, Unsupported, Wait,
    control::{Allocation, Client, Completion, Config, Phase, Slot},
    heap::{Area, PAGE, Sizes},
    mapped::Storage,
};
use google_aoc_model::{
    Layout, Manager, Model,
    control::{Fault as Injection, Model as Peer, ModelConfig},
    duplex, image, mailbox,
};
use gs_mailbox::{Config as Mail, Mailbox};
use hw::{Bound, DmaBuffer, exec, time::ms};
use ipc::{Cyclic, Packet, cyclic::Flow};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimMmio};
use std::pin::pin;

const CONFIG: Config = Config {
    send: Bound::new(ms(3), ms(1)),
    reply: Bound::new(ms(4), ms(1)),
    ..Config::LINUX
};
const SIZES: Sizes = Sizes {
    sensor: 12 * PAGE,
    playback: 4 * PAGE,
    capture: 8 * PAGE,
};
const FULL: Error = Error::Invalid(Invalid::Capacity);
struct World {
    s: Sim<Model>,
    c: Aoc,
    m: Mailbox<SimMmio<gs_mailbox_model::Model>>,
    peer: Peer,
    table: Layout,
}
impl World {
    fn new() -> Self {
        // Align the offload payload exactly to a page inside the IPC area.
        let mut offload = duplex("audio_playback6", Kind::Ring, 4 * PAGE, 1);
        offload.up = (0, 0);
        let pad = 4096 - (IPC as u32 + 144 + 96 * 5);
        let mut gap = duplex("pad", Kind::Buffer, pad, 1);
        gap.down = (0, 0);
        let pcm = duplex("audio_playback0", Kind::Ring, PAGE, 1);
        let mut cap = duplex("audio_capture1", Kind::Ring, PAGE + 32, 1);
        cap.down = (0, 0);
        let table = Layout::new(&[
            gap,
            offload,
            pcm,
            duplex("control", Kind::Queue, 152, 2),
            cap,
        ]);
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = Controller::new(s.mmio(), s.alloc(36 * 4096, 4096), fast()).unwrap();
        c.reserve_heaps(0x7000_0000, SIZES).unwrap();
        update(&s, |b| table.publish(b));
        c.handoff(&s, IPC).unwrap();
        let m = Mailbox::new(mailbox().mmio(), Mail::AOC).unwrap();
        let peer = Peer::new(ModelConfig {
            oscillator: 400_000,
            display: 0x8abc_def0,
        });
        Self {
            s,
            c,
            m,
            peer,
            table,
        }
    }
    fn bind<'a>(&mut self, storage: &'a mut [Slot]) -> Client<'a> {
        let d = Client::new(&mut self.c, storage, CONFIG).unwrap();
        assert_eq!(d.service().index, 3);
        d
    }
    fn tick(&mut self) {
        assert!(update(&self.s, |b| self
            .peer
            .tick(b, &self.table.services[3])));
    }
    fn step(&mut self, d: &mut Client<'_>) -> google_aoc::Result<Option<Completion>> {
        let mut p = self.c.open(3, &self.m, 1, &self.s)?;
        d.step(&mut p)
    }
    fn finish(&mut self, d: &mut Client<'_>) -> google_aoc::Result<Completion> {
        let mut p = self.c.open(3, &self.m, 1, &self.s)?;
        self.s.run_within(ms(100), d.finish(&mut p)).unwrap()
    }
    fn cancel(&mut self, d: &mut Client<'_>) {
        let mut p = self.c.open(3, &self.m, 1, &self.s).unwrap();
        assert!(exec::step(pin!(d.finish(&mut p))).is_pending());
    }
    fn issue(&mut self, d: &mut Client<'_>) -> google_aoc::Result<Completion> {
        let now = self.step(d)?;
        self.tick();
        now.map_or_else(|| self.finish(d), Ok)
    }
    fn grant(&mut self, d: &mut Client<'_>) -> Allocation {
        let Completion::Mapped(a) = self.issue(d).unwrap() else {
            panic!()
        };
        a
    }
    fn release(&mut self, d: &mut Client<'_>, a: Allocation) {
        d.begin_unmap(a).unwrap();
        assert_eq!(self.issue(d), Ok(Completion::Released(a)));
    }
}
#[test]
fn real_pool_rounding_translation_reuse_and_scrub() {
    let mut world = World::new();
    let mut slots = [Slot::EMPTY; 4];
    let mut client = world.bind(&mut slots);
    let sensor = world.c.heaps().unwrap().window(Area::Sensor);
    world
        .s
        .with_bus(|b| b.region_mut(DMA_BASE)[sensor.offset..].fill(0xee));
    client.begin_sensor(9).unwrap();
    let a = world.grant(&mut client);
    assert_eq!(a.region().handle, 1);
    assert_eq!(a.offset(), sensor.offset);
    assert_eq!(a.buffer().addr, sensor.buffer.addr);
    assert_eq!(a.region().base, sensor.address);
    assert_eq!((a.region().size, a.reserved()), (PAGE, 4 * PAGE));
    world.s.with_bus(|b| {
        let data = &b.region(DMA_BASE)[a.offset()..];
        assert!(data[..4096].iter().all(|v| *v == 0));
        assert_eq!(data[4096], 0xee);
    });
    let mut view = client.sensor(&mut world.c, a).unwrap();
    assert_eq!(view.len(), 4096);
    view.write_bytes(256, b"sample");
    view.sync_for_device(256, 6);
    client.begin_sensor(4 * PAGE + 1).unwrap();
    let b = world.grant(&mut client);
    assert_eq!(b.region().base, sensor.address + 4 * PAGE);
    assert_eq!(b.region().size, 5 * PAGE);
    assert_eq!(b.reserved(), 8 * PAGE);
    assert_eq!(client.begin_sensor(1), Err(FULL));
    assert_eq!(world.peer.regions, [a.region(), b.region()]);
    client.begin_unmap(a).unwrap();
    assert!(client.sensor(&mut world.c, a).is_err());
    assert_eq!(world.step(&mut client), Ok(None));
    world.tick();
    world.s.with_bus(|bus| {
        assert_eq!(
            &bus.region(DMA_BASE)[a.offset() + 256..a.offset() + 262],
            b"sample"
        );
    });
    assert_eq!(world.finish(&mut client), Ok(Completion::Released(a)));
    world.s.with_bus(|bus| {
        assert_eq!(
            &bus.region(DMA_BASE)[a.offset() + 256..a.offset() + 262],
            &[0; 6]
        );
    });
    assert!(client.sensor(&mut world.c, a).is_err());
    client.begin_sensor(PAGE).unwrap();
    let c = world.grant(&mut client);
    assert_eq!(c.offset(), a.offset());
    assert_eq!(c.region().handle, 3);
    assert!(client.begin_unmap(a).is_err());
    world.release(&mut client, b);
    world.release(&mut client, c);
    assert_eq!(world.peer.regions, []);
}
#[test]
fn audio_ring_geometry_and_direction() {
    let mut w = World::new();
    let mut slots = [Slot::EMPTY; 4];
    let mut d = w.bind(&mut slots);
    let l = w.c.heaps().unwrap();
    assert_eq!(
        d.begin_audio(&mut w.c, &w.s, 2, Flow::Output, Storage::Service),
        Err(Error::Unsupported(Unsupported::Protocol))
    );
    assert_eq!(
        d.begin_audio(&mut w.c, &w.s, 1, Flow::Input, Storage::Service),
        Err(Error::Unsupported(Unsupported::Direction))
    );
    d.begin_audio(&mut w.c, &w.s, 2, Flow::Output, Storage::Heap)
        .unwrap();
    let out = w.grant(&mut d);
    assert_eq!(out.region().base, l.window(Area::Playback).address);
    assert_eq!(
        d.begin_audio(&mut w.c, &w.s, 2, Flow::Output, Storage::Heap),
        Err(FULL)
    );
    assert!(d.sensor(&mut w.c, out).is_err());
    let mut ring = d.ring(&mut w.c, &w.s, out).unwrap();
    let snap = ring.snapshot().unwrap();
    ring.write_output(snap, 0, b"play").unwrap();
    ring.publish(snap, 4).unwrap();
    assert_eq!(update(&w.s, |b| w.table.services[2].down.counts(b)), (4, 0));
    w.s.with_bus(|b| assert_eq!(&b.region(DMA_BASE)[out.offset()..out.offset() + 4], b"play"));
    update(&w.s, |b| assert!(w.table.services[2].down.consume(b, 4)));
    assert_eq!(
        d.begin_audio(&mut w.c, &w.s, 2, Flow::Input, Storage::Heap),
        Err(Error::Unsupported(Unsupported::Protocol))
    );
    d.begin_audio(&mut w.c, &w.s, 4, Flow::Input, Storage::Heap)
        .unwrap();
    let input = w.grant(&mut d);
    assert_eq!(input.region().base, l.window(Area::Capture).address);
    assert_eq!(input.region().size, 2 * PAGE);
    assert_eq!(
        d.ring(&mut w.c, &w.s, input)
            .unwrap()
            .snapshot()
            .unwrap()
            .buffer
            .len,
        PAGE + 32
    );
    d.begin_audio(&mut w.c, &w.s, 1, Flow::Output, Storage::Service)
        .unwrap();
    let service = w.grant(&mut d);
    assert_eq!(service.offset(), 4096);
    assert_eq!(service.region().base, 0x7000_1000);
    assert_eq!(service.region().size, 4 * PAGE);
    assert_eq!(
        d.ring(&mut w.c, &w.s, service)
            .unwrap()
            .snapshot()
            .unwrap()
            .buffer,
        service.buffer()
    );
    w.release(&mut d, input);
    w.release(&mut d, out);
    w.release(&mut d, service);
}
#[test]
fn sleep_clock_and_stats_interleave_without_reply_confusion() {
    let mut w = World::new();
    let mut d = w.bind(&mut []);
    assert!(Client::new(&mut w.c, &mut [], CONFIG).is_err());
    for (q, v) in [
        (Query::Total, Reply::Total(2)),
        (
            Query::Info(0),
            Reply::Info {
                name: *b"timed\0\0",
                format: Format::Timed,
            },
        ),
        (
            Query::Info(1),
            Reply::Info {
                name: *b"packets",
                format: Format::Transfer,
            },
        ),
    ] {
        d.begin_query(q).unwrap();
        assert_eq!(w.issue(&mut d), Ok(Completion::Read(v)));
    }
    d.begin_transition(Transition::Sleep).unwrap();
    assert_eq!(w.finish(&mut d), Ok(Completion::Sent));
    assert!(d.sleeping());
    w.tick();
    assert!(w.peer.sleeping);
    d.begin_transition(Transition::Wake).unwrap();
    assert_eq!(w.issue(&mut d), Ok(Completion::Sent));
    assert!(!d.sleeping() && !w.peer.sleeping);
    d.begin_select(Source::Display).unwrap();
    assert_eq!(w.issue(&mut d), Ok(Completion::Sent));
    assert_eq!(w.peer.source, Source::Display);
    update(&w.s, |b| {
        assert!(
            w.table.services[3]
                .up
                .send(b, &[0, 3, 9, 0, 210, 0, 0, 0, 2])
        );
    });
    d.begin_query(Query::Frequency(Source::Display)).unwrap();
    assert_eq!(
        w.issue(&mut d),
        Ok(Completion::Read(Reply::Frequency(w.peer.config().display)))
    );
    let counters = w.peer.log.iter().map(|e| e.1).collect::<Vec<_>>();
    assert_eq!(counters, [0, 1, 2, 0, 1, 3, 4]);
    d.begin_query(Query::Version(Core::F1)).unwrap();
    assert!(
        matches!(w.issue(&mut d),Ok(Completion::Read(Reply::Version{version,..})) if &version[..3]==b"F1\0")
    );
    d.begin_query(Query::Transfer(1)).unwrap();
    assert!(
        matches!(w.issue(&mut d),Ok(Completion::Read(Reply::Transfer{rx,..})) if rx==(1u64<<60)+3)
    );
    d.begin_query(Query::Info(255)).unwrap();
    assert_eq!(w.issue(&mut d), Err(Error::Device(Fault::Refused(-22))));
    assert_eq!(d.phase(), Phase::Idle);
}
#[test]
fn delayed_release_survives_cancellation_and_timeout() {
    let mut w = World::new();
    let mut slots = [Slot::EMPTY; 1];
    let mut d = w.bind(&mut slots);
    d.begin_sensor(PAGE).unwrap();
    let a = w.grant(&mut d);
    w.peer.inject(Some(Injection::Delay));
    d.begin_unmap(a).unwrap();
    w.cancel(&mut d);
    assert_eq!(d.phase(), Phase::Waiting);
    assert!(d.cancel_unsent().is_err());
    w.tick();
    w.cancel(&mut d);
    assert!(matches!(
        w.finish(&mut d),
        Err(Error::Timeout {
            waiting_for: Wait::ControlReply,
            ..
        })
    ));
    assert!(d.sensor(&mut w.c, a).is_err());
    assert!(d.begin_sensor(PAGE).is_err());
    update(&w.s, |b| {
        assert!(w.table.services[3].up.send(b, &[0, 0, 8, 0, 212, 0, 0, 0]));
    });
    assert_eq!(w.step(&mut d), Ok(None));
    assert_eq!(d.phase(), Phase::Waiting);
    w.peer.inject(None);
    w.tick();
    assert_eq!(w.finish(&mut d), Ok(Completion::Released(a)));
    assert_eq!(w.peer.log.len(), 2);
    assert_eq!(w.peer.regions, []);
}
#[test]
fn backpressure_and_wrong_service_do_not_publish() {
    let mut w = World::new();
    let mut d = w.bind(&mut []);
    let mut port = w.c.open(3, &w.m, 1, &w.s).unwrap();
    for _ in 0..2 {
        assert!(port.try_send(&[1]).unwrap());
    }
    d.begin_transition(Transition::Sleep).unwrap();
    assert_eq!(
        d.step(&mut w.c.open(2, &w.m, 1, &w.s).unwrap()),
        Err(Error::Invalid(Invalid::Channel))
    );
    w.cancel(&mut d);
    assert_eq!(d.phase(), Phase::Queued);
    assert!(matches!(
        w.finish(&mut d),
        Err(Error::Timeout {
            waiting_for: Wait::ControlSend,
            ..
        })
    ));
    assert!(!d.sleeping());
    d.cancel_unsent().unwrap();
    assert_eq!(d.phase(), Phase::Idle);
    update(&w.s, |b| {
        for _ in 0..2 {
            assert_eq!(w.table.services[3].down.recv(b), Some(vec![1]));
        }
    });
    d.begin_transition(Transition::EnterSicd).unwrap();
    assert_eq!(w.issue(&mut d), Ok(Completion::Sent));
    assert_eq!(
        w.peer.log,
        [(Request::Transition(Transition::EnterSicd), 0)]
    );
    assert!(d.sicd() && w.peer.sicd);
}
#[test]
fn explicit_failure_restores_grant_but_ambiguous_reply_quarantines() {
    let mut w = World::new();
    let mut slots = [Slot::EMPTY; 2];
    let mut d = w.bind(&mut slots);
    w.peer.inject(Some(Injection::Refuse(-129)));
    d.begin_sensor(12 * PAGE).unwrap();
    assert_eq!(w.issue(&mut d), Err(Error::Device(Fault::Refused(-129))));
    assert_eq!(w.peer.regions, []);
    w.peer.inject(None);
    d.begin_sensor(12 * PAGE).unwrap();
    let a = w.grant(&mut d);
    w.peer.inject(Some(Injection::Refuse(0x210)));
    d.begin_unmap(a).unwrap();
    assert_eq!(w.issue(&mut d), Err(Error::Device(Fault::Refused(0x210))));
    assert!(d.sensor(&mut w.c, a).is_ok());
    w.peer.inject(Some(Injection::Mismatch));
    d.begin_unmap(a).unwrap();
    assert_eq!(w.issue(&mut d), Err(Error::Device(Fault::Control)));
    assert_eq!(d.phase(), Phase::Uncertain);
    assert!(d.begin_query(Query::Total).is_err());
    assert!(d.sensor(&mut w.c, a).is_err());
    assert!(d.cancel_unsent().is_err());
}
#[test]
fn identical_reboot_does_not_finish_a_stale_lease() {
    let mut w = World::new();
    let mut slots = [Slot::EMPTY; 2];
    let mut d = w.bind(&mut slots);
    d.begin_sensor(PAGE).unwrap();
    let old = w.grant(&mut d);
    d.begin_unmap(old).unwrap();
    w.cancel(&mut d);
    let mut manager = Manager::loaded(&w.s, DMA_BASE, IPC, &w.table);
    manager.state = 2;
    w.c.watchdog(&w.s);
    assert!(d.verify(&w.c).is_err());
    w.s.run(w.c.stop(&w.s, &mut manager)).unwrap();
    let raw = image(IPC as u32);
    let img = Image::parse(&raw).unwrap();
    w.s.run(w.c.stage(&w.s, &img)).unwrap();
    manager.state = 1;
    let params = w.c.heaps().unwrap().parameters();
    w.s.run(w.c.start(&w.s, &mut manager, &params)).unwrap();
    w.peer = Peer::default();
    update(&w.s, |b| {
        assert!(w.table.services[3].up.send(b, &[0, 1, 8, 0, 212, 0, 0, 0]));
    });
    assert_eq!(w.finish(&mut d), Err(Error::Gone));
    assert_eq!(update(&w.s, |b| w.table.services[3].up.counts(b)), (1, 0));
    assert!(d.sensor(&mut w.c, old).is_err());
    let mut fresh = w.bind(&mut slots);
    fresh.begin_sensor(PAGE).unwrap();
    let new = w.grant(&mut fresh);
    assert_eq!(new.region(), old.region());
    assert_ne!(new.generation(), old.generation());
    assert!(fresh.begin_unmap(old).is_err());
    w.release(&mut fresh, new);
}
#[test]
fn limits_checked_before_submission() {
    let mut w = World::new();
    for alignment in [0, 32, 3 * PAGE] {
        assert!(matches!(
            Client::new(
                &mut w.c,
                &mut [],
                Config {
                    alignment,
                    ..CONFIG
                }
            ),
            Err(Error::Invalid(Invalid::Memory))
        ));
    }
    let mut d = w.bind(&mut []);
    assert_eq!(d.begin_sensor(1), Err(FULL));
    let mut w = World::new();
    let mut slots = [Slot::EMPTY; 1];
    let mut d = w.bind(&mut slots);
    for bytes in [0, u32::MAX, 0xffff_f000] {
        assert_eq!(d.begin_sensor(bytes), Err(Error::Invalid(Invalid::Length)));
    }
    assert_eq!(d.begin_sensor(13 * PAGE), Err(FULL));
    assert_eq!(d.phase(), Phase::Idle);
    let a = common::layout();
    let (_s, mut c) = common::running(&a);
    let mut d = Client::new(&mut c, &mut [], CONFIG).unwrap();
    assert_eq!(
        d.begin_query(Query::Version(Core::A32)),
        Err(Error::Invalid(Invalid::Length))
    );
    assert!(d.begin_sensor(PAGE).is_err());
}
#[test]
fn send_future() {
    let h = hw::NopHal;
    let table = common::layout();
    let mut bytes = [0; 4096];
    table.publish(&mut bytes[IPC..]);
    let mmio = hw::testing::ZeroMmio;
    let mut c = Controller::new(mmio, hw::dma::HostDma::new(bytes, DMA_BASE), fast()).unwrap();
    c.handoff(&h, IPC).unwrap();
    let mut d = Client::new(&mut c, &mut [], CONFIG).unwrap();
    let mb = Mailbox::new(hw::testing::ZeroMmio, Mail::AOC).unwrap();
    let mut port = c.open(0, &mb, 2, &h).unwrap();
    let f = d.finish(&mut port);
    hw::testing::assert_send(&f);
    println!("control {}", size_of_val(&f));
}

#[test]
fn overlapping_control_payload_never_enters_the_allocator() {
    let mut table = common::layout();
    let target = table.services[0].down;
    let other = table.services[1].down;
    table.bytes[target.header..target.header + 4]
        .copy_from_slice(&(other.data as u32).to_le_bytes());
    let (_s, mut c) = common::running(&table);
    assert!(matches!(
        Client::new(&mut c, &mut [], CONFIG),
        Err(Error::Device(Fault::Region))
    ));
}

proptest! {
    #[test]
    fn fragmentation_matches_granule_bitmap(ops in prop::collection::vec(0u16..=60_000,1..12)){
        let mut world=World::new();
        let mut slots=[Slot::EMPTY;3];
        let mut client=world.bind(&mut slots);
        let origin=world.c.heaps().unwrap().window(Area::Sensor).offset;
        let mut busy=[false;3];
        let mut active:Vec<(usize,usize,Allocation)>=Vec::new();
        for op in ops{
            if op%3==0 && !active.is_empty(){
                let (start,n,a)=active.swap_remove(usize::from(op/3)%active.len());
                world.release(&mut client,a);
                busy[start..start+n].fill(false);
            }else{
                let request=u32::from(op)+1;
                let count=(request as usize).div_ceil(16*1024);
                let plan=busy.windows(count).position(|region|region.iter().all(|used|!*used));
                let sent=client.begin_sensor(request);
                if let Some(start)=plan{
                    sent.unwrap();
                    let a=world.grant(&mut client);
                    prop_assert_eq!(a.offset(),origin+start*16384);
                    prop_assert_eq!(a.region().size,request.div_ceil(PAGE)*PAGE);
                    prop_assert_eq!(a.reserved() as usize,count*16384);
                    busy[start..start+count].fill(true);
                    active.push((start,count,a));
                }else{
                    prop_assert_eq!(sent,Err(FULL));
                }
            }
        }
        for (_,_,a) in active{world.release(&mut client,a);}
        prop_assert!(world.peer.regions.is_empty());
    }
}
