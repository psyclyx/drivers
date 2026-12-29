//! STP address selection, width, payload order and shutdown.
use core::task::{Context, Waker};
use coresight::TraceId;
use coresight_stm::{
    Caps, Config, Controller, Error, Events, Fault, Invalid, Metadata, Packet, Port, Producer,
    State, Timing, Unsupported, Wait,
    regs::{STMHEER, STMHEMCR, STMSPER, STMTCSR},
    wire,
};
use coresight_stm_model::{Fault as Event, Model, ModelConfig, STIMULUS, Stimulus};
use hw::{AmbaId, NopHal, Window, testing::ZeroMmio};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, Width};
fn config() -> Config {
    Config::new(TraceId::new(7).unwrap(), 32)
}
fn data(timestamped: bool, marked: bool) -> Packet {
    Packet::Data {
        timestamped,
        marked,
    }
}
fn sink() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
fn payload(t: &[Stimulus]) -> Vec<u8> {
    let mut out = vec![];
    for p in t {
        out.extend_from_slice(&p.value.to_le_bytes()[..p.width.bytes()]);
    }
    out
}
proptest! {
    #[test]fn address(channel in any::<u16>(),timestamped in any::<bool>(),marked in any::<bool>(),guaranteed in any::<bool>()){
        let port=Port{channel,timing:if guaranteed{Timing::Guaranteed}else{Timing::Invariant}};
        let off=port.offset(data(timestamped,marked));
        prop_assert_eq!(off/256,channel as usize);
        prop_assert_eq!(off&0x80==0,guaranteed);
        prop_assert_eq!(off&0x10==0,marked);
        prop_assert_eq!(off&8==0,timestamped);
        prop_assert_eq!(off&7,0);
    }
    #[test]fn records(bytes in prop::collection::vec(any::<u8>(),2..110),wide in any::<bool>(),native in any::<bool>()){
        let s=Sim::new(Model::new(ModelConfig{wide,..ModelConfig::default()}),DMA_BASE);
        let cfg=Config{native64:native,..config()};
        let mut c=Controller::new(s.mmio(),Window::new(s.mmio(),STIMULUS),cfg).unwrap();
        let caps=c.start(&s).unwrap();
        prop_assert_eq!(caps.width,if wide&&native{8}else{4});
        c.basic(Port::new(31),&bytes[1..]).unwrap();
        let writes=s.with_device(|m,_|m.trace.clone());
        let (last,fragments)=writes.split_last().unwrap();
        prop_assert_eq!(last.packet,Packet::Flag{timestamped:false});
        prop_assert_eq!(last.width,Width::W8);
        for (i,p) in fragments.iter().enumerate(){
            prop_assert_eq!(p.port,Port::new(31));
            prop_assert_eq!(p.packet,data(i==0,false));
            prop_assert!(p.width.bytes()<=caps.width as usize);
        }
        prop_assert_eq!(payload(fragments),&bytes[1..]);
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn ports() {
    let mut cfg = ModelConfig::default();
    cfg.management.pid = AmbaId(0x000b_b963);
    cfg.management.devid[0] = 128;
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(
        s.mmio(),
        Window::new(s.mmio(), STIMULUS),
        Config {
            mapped_ports: 70,
            ..config()
        },
    )
    .unwrap();
    assert_eq!(c.identify().unwrap().ports, 128);
    assert_eq!(c.start(&s).unwrap().ports, 70);
    c.ports(&s, 1 << 3).unwrap();
    for ch in [3, 35, 67] {
        let port = Port {
            channel: ch,
            timing: Timing::Guaranteed,
        };
        assert_eq!(c.packet(port, data(true, true), b"0123456"), Ok(4));
        assert_eq!(
            c.packet(port, Packet::Trigger { timestamped: true }, &[]),
            Ok(1)
        );
        assert_eq!(
            c.packet(port, Packet::Flag { timestamped: true }, &[]),
            Ok(1)
        );
    }
    for ch in [2, 34, 69, 70, 99] {
        assert_eq!(
            c.basic(Port::new(ch), b"skip"),
            Err(Invalid::Port(ch).into())
        );
    }
    assert_eq!(c.basic(Port::new(3), &[]), Err(Invalid::Size.into()));
    s.with_device(|m, _| {
        assert_eq!(m.trace.len(), 9);
        for row in m.trace.as_chunks::<3>().0 {
            assert_eq!(row[0].port.timing, Timing::Guaranteed);
            assert_eq!(row[0].packet, data(true, true));
            assert_eq!(row[0].value, 0x3332_3130);
            assert_eq!(row[1].packet, Packet::Trigger { timestamped: true });
            assert_eq!(row[2].packet, Packet::Flag { timestamped: true });
        }
    });
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn headers() {
    let s = sink();
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), STIMULUS), config()).unwrap();
    let meta = Metadata {
        cpu: 9,
        clock: 0x1_0203_0405,
        task: 0xbabe,
        name: *b"trace-producer\0\0",
    };
    c.start(&s).unwrap();
    c.ost(Port::new(2), 4, 13, &meta, b"0123456").unwrap();
    s.with_device(|m, _| {
        let trace = &m.trace;
        assert_eq!(trace[0].value, 0x0d04_1010);
        assert_eq!(trace[0].packet, data(false, true));
        let (last, body) = trace[1..].split_last().unwrap();
        assert_eq!(last.packet, Packet::Flag { timestamped: true });
        assert_eq!(last.width, Width::W32);
        let raw = payload(body);
        assert_eq!(
            &raw[..16],
            &[2, 0, 0x53, 0x59, 9, 0, 0, 0, 5, 4, 3, 2, 1, 0, 0, 0]
        );
        assert_eq!(&raw[16..24], &0xbabe_u64.to_le_bytes());
        assert_eq!(&raw[24..40], &meta.name);
        assert_eq!(&raw[40..], b"0123456");
    });
    s.run(c.stop(&s)).unwrap();
}
/// Layout of ost_write in p_ost.c of SM8850: no task name, no metadata at all
/// for the diagnostic entity, and a one-byte flag at the end.
#[test]
fn frames() {
    for native64 in [false, true] {
        let s = sink();
        let cfg = Config {
            native64,
            ..config()
        };
        let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), STIMULUS), cfg).unwrap();
        let meta = Metadata {
            cpu: 7,
            clock: 0x1_0203_0405,
            task: 0xbabe,
            name: *b"never-in-record\0",
        };
        c.start(&s).unwrap();
        for (producer, token, head) in [
            (Producer::Ftrace(&meta), 0x0001_1010, 24),
            (Producer::Diag, 0x00ee_1010, 0),
        ] {
            c.frame(Port::new(2), producer, b"0123456").unwrap();
            let trace = s.with_device(|m, _| core::mem::take(&mut m.trace));
            assert_eq!((trace[0].value, trace[0].width), (token, Width::W32));
            assert_eq!(trace[0].packet, data(false, true));
            let (last, body) = trace[1..].split_last().unwrap();
            assert_eq!(last.packet, Packet::Flag { timestamped: true });
            assert_eq!((last.width, last.value), (Width::W8, 0));
            assert!(body.iter().all(|p| p.packet == data(false, false)));
            let raw = payload(body);
            assert_eq!(&raw[head..], b"0123456");
            if head != 0 {
                assert_eq!(
                    &raw[..16],
                    &[3, 0, 0x53, 0x59, 7, 0, 0, 0, 5, 4, 3, 2, 1, 0, 0, 0]
                );
                assert_eq!(&raw[16..24], &0xbabe_u64.to_le_bytes());
            }
        }
        assert_eq!(
            c.frame(Port::new(2), Producer::Diag, &[]),
            Err(Invalid::Size.into())
        );
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn events() {
    let s = sink();
    let events = Events {
        bank: 3,
        enable: 13,
        triggers: 5,
    };
    let mut c = Controller::new(
        s.mmio(),
        Window::new(s.mmio(), STIMULUS),
        Config {
            events: Some(events),
            ..config()
        },
    )
    .unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(STMTCSR), 0x70003);
        assert_eq!(m.word(STMSPER), u32::MAX);
        assert_eq!(m.word(STMHEMCR), 5);
        assert_eq!(m.hardware(2, 15), 0);
        assert_eq!(m.hardware(3, 15), 5);
        assert_eq!(m.events, [(3, 13)]);
    });
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.hardware(3, 15), 0);
        assert_eq!(m.word(STMTCSR) & 1, 0);
        assert_eq!(m.word(STMSPER), 0);
        assert_eq!(m.word(STMHEER), 0);
        assert_eq!(m.block.tags(), 0);
    });
}
#[test]
fn widths() {
    for len in 0..=64 {
        for max in [4u8, 8] {
            let n = wire::width(len, max);
            if len != 0 {
                assert!(n.is_power_of_two());
            }
            assert!(n <= len && n <= max as usize);
            assert!(len == 0 || n * 2 > len || n * 2 > max as usize);
        }
    }
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b962), 0, 0),
        Ok(Caps {
            ports: 32,
            width: 4
        })
    );
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b963), 65536, 1 << 12),
        Ok(Caps {
            ports: 65536,
            width: 8
        })
    );
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b963), 65537, 0),
        Err(Unsupported::Ports.into())
    );
    assert_eq!(
        Caps::decode(AmbaId(0x000b_b961), 0, 0),
        Err(Unsupported::Identity.into())
    );
}
#[test]
fn cancelled_and_busy() {
    let s = sink();
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), STIMULUS), config()).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.inject(Event::Stuck(true)));
    {
        let mut f = core::pin::pin!(c.stop(&s));
        assert!(
            f.as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(c.state(), State::Draining);
    assert_eq!(c.basic(Port::new(0), b"x"), Err(Invalid::State.into()));
    assert!(s.with_device(|m, _| m.block.locked()));
    assert!(matches!(
        s.run(c.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        })
    ));
    s.with_device(|m, _| m.inject(Event::Stuck(false)));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.block.tags()), 0);
    s.with_device(|m, _| m.inject(Event::Busy));
    assert_eq!(c.start(&s), Err(Fault::Busy.into()));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(STMTCSR)) & 1, 1);
}
#[test]
fn ignored() {
    let s = sink();
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), STIMULUS), config()).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.inject(Event::Ignore(STMSPER.offset)));
    assert_eq!(c.ports(&s, 1), Err(Fault::Context.into()));
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, ZeroMmio, config()).unwrap();
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
