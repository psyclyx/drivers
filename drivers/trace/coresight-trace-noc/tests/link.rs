//! Users, packets, failures and removal.
use core::num::NonZeroU32;
use coresight::{PortError, TraceId};
use coresight_trace_noc::{
    Controller, Error, Fault, Invalid, Layout, Packets, State, Unsupported, Variant,
    regs::{CTRL, FREQVAL, MAP, SYNCR, XLD},
};
use coresight_trace_noc_model::{Model, Packet};
use hw::AmbaId;
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

/// Inputs of the aggregating NoC of the board.
const AGGREGATOR: u32 = 0x01ff_3300;

fn world(layout: Layout) -> Sim<Model> {
    Sim::new(Model::new(layout), DMA_BASE)
}
fn packets(layout: Layout) -> Packets {
    Packets {
        frequency: NonZeroU32::new(19_200_000),
        ..Packets::new(layout, TraceId::new(0x45).unwrap())
    }
}
fn word(s: &Sim<Model>, r: hw::Reg<u32>) -> u32 {
    s.with_device(|m, _| m.word(r))
}
#[test]
fn interconnect_noc() {
    let s = world(Layout::V1);
    // Bits the boot code left are kept.
    s.with_device(|m, _| m.set(CTRL, 0x40));
    let mut c = Controller::new(s.mmio(), 0x1000, Variant::Interconnect, 0b1110).unwrap();
    assert_eq!(s.trace().len(), 0);
    c.acquire(&s, 1).unwrap();
    c.acquire(&s, 1).unwrap();
    c.acquire(&s, 3).unwrap();
    assert_eq!(
        (word(&s, CTRL), word(&s, XLD), word(&s, SYNCR)),
        (0x41, 0, 0)
    );
    assert_eq!(c.routes().users(1), Ok(2));
    c.release(&s, 1).unwrap();
    c.release(&s, 3).unwrap();
    assert_eq!(c.state(), State::Open);
    c.release(&s, 1).unwrap();
    assert_eq!((c.state(), word(&s, CTRL)), (State::Closed, 0));
    // One read to open, one read back per change.
    assert_eq!(s.trace().len(), 5);
    assert_eq!(c.flush(), Err(Unsupported::Packets.into()));
    assert_eq!(c.flushed(), Err(Unsupported::Packets.into()));
    assert_eq!(c.send_frequency(), Err(Unsupported::Packets.into()));
}
#[test]
fn aggregator_packets() {
    for (layout, control, request) in [(Layout::V1, 0x101, 1 << 5), (Layout::V2, 0x201, 1 << 6)] {
        let s = world(layout);
        let p = packets(layout);
        let mut c = Controller::new(s.mmio(), 0x4200, Variant::Aggregator(p), AGGREGATOR).unwrap();
        assert_eq!(c.flush(), Err(Invalid::State.into()));
        c.acquire(&s, 24).unwrap();
        assert_eq!(word(&s, CTRL), control);
        assert_eq!(word(&s, XLD), 0x45);
        assert_eq!(word(&s, SYNCR), 0xffff);
        assert_eq!(word(&s, FREQVAL), 19_200_000);
        c.flush().unwrap();
        assert_eq!(word(&s, CTRL), control | 2);
        assert!(!c.flushed().unwrap());
        s.with_device(|m, _| m.finish_flush());
        assert!(c.flushed().unwrap());
        // A frequency packet does not repeat the flush, nor the reverse.
        c.send_frequency().unwrap();
        assert_eq!(word(&s, CTRL), control | 4 | request);
        c.flush().unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.flushes, 2);
            let want = Packet {
                id: 0x45,
                frequency: 19_200_000,
                time: true,
            };
            assert_eq!(m.packets, [want]);
        });
        c.release(&s, 24).unwrap();
        assert_eq!(word(&s, CTRL), 0);
    }
    // Without a frequency its register keeps what it had.
    let s = world(Layout::V2);
    s.with_device(|m, _| m.set(FREQVAL, 7));
    let p = Packets {
        frequency: None,
        flag_time: true,
        frequency_time: false,
        ..packets(Layout::V2)
    };
    let mut c = Controller::new(s.mmio(), 0x4200, Variant::Aggregator(p), 1).unwrap();
    c.acquire(&s, 0).unwrap();
    assert_eq!((word(&s, CTRL), word(&s, FREQVAL)), (0x101, 7));
}
#[test]
fn wrong_requests() {
    let s = world(Layout::V1);
    let new = |bytes, inputs| Controller::new(s.mmio(), bytes, Variant::Interconnect, inputs);
    assert_eq!(new(0x23, 1).err(), Some(Invalid::Window.into()));
    assert_eq!(
        new(0x24, 0).err(),
        Some(Invalid::Port(PortError::Mask).into())
    );
    let mut c = new(0x24, 0b10).unwrap();
    assert_eq!(
        c.acquire(&s, 0),
        Err(Invalid::Port(PortError::Port(0)).into())
    );
    assert_eq!(
        c.release(&s, 1),
        Err(Invalid::Port(PortError::Unused).into())
    );
    assert_eq!((c.state(), s.trace().len()), (State::Closed, 0));
}
#[test]
fn identity() {
    // The revision and the last digits of the part do not matter.
    for (id, good) in [
        (0x000f_0c00, true),
        (0x001f_0c7f, true),
        (0x000b_b909, false),
    ] {
        let s = Sim::new(Model::new(Layout::V1).with_id(AmbaId(id)), DMA_BASE);
        let c = Controller::new(s.mmio(), 0x1000, Variant::Interconnect, 1).unwrap();
        let want = if good {
            Ok(AmbaId(id))
        } else {
            Err(Unsupported::Identity.into())
        };
        assert_eq!(c.identify(None), want);
        // The number from the device tree needs no register.
        let n = s.trace().len();
        assert_eq!(c.identify(Some(AmbaId(id))), want);
        assert_eq!(s.trace().len(), n);
    }
}
#[test]
fn failures_and_power_loss() {
    let s = world(Layout::V2);
    let v = Variant::Aggregator(packets(Layout::V2));
    let mut c = Controller::new(s.mmio(), 0x4200, v, AGGREGATOR).unwrap();
    s.with_device(|m, _| m.stuck = 1);
    let stuck = Error::Device(Fault::Component(coresight::Fault::Write(8).into()));
    assert_eq!(c.acquire(&s, 8), Err(stuck));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.acquire(&s, 8), Err(Invalid::State.into()));
    assert_eq!(c.release(&s, 8), Err(Invalid::State.into()));
    // The failed user was not counted, so recovery closes the link.
    s.with_device(|m, _| m.stuck = 0);
    c.recover(&s).unwrap();
    assert_eq!((c.state(), word(&s, CTRL)), (State::Closed, 0));
    c.acquire(&s, 8).unwrap();
    s.with_device(|m, _| m.power_loss());
    c.recover(&s).unwrap();
    assert_eq!((c.state(), word(&s, XLD)), (State::Open, 0x45));
    assert!(s.with_device(|m, _| m.passes()));
    c.acquire(&s, 9).unwrap();
    c.stop(&s).unwrap();
    assert_eq!((c.routes().enabled(), word(&s, CTRL)), (0, 0));
}
fn cycle(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = world(Layout::V2);
    let v = Variant::Aggregator(packets(Layout::V2));
    let mut c = Controller::new(Faulty::new(s.mmio(), plan), 0x4200, v, AGGREGATOR).unwrap();
    let r = (|| {
        c.identify(None)?;
        c.acquire(&s, 8)?;
        c.flush()?;
        c.flushed()?;
        c.send_frequency()?;
        c.release(&s, 8)
    })();
    if r.is_err() && c.state() != State::Closed {
        assert_eq!(c.stop(&s), Err(Error::Gone));
        assert_eq!(c.state(), State::Failed);
    }
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = cycle(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(cycle(&Removal::after(k)).1, Err(Error::Gone), "k={k}");
    }
}
proptest! {
    /// The link is open exactly while anybody uses it.
    #[test]
    fn users(ops in proptest::collection::vec((any::<bool>(), 0..4u8), 0..60)) {
        let s = world(Layout::V1);
        let mut c = Controller::new(s.mmio(), 0x1000, Variant::Interconnect, 0b1011).unwrap();
        let mut users = [0u32; 4];
        for (add, port) in ops {
            let n = &mut users[usize::from(port)];
            let good = port != 2 && (add || *n > 0);
            let r = if add { c.acquire(&s, port) } else { c.release(&s, port) };
            prop_assert_eq!(r.is_ok(), good);
            if good {
                *n = if add { *n + 1 } else { *n - 1 };
            }
            let open = users.iter().any(|n| *n > 0);
            prop_assert_eq!(s.with_device(|m, _| m.passes()), open);
            prop_assert_eq!(c.state() == State::Open, open);
        }
    }
}
