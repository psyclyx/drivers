//! Discovery, register order, failed and dropped requests.
use coresight::TraceId;
use coresight_uetm::{
    Controller, Error, Fault, Invalid, Kind, Place, Program, State, Trigger, Unit, Unsupported,
    find, regs::MAP, wire,
};
use coresight_uetm_model::{Call, Model, Scmi, record};
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn id() -> TraceId {
    TraceId::new(0x25).unwrap()
}
fn world() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
/// Every word of the image has a value of its own.
fn numbered() -> Program {
    let mut n = 0x100;
    let mut next = || {
        n += 1;
        n
    };
    let mut p = Program {
        analyser: next(),
        analyser_uncore: [next(), next()],
        bus: u64::MAX,
        control: next(),
        ..Program::default()
    };
    for s in &mut p.states {
        *s = Trigger {
            data_mask: [next(), next()],
            trigger_mask: [next(), next()],
            data_match: [next(), next()],
            trigger_match: [next(), next()],
            control: next(),
            counter: [next(), next()],
        };
    }
    p.difference_mask = [next(), next()];
    p.register_unit = next();
    p.load_store = next();
    p.mmu = next();
    p
}
#[test]
fn every_node_of_the_board_has_a_monitor() {
    let s = world();
    let mut fw = Scmi::canoe();
    let mut seen = Vec::new();
    let mut places = vec![
        Place::Uncore(0),
        Place::Uncore(1),
        Place::Matrix(0),
        Place::Matrix(1),
    ];
    for (cluster, cores) in [(0, 6), (1, 2)] {
        places.extend((0..cores).map(|core| Place::Core { cluster, core }));
    }
    for place in places {
        let u = s.run(find(&mut fw, place)).unwrap();
        assert_eq!(Some(u), fw.units[u.index as usize]);
        assert!(u.is_at(place));
        seen.push(u.index);
    }
    seen.sort_unstable();
    assert_eq!(seen, (0..12).collect::<Vec<_>>());
    assert_eq!(
        s.run(find(&mut fw, Place::Matrix(2))),
        Err(Unsupported::Absent.into())
    );
}
#[test]
fn records_that_do_not_help() {
    let s = world();
    // An unreadable one is skipped.
    let mut fw = Scmi::canoe();
    fw.units[0] = None;
    assert_eq!(s.run(find(&mut fw, Place::Uncore(0))).unwrap().index, 6);
    // Too small a window, or none, is the fault of the firmware.
    for (size, base) in [
        (31 * 8 - 1, 0x1000),
        (4096, 0),
        (4096, 4),
        (4096, u64::MAX - 7),
    ] {
        let mut fw = Scmi::canoe();
        let u = fw.units[0].as_mut().unwrap();
        (u.size, u.base) = (size, base);
        let place = Place::Core {
            cluster: 0,
            core: 0,
        };
        assert_eq!(
            s.run(find(&mut fw, place)),
            Err(Error::Device(Fault::Record(size)))
        );
    }
    let mut raw = record(Scmi::canoe().units[0].unwrap());
    raw[0] = 3;
    assert_eq!(Unit::parse(0, &raw), None);
    // No firmware, no monitors.
    let mut fw = Scmi {
        fail: Some((0, hw::Kind::Unsupported, false)),
        ..Scmi::canoe()
    };
    assert_eq!(
        s.run(find(&mut fw, Place::Uncore(0))),
        Err(Error::Device(Fault::Firmware(hw::Kind::Unsupported)))
    );
}
#[test]
fn register_order() {
    let p = numbered();
    let bus = !0x7f | 0x25;
    let states = &p.states;
    for (kind, words, lanes) in [
        (Kind::Core, 31, 1),
        (Kind::Uncore, 54, 2),
        (Kind::Matrix, 52, 2),
    ] {
        assert_eq!(kind.words(), words);
        let mut want = vec![
            if kind == Kind::Uncore {
                p.analyser_uncore[0]
            } else {
                p.analyser
            },
            bus,
            p.control,
        ];
        for field in [
            |s: &Trigger| s.data_mask,
            |s: &Trigger| s.trigger_mask,
            |s: &Trigger| s.data_match,
            |s: &Trigger| s.trigger_match,
        ] {
            for s in states {
                want.extend_from_slice(&field(s)[..lanes]);
            }
        }
        want.extend(states.iter().map(|s| s.control));
        for s in states {
            want.extend_from_slice(&s.counter[..lanes]);
        }
        if kind == Kind::Uncore {
            want.extend([p.analyser_uncore[1], p.analyser]);
        }
        want.extend_from_slice(&p.difference_mask[..lanes]);
        want.extend([p.register_unit, p.load_store, p.mmu]);
        assert_eq!(want.len(), words);
        assert_eq!(p.words(kind, id()).collect::<Vec<_>>(), want);
    }
}
fn unit(s: &Sim<Model>, fw: &mut Scmi) -> Unit {
    s.run(find(fw, Place::Uncore(1))).unwrap()
}
#[test]
fn run_and_stop() {
    let s = world();
    let mut fw = Scmi::canoe();
    let u = unit(&s, &mut fw);
    assert_eq!(
        Controller::new(s.mmio(), 54 * 8 - 1, u).err(),
        Some(Invalid::Window.into())
    );
    let mut c = Controller::new(s.mmio(), 54 * 8, u).unwrap();
    assert_eq!(s.trace().len(), 0);
    assert_eq!(s.run(c.start(&s, &mut fw)), Err(Invalid::State.into()));
    c.load(&s, id(), &numbered()).unwrap();
    fw.calls.clear();
    s.run(c.start(&s, &mut fw)).unwrap();
    assert_eq!(fw.calls, [Call::Set(u.index), Call::Start(u.index)]);
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.load(&s, id(), &numbered()), Err(Invalid::State.into()));
    let words = s.with_device(|m, _| m.words);
    assert_eq!(
        words[..],
        numbered().words(u.kind, id()).collect::<Vec<_>>()
    );
    s.run(c.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.running, [0; 0]);
    // A second stop asks nobody.
    let calls = fw.calls.len();
    s.run(c.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.calls.len(), calls);
    assert_eq!(c.state(), State::Idle);
}
#[test]
fn refused_lost_and_dropped_requests() {
    let s = world();
    // Refused configuration: nothing runs, another try is possible.
    let mut fw = Scmi::canoe();
    let u = unit(&s, &mut fw);
    let mut c = Controller::new(s.mmio(), 4096, u).unwrap();
    c.load(&s, id(), &Program::default()).unwrap();
    fw.fail = Some((fw.calls.len(), hw::Kind::Invalid, false));
    assert!(s.run(c.start(&s, &mut fw)).is_err());
    assert_eq!(c.state(), State::Loaded);
    // The reply to the start is lost, though it ran.
    fw.fail = Some((fw.calls.len() + 1, hw::Kind::Timeout, true));
    assert_eq!(
        s.run(c.start(&s, &mut fw)),
        Err(Error::Device(Fault::Firmware(hw::Kind::Timeout)))
    );
    assert_eq!((c.state(), fw.running.len()), (State::Running, 1));
    // So is the stop, which did not run.
    fw.fail = Some((fw.calls.len(), hw::Kind::Timeout, false));
    assert!(s.run(c.stop(&s, &mut fw)).is_err());
    assert_eq!((c.state(), fw.running.len()), (State::Running, 1));
    s.run(c.stop(&s, &mut fw)).unwrap();
    assert_eq!((c.state(), fw.running.len()), (State::Idle, 0));
    // A dropped start.
    c.load(&s, id(), &Program::default()).unwrap();
    fw.hang = Some(fw.calls.len() + 1);
    assert_eq!(s.run_within(ms(5), c.start(&s, &mut fw)), None);
    assert_eq!((c.state(), fw.running.len()), (State::Running, 1));
    s.run(c.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.running.len(), 0);
}
fn cycle(plan: &Removal, vanish_at: Option<usize>) -> (Sim<Model>, Result<(), Error>, usize) {
    let s = world();
    let mut fw = Scmi {
        vanish_at,
        ..Scmi::canoe()
    };
    let r = s.run(async {
        let u = find(&mut fw, Place::Matrix(1)).await?;
        let mut c = Controller::new(Faulty::new(s.mmio(), plan), 4096, u)?;
        c.load(&s, id(), &numbered())?;
        c.start(&s, &mut fw).await?;
        c.stop(&s, &mut fw).await
    });
    let calls = fw.calls.len();
    (s, r, calls)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r, calls) = cycle(&plan, None);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    assert_eq!(plan.accesses(), 52);
    println!("{} accesses, {calls} calls", plan.accesses());
    // Registers are only written, so only the firmware can tell a loss.
    for k in 0..=plan.accesses() {
        cycle(&Removal::after(k), None).1.unwrap();
    }
    for k in 0..=calls {
        let r = cycle(&Removal::after(u64::MAX), Some(k)).1;
        assert_eq!(
            r,
            if k < calls { Err(Error::Gone) } else { Ok(()) },
            "k={k}"
        );
    }
}
#[test]
fn send() {
    let s = world();
    let mut fw = Scmi::canoe();
    {
        let f = find(&mut fw, Place::Uncore(0));
        hw::testing::assert_send(&f);
        println!("find {}", size_of_val(&f));
    }
    let u = unit(&s, &mut fw);
    let nop = hw::NopHal::new();
    let mut c = Controller::new(hw::ArrayMmio::<108>::new(), 432, u).unwrap();
    {
        let f = c.start(&nop, &mut fw);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    let f = c.stop(&nop, &mut fw);
    hw::testing::assert_send(&f);
    println!("stop {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn records(raw in any::<[u8; wire::RECORD]>(), index in any::<u32>()) {
        if let Some(u) = Unit::parse(index, &raw) {
            prop_assert_eq!(record(u), raw);
            prop_assert_eq!(u.index, index);
        }
    }
}
