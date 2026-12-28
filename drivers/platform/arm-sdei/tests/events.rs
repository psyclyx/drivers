//! Events against firmware that tracks each CPU.
use arm_sdei::{
    Controller, Error, Fault, Handler, Info, Invalid, State, Status, Unsupported,
    call::{self, QCOM_WATCHDOG_BITE as BITE, SOFTWARE},
};
use arm_sdei_model::{DENIED, Firmware, INVALID, NOT_SUPPORTED, PENDING};
use hw::NopHal;
use proptest::prelude::*;

const PRIVATE: u32 = 0x10;
const fn handler(argument: u64) -> Handler {
    Handler {
        entry: 0xffff_8000_0800_0000,
        argument,
    }
}
type Events = Controller<4>;
fn refused(s: Status) -> Error {
    Fault::Refused(s).into()
}
/// Two CPUs with a started controller.
fn world() -> (Firmware, Events) {
    let mut fw = Firmware::default();
    let mut events = Events::new();
    for cpu in 0..2 {
        fw.cpu = cpu;
        call::reset_cpu(&mut fw).unwrap();
    }
    let v = events.start(&NopHal, &mut fw).unwrap();
    assert_eq!((v.major, v.minor), (1, 0));
    for cpu in 0..2 {
        fw.cpu = cpu;
        call::unmask(&mut fw).unwrap();
    }
    (fw, events)
}
fn on_both(fw: &mut Firmware, mut f: impl FnMut(&mut Firmware, u8)) {
    for cpu in 0..2 {
        fw.cpu = cpu;
        f(fw, cpu);
    }
}
/// What the SM8850 does: the watchdog bites on one CPU, which signals the
/// others.
#[test]
fn watchdog_bite() {
    let (mut fw, mut events) = world();
    let shared = Info {
        shared: true,
        critical: false,
    };
    assert_eq!(events.add(&mut fw, BITE, handler(1)), Ok(shared));
    let private = events.add(&mut fw, SOFTWARE, handler(2)).unwrap();
    assert!(!private.shared);
    events.register(&mut fw, 1, BITE).unwrap();
    events.enable(&mut fw, 1, BITE).unwrap();
    on_both(&mut fw, |fw, cpu| {
        events.register(fw, cpu, SOFTWARE).unwrap();
        events.enable(fw, cpu, SOFTWARE).unwrap();
    });
    fw.cpu = 0;
    assert!(fw.raise(BITE));
    assert_eq!(call::context(&mut fw, 17), Ok(0x111));
    let r = call::context(&mut fw, 18);
    assert_eq!(r, Err(Invalid::Register(18).into()));
    call::signal(&mut fw, 1).unwrap();
    let entry = handler(0).entry;
    assert_eq!(fw.calls, [(0, BITE, entry, 1), (1, SOFTWARE, entry, 2)]);
    assert_eq!(call::signal(&mut fw, 64), Err(refused(Status::Parameters)));
}
#[test]
fn masked_cpus_get_signals_later() {
    let (mut fw, mut events) = world();
    events.add(&mut fw, SOFTWARE, handler(0)).unwrap();
    on_both(&mut fw, |fw, cpu| {
        events.register(fw, cpu, SOFTWARE).unwrap();
        events.enable(fw, cpu, SOFTWARE).unwrap();
    });
    call::mask(&mut fw).unwrap();
    fw.cpu = 0;
    call::signal(&mut fw, 1).unwrap();
    assert_eq!(fw.calls.len(), 0);
    fw.cpu = 1;
    call::unmask(&mut fw).unwrap();
    assert_eq!(fw.calls.len(), 1);
}
#[test]
fn hotplug() {
    let (mut fw, mut events) = world();
    let private = events.add(&mut fw, PRIVATE, handler(3)).unwrap();
    assert!(private.critical);
    events.add(&mut fw, BITE, handler(1)).unwrap();
    events.register(&mut fw, 1, BITE).unwrap();
    on_both(&mut fw, |fw, cpu| {
        events.register(fw, cpu, PRIVATE).unwrap();
        events.enable(fw, cpu, PRIVATE).unwrap();
    });
    // All CPUs lose it, as in hibernation, and get it back.
    on_both(&mut fw, |fw, cpu| {
        events.cpu_down(fw, cpu).unwrap();
        assert_eq!(fw.slot(PRIVATE).handler, None);
        assert!(fw.slot(BITE).handler.is_some());
    });
    assert_eq!(fw.open, 0);
    on_both(&mut fw, |fw, cpu| {
        events.cpu_up(fw, cpu).unwrap();
        assert!(fw.raise(PRIVATE));
        fw.finish(PRIVATE);
    });
    // One that is held back stays so.
    on_both(&mut fw, |fw, cpu| {
        events.disable(fw, cpu, PRIVATE).unwrap();
    });
    events.cpu_down(&mut fw, 1).unwrap();
    events.cpu_up(&mut fw, 1).unwrap();
    assert!(fw.slot(PRIVATE).handler.is_some());
    assert!(!fw.raise(PRIVATE));
    // A failure does not keep the CPU masked.
    events.cpu_down(&mut fw, 1).unwrap();
    fw.refuse = Some((1, DENIED));
    let r = events.cpu_up(&mut fw, 1);
    assert_eq!(r, Err(refused(Status::Denied)));
    assert_eq!(fw.open, 0b11);
    // Taken back for good.
    fw.cpu = 0;
    events.unregister(&mut fw, 0, PRIVATE).unwrap();
    events.remove(PRIVATE).unwrap();
    fw.cpu = 1;
    events.cpu_up(&mut fw, 1).unwrap();
    assert_eq!(fw.slot(PRIVATE).handler, None);
}
#[test]
fn unregister_while_it_runs() {
    let (mut fw, mut events) = world();
    events.add(&mut fw, BITE, handler(1)).unwrap();
    events.register(&mut fw, 0, BITE).unwrap();
    events.enable(&mut fw, 0, BITE).unwrap();
    assert!(fw.raise(BITE));
    let pending = Err(refused(Status::Pending));
    assert_eq!(events.unregister(&mut fw, 0, BITE), pending);
    assert_eq!(events.unregister(&mut fw, 0, BITE), pending);
    assert_eq!(events.remove(BITE), Err(Invalid::Event(BITE).into()));
    fw.finish(BITE);
    assert_eq!(events.unregister(&mut fw, 0, BITE), Ok(()));
    events.remove(BITE).unwrap();
    assert_eq!(events.info(BITE), None);
    // Denied without a pending one is an error.
    events.add(&mut fw, BITE, handler(1)).unwrap();
    events.register(&mut fw, 0, BITE).unwrap();
    fw.refuse = Some((7, DENIED));
    let r = events.unregister(&mut fw, 0, BITE);
    assert_eq!(r, Err(refused(Status::Denied)));
}
#[test]
fn bad_requests() {
    let mut fw = Firmware::default();
    let mut events = Controller::<1>::default();
    let state = Err(Invalid::State.into());
    assert_eq!(events.stop(&NopHal, &mut fw), state);
    assert_eq!(events.remove(0), state);
    assert_eq!(events.cpu_up(&mut fw, 0), state);
    events.start(&NopHal, &mut fw).unwrap();
    assert!(events.start(&NopHal, &mut fw).is_err());
    let none = |id| Err(Invalid::Event(id).into());
    assert_eq!(events.register(&mut fw, 0, 5), none(5));
    let r = events.add(&mut fw, 5, handler(0));
    assert_eq!(r, Err(refused(Status::Parameters)));
    events.add(&mut fw, 0, handler(0)).unwrap();
    assert_eq!(events.enable(&mut fw, 0, 0), none(0));
    assert_eq!(events.disable(&mut fw, 0, 0), none(0));
    assert_eq!(events.unregister(&mut fw, 0, 0), none(0));
    let r = events.add(&mut fw, 0, handler(0));
    assert_eq!(r, Err(Invalid::Event(0).into()));
    let r = events.add(&mut fw, BITE, handler(0));
    assert_eq!(r, Err(Invalid::Full.into()));
    let r = events.register(&mut fw, 64, 0);
    assert_eq!(r, Err(Invalid::Cpu(64).into()));
    events.register(&mut fw, 0, 0).unwrap();
    assert_eq!(events.register(&mut fw, 0, 0), none(0));
    events.stop(&NopHal, &mut fw).unwrap();
    assert_eq!(events.state(), State::Stopped);
    // A new start forgets all events.
    events.start(&NopHal, &mut fw).unwrap();
    assert_eq!(events.info(0), None);
}
#[test]
fn versions_and_codes() {
    let mut fw = Firmware::default();
    let mut events = Events::new();
    let mut start = |version| {
        fw.version = version;
        events.start(&NopHal, &mut fw).map(|v| v.minor)
    };
    let function = Err(Unsupported::Function.into());
    assert_eq!(start(NOT_SUPPORTED), function);
    assert_eq!(start(2 << 48), Err(Unsupported::Version(2).into()));
    let all = [
        (INVALID, Status::Parameters),
        (DENIED, Status::Denied),
        (PENDING, Status::Pending),
        (-10, Status::Resources),
        (-7, Status::Other(-7)),
    ];
    for (v, status) in all {
        let e = refused(status);
        assert_eq!(start(v), Err(e), "{e}");
    }
    assert_eq!(start(1 << 48 | 2 << 32 | 9), Ok(2));
}
#[test]
fn frames() {
    // SDEI_EVENT_COMPLETE and SDEI_EVENT_COMPLETE_AND_RESUME.
    assert_eq!(call::complete(true)[..2], [0xc400_0025, 0]);
    assert_eq!(call::complete(false)[..2], [0xc400_0025, 1]);
    assert_eq!(call::resume(0x1234)[..2], [0xc400_0026, 0x1234]);
}
/// Take the firmware away at each call.
#[test]
fn removal() {
    let run = |left: Option<usize>| -> (usize, Result<(), Error>) {
        let mut fw = Firmware {
            calls_left: left,
            ..Firmware::default()
        };
        let r = (|| {
            let m = &mut fw;
            let mut events = Events::new();
            call::reset_cpu(m)?;
            events.start(&NopHal, m)?;
            call::unmask(m)?;
            for id in [PRIVATE, BITE] {
                events.add(m, id, handler(0))?;
                events.register(m, 0, id)?;
                events.enable(m, 0, id)?;
            }
            events.cpu_down(m, 0)?;
            events.cpu_up(m, 0)?;
            for id in [PRIVATE, BITE] {
                events.disable(m, 0, id)?;
                events.unregister(m, 0, id)?;
                events.remove(id)?;
            }
            events.stop(&NopHal, m)
        })();
        (fw.count, r)
    };
    let (calls, r) = run(None);
    r.unwrap();
    println!("{calls} calls");
    for k in 0..calls {
        assert_eq!(run(Some(k)).1, Err(Error::Gone), "k={k}");
    }
}
#[test]
fn send() {
    hw::testing::assert_send(&Events::new());
}
proptest! {
    // Controller and firmware agree on every event after any calls.
    #[test]
    fn same_state(steps in prop::collection::vec((0u8..6, 0u8..2, 0usize..3), 0..60)) {
        let (mut fw, mut events) = world();
        let ids = [SOFTWARE, PRIVATE, BITE];
        for id in ids {
            events.add(&mut fw, id, handler(id.into())).unwrap();
        }
        for (what, cpu, i) in steps {
            fw.cpu = cpu;
            let id = ids[i];
            let r = match what {
                0 => events.register(&mut fw, cpu, id),
                1 => events.enable(&mut fw, cpu, id),
                2 => events.disable(&mut fw, cpu, id),
                3 => events.unregister(&mut fw, cpu, id),
                4 => events.cpu_down(&mut fw, cpu),
                _ => events.cpu_up(&mut fw, cpu),
            };
            // The controller catches all misuse before the firmware does.
            prop_assert!(!matches!(r, Err(Error::Device(_))), "{:?}", r);
            let there = fw.slot(id).handler.is_some();
            match what {
                0 => prop_assert!(there),
                1 | 2 => prop_assert_eq!(r.is_ok(), there),
                3 => prop_assert!(!there),
                _ => prop_assert!(r.is_ok()),
            }
        }
    }
}
