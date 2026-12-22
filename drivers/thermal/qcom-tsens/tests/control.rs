//! TSENS 2.6 measurement, interrupts and group recovery.
use hw::{
    Instant, NopHal,
    mmio::Window,
    testing::ZeroMmio,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_tsens::{
    Config, Controller, Error, Events, Fault, Invalid, Quality, Reader, Recovery, Sample, State,
    Timeouts, Trips, Unsupported, Wait, Zero, recover,
    regs::{
        TSENS_TM_SN_STATUS_VALID_BIT, TSENS_TM_SN_UPPER_LOWER_THRESHOLD,
        TSENS_TM_UPPER_LOWER_INT_MASK,
    },
    wire::{decode, encode, pair},
};
use qcom_tsens_model::{Injection, Model, ROOT, Reset};
use sim::{Access, DMA_BASE, Sim, SimMmio};
const CFG: Config = Config {
    zero: true,
    ..Config::V26
};
const TRIPS: Trips = Trips {
    low: Some(-2000),
    high: Some(80_000),
};
type Tsens = Controller<Window<SimMmio<Model>>>;
fn world() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
fn start(s: &Sim<Model>) -> Tsens {
    let view = |addr| Window::new(s.mmio(), addr);
    let mut c = Controller::new(view(ROOT), view(0), CFG);
    assert_eq!(c.start(s).unwrap().sensors, 0x8005);
    c
}
fn event(c: &mut Tsens) -> Events {
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    c.on_irq(irq).unwrap()
}
#[test]
fn sensors_and_zero() {
    let s = world();
    let mut c = start(&s);
    assert_eq!(c.critical(15), Ok(115_000));
    assert_eq!(c.critical(1), Err(Error::Invalid(Invalid::Sensor(1))));
    assert_eq!(
        c.set_trips(&s, 16, TRIPS),
        Err(Error::Invalid(Invalid::Sensor(16)))
    );
    s.with_device(|d, _| d.inject(Injection::Freezing(true)));
    assert_eq!(
        c.zero(),
        Ok(Zero {
            set: -1000,
            reset: 2000,
            status: 1
        })
    );
    c.stop(&s).unwrap();
    assert_eq!(s.run(c.sample(&s, 0)), Err(Error::Invalid(Invalid::State)));
    s.with_device(|d, _| d.inject(Injection::Disabled(true)));
    assert_eq!(c.start(&s), Err(Error::Unsupported(Unsupported::Disabled)));
}
#[test]
fn first_conversion_and_three_samples() {
    let s = world();
    let c = start(&s);
    let at = Instant::from_nanos(1_500_000);
    s.with_device(|d, _| {
        d.inject(Injection::Ready(Some(at)));
        d.readings(
            0,
            &[
                1,
                3,
                0xff5 | TSENS_TM_SN_STATUS_VALID_BIT,
                1,
                2,
                2,
                3,
                3,
                4,
                5,
                6,
                7,
            ],
        );
    });
    for (milli, quality) in [
        (-1100, Quality::Valid),
        (200, Quality::Repeated),
        (300, Quality::Repeated),
        (500, Quality::Unstable),
    ] {
        assert_eq!(s.run(c.sample(&s, 0)), Ok(Sample { milli, quality }));
    }
    assert_eq!(s.now(), at);
}
#[test]
fn a_reader_never_writes() {
    let s = world();
    let view = |addr| Window::new(s.mmio(), addr);
    let first = Timeouts::LINUX.first;
    let r = Reader::new(&view(ROOT), view(0)).unwrap();
    assert_eq!(r.sensors(), 0x8005);
    s.with_device(|d, _| d.temperature(15, -2500));
    let sample = s.run(r.sample(&s, first, 15)).unwrap();
    assert_eq!(sample.milli, -2500);
    assert_eq!(
        s.run(r.sample(&s, first, 1)),
        Err(Error::Invalid(Invalid::Sensor(1)))
    );
    let trace = s.trace();
    assert!(!trace.iter().any(|a| matches!(a, Access::Write { .. })));
    s.with_device(|d, _| d.inject(Injection::Disabled(true)));
    assert_eq!(
        Reader::new(&view(ROOT), view(0)).err(),
        Some(Error::Unsupported(Unsupported::Disabled))
    );
}
#[test]
fn latch_mask_and_rearm() {
    let s = world();
    let mut c = start(&s);
    c.set_trips(&s, 15, TRIPS).unwrap();
    c.set_trips(&s, 2, TRIPS).unwrap();
    s.with_device(|d, _| {
        d.temperature(15, -2500);
        d.temperature(2, 85_100);
        d.temperature(2, 27_000);
    });
    assert!(s.irq_asserted());
    let e = event(&mut c);
    assert_eq!((e.upper, e.lower, e.rearmed), (0, 0x8000, 1 << 18));
    assert!(!s.irq_asserted());
    assert_eq!(c.trips(2), Ok(TRIPS));
    assert_eq!(c.trips(15).unwrap().low, None);
    s.with_device(|d, _| d.temperature(2, 80_000));
    assert_eq!(event(&mut c).upper, 4);
    assert_eq!(c.trips(2).unwrap().high, None);
    c.stop(&s).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.reg(TSENS_TM_UPPER_LOWER_INT_MASK), u32::MAX);
        assert_eq!(d.reg(TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(2, 4)), 0);
    });
}
#[test]
fn bark_and_critical_in_one_pass() {
    let s = world();
    let mut c = start(&s);
    s.with_device(|d, _| {
        d.temperature(0, 116_000);
        d.inject(Injection::Bark(100));
        d.inject(Injection::Cycle);
    });
    let e = event(&mut c);
    assert_eq!(e.watchdog, Some(100));
    assert!(e.escalate && !e.cycle);
    assert_eq!(e.critical, 1);
    assert!(!s.irq_asserted());
    s.with_device(|d, _| d.temperature(0, 120_000));
    assert!(!s.irq_asserted());
    c.arm_critical(0).unwrap();
    assert!(s.irq_asserted());
    assert_eq!(event(&mut c).critical, 1);
}
#[test]
fn invalid_trips_do_not_replace_armed_ones() {
    let s = world();
    let mut c = start(&s);
    c.set_trips(&s, 0, TRIPS).unwrap();
    for (lo, hi) in [(1000, 1099), (0, -200), (-300_000, 80_000), (100, 204_800)] {
        assert!(
            c.set_trips(
                &s,
                0,
                Trips {
                    low: Some(lo),
                    high: Some(hi)
                }
            )
            .is_err()
        );
        assert_eq!(c.trips(0), Ok(TRIPS));
    }
}
#[test]
fn group_reset_via_smccc() {
    use qcom_scm_model::{Conduit, Model as Firmware};
    let a = world();
    let b = world();
    let mut group = [start(&a), start(&b)];
    for c in &mut group {
        c.set_trips(&a, 15, TRIPS).unwrap();
    }
    a.with_device(|d, _| d.inject(Injection::Ready(None)));
    b.with_device(|d, _| d.inject(Injection::Stall(2)));
    assert!(matches!(
        a.run(group[0].sample(&a, 15)),
        Err(Error::Timeout {
            waiting_for: Wait::FirstRound,
            ..
        })
    ));
    assert_eq!(a.now().as_nanos(), 2_500_000);
    let fw = Sim::new(Firmware::default(), DMA_BASE);
    let bus = Conduit::new(&fw, fw.mmio());
    let mut transport =
        qcom_scm::Controller::new(bus, fw.alloc(64, 64), qcom_scm::Config::probe(3));
    transport.start(&a).unwrap();
    let mut reset = Reset {
        bus: transport,
        group: &[&a, &b],
    };
    a.run(recover(&mut group, 0, &mut reset, &a, Recovery::LINUX))
        .unwrap();
    assert_eq!(a.now().as_nanos(), 6_500_000);
    fw.with_device(|d, _| {
        assert_eq!(d.requests.len(), 4);
        assert_eq!(d.requests[1].function.raw(), 0x4000_1e05);
    });
    for (s, c) in [&a, &b].into_iter().zip(&mut group) {
        assert_eq!(c.state(), State::Running);
        s.with_device(|d, _| {
            assert_eq!(d.resets, 3);
            d.temperature(15, 81_000);
        });
        assert_eq!(s.run(c.sample(s, 15)).unwrap().milli, 81_000);
        assert_eq!(event(c).upper, 0x8000);
    }
}
#[test]
fn cancellation_and_failure() {
    let s = world();
    let mut group = [start(&s)];
    let mut bus = scm_model::Model::default();
    s.with_device(|d, _| d.inject(Injection::Locked(true)));
    assert!(
        s.run_within(
            us(500),
            recover(&mut group, 0, &mut bus, &s, Recovery::LINUX)
        )
        .is_none()
    );
    assert_eq!(group[0].state(), State::Recovering);
    assert_eq!(group[0].zero(), Err(Error::Invalid(Invalid::State)));
    assert!(matches!(
        s.run(recover(&mut group, 0, &mut bus, &s, Recovery::LINUX)),
        Err(Error::Timeout {
            waiting_for: Wait::Write,
            ..
        })
    ));
    assert_eq!(bus.calls.len(), 0);
    s.with_device(|d, _| d.inject(Injection::Locked(false)));
    bus.status(45);
    assert_eq!(
        s.run(recover(&mut group, 0, &mut bus, &s, Recovery::LINUX)),
        Err(Error::Device(Fault::Firmware(45)))
    );
    assert_eq!(group[0].state(), State::Failed);
    s.with_device(|d, _| d.inject(Injection::Sensors(5)));
    assert_eq!(
        s.run(recover(&mut group, 0, &mut bus, &s, Recovery::LINUX)),
        Err(Error::Device(Fault::Layout))
    );
    bus.vanish();
    assert_eq!(
        s.run(recover(&mut group, 0, &mut bus, &s, Recovery::LINUX)),
        Err(Error::Gone)
    );
}
#[test]
fn reset_must_restore_all_sensors() {
    let s = world();
    let mut group = [start(&s)];
    let mut reset = Reset {
        bus: scm_model::Model::default(),
        group: &[&s],
    };
    s.with_device(|d, _| d.inject(Injection::Stall(200)));
    assert!(matches!(
        s.run_within(
            ms(210),
            recover(&mut group, 0, &mut reset, &s, Recovery::LINUX)
        )
        .unwrap(),
        Err(Error::Timeout {
            waiting_for: Wait::Reinit,
            ..
        })
    ));
    assert_eq!(s.with_device(|d, _| d.resets), 100);
    assert_eq!(group[0].state(), State::Failed);
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut group = [Controller::new(ZeroMmio, ZeroMmio, CFG)];
    let mut bus = scm_model::Model::default();
    {
        let f = group[0].sample(&h, 0);
        hw::testing::assert_send(&f);
        println!("sample {}", size_of_val(&f));
    }
    {
        let f = recover(&mut group, 0, &mut bus, &h, Recovery::LINUX);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn signed_code(raw:u32){
   let v=decode(raw);
   prop_assert_eq!(encode(v),Ok(raw&0xfff));
 }
 #[test]
 fn replace_preserves_reserved(raw:u32,n in 0u8..16){
    let t=TRIPS.pack(raw).unwrap();
    prop_assert_eq!(t>>24,raw>>24);
    prop_assert_eq!(Trips::unpack(t,!pair(1<<n),n),TRIPS);
 }
}

#[test]
fn stale_after_reinit() {
    let s = world();
    let other = world();
    let mut group = [start(&s), start(&other)];
    group[1].set_trips(&other, 2, TRIPS).unwrap();
    other.with_device(|d, _| d.temperature(2, 85_000));
    let snapshot = group[1].irq_handle().unwrap().take_irq().unwrap();
    let mut reset = Reset {
        bus: scm_model::Model::default(),
        group: &[&s, &other],
    };
    s.run(recover(&mut group, 0, &mut reset, &s, Recovery::LINUX))
        .unwrap();
    assert_eq!(group[1].on_irq(snapshot), Err(Invalid::Stale.into()));
    assert_eq!(group[1].trips(2), Ok(TRIPS));
    other.with_device(|d, _| d.temperature(2, 85_000));
    assert_eq!(event(&mut group[1]).upper, 4);
}

#[test]
fn separate_pending_masks() {
    let s = world();
    let mut c = start(&s);
    c.set_trips(&s, 0, TRIPS).unwrap();
    c.set_trips(&s, 2, TRIPS).unwrap();
    let irq = c.irq_handle().unwrap();
    s.with_device(|d, _| d.temperature(0, 121_000));
    let first = irq.take_irq().unwrap();
    assert_eq!(first.events().upper, 1);
    assert_eq!(first.events().critical, 1);
    // A second IRQ is queued and a stale comparator is rearmed before
    // the first delivery reaches the worker.
    s.with_device(|d, _| {
        d.temperature(2, 84_000);
        d.temperature(2, 44_000);
    });
    let second = irq.take_irq().unwrap();
    assert_eq!(second.events().rearmed, 1 << 18);
    c.set_trips(&s, 15, TRIPS).unwrap();
    assert_eq!(c.arm_critical(0), Err(Invalid::Pending(0).into()));
    assert_eq!(c.set_trips(&s, 0, TRIPS), Err(Invalid::Pending(0).into()));
    assert_eq!(c.set_trips(&s, 2, TRIPS), Err(Invalid::Pending(2).into()));
    c.on_irq(second).unwrap();
    assert_eq!(c.trips(2), Ok(TRIPS));
    s.with_device(|d, _| {
        d.temperature(0, 121_000);
        d.temperature(2, 87_000);
    });
    let third = irq.take_irq().unwrap();
    assert_eq!((third.events().upper, third.events().critical), (4, 0));
    c.on_irq(first).unwrap();
    c.on_irq(third).unwrap();
    assert_eq!(c.trips(0).unwrap().high, None);
    assert_eq!(c.trips(2).unwrap().high, None);
    assert_eq!(c.trips(15), Ok(TRIPS));
    c.arm_critical(0).unwrap();
    assert_eq!(event(&mut c).critical, 1);
}
#[test]
fn stale_after_handoff() {
    let s = world();
    let mut c = start(&s);
    c.set_trips(&s, 2, TRIPS).unwrap();
    s.with_device(|d, _| d.temperature(2, 121_000));
    let delivery = c.irq_handle().unwrap().take_irq().unwrap();
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    c.set_trips(&s, 2, TRIPS).unwrap();
    assert_eq!(c.on_irq(delivery), Err(Invalid::Stale.into()));
    assert_eq!(c.trips(2), Ok(TRIPS));
}
#[test]
fn failed_write_restores_trip_pair() {
    let mask = TSENS_TM_UPPER_LOWER_INT_MASK;
    let threshold = TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(2, 4);
    for (reg, skip) in [(mask, 0), (mask, 1), (threshold, 0)] {
        let s = world();
        let mut c = start(&s);
        c.set_trips(&s, 2, TRIPS).unwrap();
        let replacement = Trips {
            low: None,
            high: Some(91_000),
        };
        let offset = reg.offset;
        s.with_device(|d, _| d.inject(Injection::Ignore { offset, skip }));
        assert_eq!(
            c.set_trips(&s, 2, replacement),
            Err(Fault::Readback(offset).into())
        );
        assert_eq!(c.trips(2), Ok(TRIPS));
        s.with_device(|d, _| {
            assert_eq!(d.reg(threshold), TRIPS.pack(0).unwrap());
            assert_eq!(d.reg(mask) & pair(4), 0);
            d.temperature(2, 88_000);
        });
        assert_eq!(event(&mut c).upper, 4);
        c.set_trips(&s, 2, replacement).unwrap();
        assert_eq!(c.trips(2), Ok(replacement));
    }
}
#[test]
fn failed_irq_mask_leaves_both_groups_pending() {
    use qcom_tsens::regs::TSENS_TM_CRITICAL_INT_MASK;
    let s = world();
    let mut c = start(&s);
    c.set_trips(&s, 0, TRIPS).unwrap();
    for reg in [TSENS_TM_UPPER_LOWER_INT_MASK, TSENS_TM_CRITICAL_INT_MASK] {
        let offset = reg.offset;
        s.with_device(|d, _| {
            d.temperature(0, 120_000);
            d.inject(Injection::Ignore { offset, skip: 0 });
        });
        assert_eq!(
            c.irq_handle().unwrap().take_irq(),
            Err(Fault::Readback(offset).into())
        );
        assert!(s.irq_asserted());
        let e = event(&mut c);
        assert_eq!((e.upper, e.critical), (1, 1));
        assert!(!s.irq_asserted());
        c.set_trips(&s, 0, TRIPS).unwrap();
        c.arm_critical(0).unwrap();
    }
}
#[test]
fn failed_rearm_and_stop_are_retryable() {
    use qcom_tsens::regs::TSENS_TM_CRITICAL_INT_MASK;
    let s = world();
    let mut c = start(&s);
    c.set_trips(&s, 2, TRIPS).unwrap();
    s.with_device(|d, _| {
        d.temperature(2, 121_000);
        d.temperature(2, 22_000);
    });
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    let offset = TSENS_TM_UPPER_LOWER_INT_MASK.offset;
    s.with_device(|d, _| d.inject(Injection::Ignore { offset, skip: 0 }));
    assert_eq!(c.on_irq(irq), Err(Fault::Readback(offset).into()));
    assert_eq!(c.trips(2).unwrap().high, None);
    c.set_trips(&s, 2, TRIPS).unwrap();
    let offset = TSENS_TM_CRITICAL_INT_MASK.offset;
    s.with_device(|d, _| d.inject(Injection::Ignore { offset, skip: 0 }));
    assert_eq!(c.arm_critical(2), Err(Fault::Readback(offset).into()));
    c.arm_critical(2).unwrap();
    let offset = TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(2, 4).offset;
    s.with_device(|d, _| d.inject(Injection::Ignore { offset, skip: 0 }));
    assert_eq!(c.stop(&s), Err(Fault::Readback(offset).into()));
    assert_eq!(c.state(), State::Failed);
    assert!(c.detected().is_some());
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn calibrated_input() {
    use thermal::Sensor as _;
    let s = world();
    let c = start(&s);
    assert!(matches!(
        c.thermometer(8),
        Err(Error::Invalid(Invalid::Sensor(8)))
    ));
    let mut t = c.thermometer(15).unwrap();
    s.with_device(|d, _| d.temperature(15, -13_000));
    assert_eq!(s.run(t.temperature(&mut (), &s)), Ok(-13_000));
    s.with_device(|d, _| d.readings(15, &[22, 33, 33]));
    assert_eq!(s.run(t.temperature(&mut (), &s)), Ok(3300));
    s.with_device(|d, _| d.readings(15, &[22, 33, 44]));
    assert_eq!(
        s.run(t.temperature(&mut (), &s)),
        Err(Fault::Unstable(15).into())
    );
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(t.temperature(&mut (), &s)), Err(Error::Gone));
}

#[test]
fn rearm_from_window() {
    let s = world();
    let mut c = start(&s);
    let edges = [
        thermal::Trip {
            temperature: 50_000,
            hysteresis: 2000,
        },
        thermal::Trip {
            temperature: 60_000,
            hysteresis: 1000,
        },
    ];
    for (value, low, high) in [
        (47_000, None, Some(50_000)),
        (50_000, Some(48_000), Some(60_000)),
        (60_000, Some(59_000), None),
    ] {
        let t = thermal::Window::around(value, &edges);
        c.set_trips(&s, 2, t.into()).unwrap();
        assert_eq!(c.trips(2), Ok(Trips { low, high }));
    }
    c.set_trips(&s, 2, thermal::Window::default().into())
        .unwrap();
    assert_eq!(c.trips(2), Ok(Trips::default()));
}
