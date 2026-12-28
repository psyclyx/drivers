//! PMK8850 high-resolution PWM and PMH0101 patterns in SDAM.
use core::{pin::pin, task::Poll};
use hw::{exec::step, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use pwm::{Pattern, Pulse, Signal};
use qcom_lpg::{
    Clock, Config, Controller, Error, Fault, Invalid, Memory, Unsupported,
    regs::{REG_PWM_SIZE_CLK, SDAM_SEQ_EN, SUBTYPE_HI_RES},
};
use qcom_lpg_model::{Model, ModelConfig, PMH0101, pmh0101, sample};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig as ArbSetup, bus_windows, map_v8};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::{Injection, PauseAfter, TargetBus};

const SDAM: Peripheral = Peripheral::new(0, 0x84).unwrap();
/// PMK8850 has two channels and no pattern memory.
const PMK8850: Config<2> = Config {
    pages: [
        Peripheral::new(0, 0xe8).unwrap(),
        Peripheral::new(0, 0xe9).unwrap(),
    ],
    lut: None,
    origin: [0; 2],
    synchronized: 0,
};
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
const fn wave(percent: &[u8], step_ms: u16) -> Signal<'_> {
    Signal::Modulated {
        period_ns: 1_000_000,
        pattern: Pattern {
            percent,
            step_ms,
            pause_low: 1,
            pause_high: 0,
            descending: false,
            repeat: true,
            alternate: false,
        },
    }
}
const WAVE: Signal<'static> = wave(&[0, 50, 100], 100);

#[test]
fn high_resolution() {
    let s = sim();
    let mut b = TargetBus::default();
    for page in PMK8850.pages {
        b.attach(
            page,
            Model::new(ModelConfig::Channel {
                subtype: SUBTYPE_HI_RES,
                enable: 0,
            }),
        );
    }
    let mut c = Controller::new(PMK8850).unwrap();
    s.run_within(ms(100), c.start(&mut b, &s)).unwrap().unwrap();
    // 38.4 kHz has 2000 cycles of 76.8 MHz.
    let half = Signal::Fixed(Pulse {
        period_ns: 26_042,
        duty_ns: 13_021,
    });
    s.run_within(ms(100), c.apply(&mut b, &s, 1, half))
        .unwrap()
        .unwrap();
    let (clock, duty) = sample(&mut b, PMK8850, 1, 0).unwrap();
    assert!(clock.bits() >= 8 && clock.period_ns().abs_diff(26_042) < 600);
    assert_eq!(duty, clock.ticks() / 2);
    let size = b.target::<Model>(PMK8850.pages[1]).unwrap();
    assert_eq!(size.reg(REG_PWM_SIZE_CLK) & 0x70, (clock.bits() - 8) << 4);
    let full = Signal::Fixed(Pulse {
        period_ns: 26_042,
        duty_ns: 26_042,
    });
    s.run_within(ms(100), c.apply(&mut b, &s, 1, full))
        .unwrap()
        .unwrap();
    assert_eq!(sample(&mut b, PMK8850, 1, 0).unwrap().1, clock.ticks());
    assert_eq!(c.check(1, WAVE), Err(Unsupported::Pattern.into()));
}
#[test]
fn firmware_pattern() {
    let s = sim();
    let mut b = pmh0101();
    let mut c = Controller::new(PMH0101).unwrap();
    s.run_within(ms(100), c.start(&mut b, &s)).unwrap().unwrap();
    let sdam = b.target::<Model>(SDAM).unwrap();
    assert_eq!((sdam.reg(SDAM_SEQ_EN), sdam.fired), (0, false));
    let mut set =
        |b: &mut TargetBus, i, signal| s.run_within(ms(100), c.apply(b, &s, i, signal)).unwrap();
    set(&mut b, 0, WAVE).unwrap();
    set(&mut b, 1, WAVE).unwrap();
    // 100 ms are 12 steps of 7.8 ms. The first entry lasts two of them.
    for (at, code) in [(0, 0), (93, 0), (180, 0), (190, 127), (290, 255), (380, 0)] {
        for i in 0..2 {
            assert_eq!(sample(&mut b, PMH0101, i, at).unwrap().1, code, "{at}");
        }
    }
    // The third channel has its own entries but the same pace.
    let other = wave(&[100, 0], 200);
    assert_eq!(set(&mut b, 2, other), Err(Invalid::Pace.into()));
    set(&mut b, 2, wave(&[100, 0], 100)).unwrap();
    assert_eq!(sample(&mut b, PMH0101, 2, 0).unwrap().1, 255);
    let clash = wave(&[0, 60], 100);
    assert_eq!(set(&mut b, 1, clash), Err(Invalid::Conflict(1).into()));
    assert_eq!(set(&mut b, 3, WAVE), Err(Unsupported::Pattern.into()));
    // The firmware runs until the last pattern ends.
    for (i, on) in [(0, true), (2, true), (1, false)] {
        set(&mut b, i, Signal::Off).unwrap();
        let sdam = b.target::<Model>(SDAM).unwrap();
        assert_eq!((sdam.reg(SDAM_SEQ_EN) == 1, sdam.fired), (on, on));
    }
}
#[test]
fn refused_patterns() {
    let s = sim();
    let mut b = pmh0101();
    let mut c = Controller::new(PMH0101).unwrap();
    s.run_within(ms(100), c.start(&mut b, &s)).unwrap().unwrap();
    for (signal, want) in [
        (wave(&[0, 1], 7), Error::from(Invalid::Signal)),
        (wave(&[0, 1], 512), Invalid::Signal.into()),
        (wave(&[1], 100), Invalid::Signal.into()),
        (wave(&[1; 123], 100), Invalid::Space.into()),
    ] {
        assert_eq!(c.check(0, signal), Err(want));
    }
    let Signal::Modulated { mut pattern, .. } = WAVE else {
        unreachable!()
    };
    let other = Signal::Modulated {
        period_ns: 500_000,
        pattern,
    };
    assert_eq!(c.check(0, other), Err(Unsupported::Firmware.into()));
    pattern.alternate = true;
    let other = Signal::Modulated {
        period_ns: 1_000_000,
        pattern,
    };
    assert_eq!(c.check(0, other), Err(Unsupported::Firmware.into()));
    let mut cfg = PMH0101;
    cfg.synchronized = 1;
    assert!(Controller::new(cfg).is_err());
    cfg.synchronized = 0;
    cfg.lut = Some(Memory::Sdam {
        channels: SDAM,
        table: SDAM,
    });
    assert!(Controller::new(cfg).is_err());
}
/// Drop a pattern start after each transfer, and lose one write. `stop`
/// ends the firmware and all outputs.
#[test]
fn cancellation() {
    let s = sim();
    let mut done = 0;
    for nth in 1..256 {
        let mut b = pmh0101();
        let mut c = Controller::new(PMH0101).unwrap();
        s.run_within(ms(100), c.start(&mut b, &s)).unwrap().unwrap();
        let mut paused = PauseAfter::new(b, nth);
        let finished = {
            let mut f = pin!(c.apply(&mut paused, &s, 0, WAVE));
            step(f.as_mut()) != Poll::Pending
        };
        let mut b = paused.into_inner();
        if finished {
            done = nth - 1;
            break;
        }
        s.run_within(ms(100), c.stop(&mut b, &s)).unwrap().unwrap();
        assert!(sample(&mut b, PMH0101, 0, 0).is_none());
        let sdam = b.target::<Model>(SDAM).unwrap();
        assert_eq!((sdam.reg(SDAM_SEQ_EN), sdam.fired), (0, false));
    }
    println!("pattern start takes {done} transfers");
    assert!(done > 20);
    let mut b = pmh0101();
    let mut c = Controller::new(PMH0101).unwrap();
    s.run_within(ms(100), c.start(&mut b, &s)).unwrap().unwrap();
    let sdam = b.target::<Model>(SDAM).unwrap();
    sdam.inject(Injection::Ignore(0x4b));
    let r = s.run_within(ms(100), c.apply(&mut b, &s, 0, WAVE)).unwrap();
    assert_eq!(r, Err(Fault::Readback(0x4b).into()));
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ArbSetup {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    let table = Peripheral::new(0, 0x85).unwrap();
    for (i, page) in PMH0101.pages.into_iter().chain([SDAM, table]).enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    dev.bus = pmh0101();
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 0), ArbConfig::canoe(0));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut c = Controller::new(PMH0101)?;
            c.start(&mut arb, &s).await?;
            c.apply(&mut arb, &s, 0, WAVE).await?;
            c.stop(&mut arb, &s).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = walk(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map_v8()).count(), 0);
    assert_eq!(audit::sync(&trace, map_v8()).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match walk(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
proptest! {
    /// The high-resolution search finds the closest of all clocks and
    /// round-trips through the registers.
    #[test]
    fn closest_clock(ns in 1..=30_000_000_000_000u64) {
        let clock = Clock::nearest_for(SUBTYPE_HI_RES, ns).unwrap();
        let mut best = u64::MAX;
        for bits in 8..16 {
            for hz in [1024u64, 32_768, 19_200_000, 76_800_000] {
                for div in [1u64, 3, 5, 6] {
                    for power in 0..8 {
                        let cycles = (div << power) * ((1 << bits) - 1);
                        let period = (cycles * 1_000_000_000 + hz / 2) / hz;
                        best = best.min(period.abs_diff(ns));
                    }
                }
            }
        }
        prop_assert_eq!(best, clock.period_ns().abs_diff(ns));
        let [size, div] = clock.encode(SUBTYPE_HI_RES);
        prop_assert_eq!(Clock::decode(SUBTYPE_HI_RES, size, div), Some(clock));
    }
}
