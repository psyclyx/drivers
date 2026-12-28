//! The three records against their firmware, with faults, drops and removal.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_pmic_telemetry::{
    Error, Fault, Invalid, State, Unsupported,
    battery::{Battery, PullUp},
    panel::{Batch, Mode, Panel},
    power::{CONFIG_LEN, Channel, Config, Power},
};
use qcom_pmic_telemetry_model::{
    BATTERY, PANEL, POWER, SUPPLY, bus, log, measure, sample, sdam, supply,
};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, Page, PauseAfter};

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(200), f).expect("hung")
}
const LIMITS: [u16; 7] = [700, 600, 500, 400, 300, 200, 100];

#[test]
fn rail_power() {
    let s = sim();
    let mut b = bus();
    let mut c = Power::new(POWER);
    let config = run(&s, c.start(&mut b, &s)).unwrap();
    assert_eq!((config.period_ns, config.scale_uw), (1_000_000, 400));
    let rails: Vec<_> = config.channels.iter().flatten().collect();
    // The second rail lacks one of its two enables.
    let want = [
        Channel { sid: 1, page: 0x9b },
        Channel { sid: 3, page: 0xa4 },
    ];
    assert_eq!(rails, want.iter().collect::<Vec<_>>());
    assert_eq!(sdam(&mut b, POWER.data).triggers, 1);
    measure(&mut b, 200, &[1000, 9, 0]);
    run(&s, c.update(&mut b, &s)).unwrap();
    assert_eq!((c.average_uw(0), c.energy_uj(0)), (None, Some(400)));
    // 500 000 codes of 400 uW in 200 periods are 1 W.
    measure(&mut b, 200, &[500_000, 9, 50]);
    run(&s, c.update(&mut b, &s)).unwrap();
    assert_eq!(
        (c.average_uw(0), c.average_uw(2)),
        (Some(1_000_000), Some(100))
    );
    assert_eq!((c.average_uw(1), c.energy_uj(1)), (None, None));
    assert_eq!(c.energy_uj(0), Some(200_400));
    // The energy survives an overflow and so does the next average.
    run(&s, c.overflow(&mut b, &s)).unwrap();
    assert_eq!(c.energy_uj(0), Some(200_400));
    measure(&mut b, 100, &[250_000]);
    run(&s, c.update(&mut b, &s)).unwrap();
    assert_eq!(
        (c.average_uw(0), c.energy_uj(0)),
        (Some(1_000_000), Some(300_400))
    );
    // No time passed.
    run(&s, c.update(&mut b, &s)).unwrap();
    assert_eq!(c.average_uw(0), None);
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert_eq!(sdam(&mut b, POWER.data).page[0x45], 0);
    assert_eq!(run(&s, c.update(&mut b, &s)), Err(Invalid::State.into()));
}
#[test]
fn restarted_record() {
    let s = sim();
    let mut b = bus();
    let mut c = Power::new(POWER);
    run(&s, c.start(&mut b, &s)).unwrap();
    let data = sdam(&mut b, POWER.data);
    data.page[0x47] = 200;
    data.restarts = 3;
    run(&s, c.update(&mut b, &s)).unwrap();
    // Linux would read forever.
    sdam(&mut b, POWER.data).restarts = 100;
    assert_eq!(run(&s, c.update(&mut b, &s)), Err(Fault::Torn.into()));
    // A reading changes nothing, so the record goes on.
    assert_eq!(c.state(), State::Running);
    sdam(&mut b, POWER.config).page[0x49] = 0;
    let r = run(&s, Power::new(POWER).start(&mut b, &s));
    assert_eq!(r, Err(Fault::Timer.into()));
}
#[test]
fn panel_current() {
    let s = sim();
    let mut b = bus();
    let mut c = Panel::new(SUPPLY, PANEL);
    let mut other = supply();
    run(&s, c.identify(&mut other, &s)).unwrap();
    other.target::<Page>(SUPPLY).unwrap()[5] = 6;
    let r = run(&s, c.identify(&mut other, &s));
    assert_eq!(r, Err(Unsupported::Subtype(6).into()));
    assert!(!sample(&mut b, 0, &[1]));
    let r = run(&s, c.start(&mut b, &s, Mode::Frames(0)));
    assert_eq!(r, Err(Invalid::Frames.into()));
    run(&s, c.start(&mut b, &s, Mode::Continuous)).unwrap();
    let mut all = Batch::default();
    // Full first and second page, then a part of the third.
    let full = [2; 122];
    for (index, codes) in [(0, &full[..84]), (1, &full[..]), (2, &[8, 1][..])] {
        assert!(sample(&mut b, index, codes));
        let got = run(&s, c.collect(&mut b, &s, index)).unwrap();
        let sum = codes.iter().map(|&code| u32::from(code)).sum();
        let count = codes.len() as u16;
        assert_eq!(got.batch, Batch { sum, count });
        assert!(!got.aborted);
        all = all.join(got.batch);
        let control = &sdam(&mut b, PANEL[0]).page;
        assert_eq!(
            (control[0x50], control[0x60]),
            (0, 7 | (0x70 >> (2 - index)) & 0x70)
        );
    }
    assert_eq!(all.mean(), Some((206 * 2 + 9) * 50 / 208));
    assert_eq!(Batch::default().mean(), None);
    // The firmware aborts, and a wild position is refused.
    sample(&mut b, 0, &[3]);
    sdam(&mut b, PANEL[0]).page[0x50] |= 4;
    assert!(run(&s, c.collect(&mut b, &s, 0)).unwrap().aborted);
    sdam(&mut b, PANEL[0]).page[0x52] = 0xc0;
    let r = run(&s, c.collect(&mut b, &s, 0));
    assert_eq!(r, Err(Fault::Position(0xc0).into()));
    let r = run(&s, c.collect(&mut b, &s, 3));
    assert_eq!(r, Err(Invalid::Page(3).into()));
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert!(!sample(&mut b, 0, &[1]));
    run(&s, c.start(&mut b, &s, Mode::Frames(300))).unwrap();
    let control = &sdam(&mut b, PANEL[0]).page;
    assert_eq!((control[0x54], control[0x55], control[0x56]), (1, 44, 1));
}
#[test]
fn battery_histogram() {
    let s = sim();
    let mut b = bus();
    let mut c = Battery::new(BATTERY);
    let first = run(&s, c.start(&mut b, &s)).unwrap();
    assert!(first.allowed && first.pull_up == PullUp::Ohm10k);
    assert_eq!(first.interval_ms, 1000);
    run(&s, c.configure(&mut b, &s, LIMITS, 25_500)).unwrap();
    for code in [650, 650, 50, 900] {
        log(&mut b, code);
    }
    let got = run(&s, c.read(&mut b, &s)).unwrap();
    assert_eq!((got.thresholds, got.interval_ms), (LIMITS, 25_500));
    assert_eq!(got.counts, [1, 2, 0, 0, 0, 0, 0, 1]);
    assert_eq!((got.coldest, got.hottest), (900, 50));
    let mut bad = LIMITS;
    bad[3] = 500;
    let r = run(&s, c.configure(&mut b, &s, bad, 100));
    assert_eq!(r, Err(Invalid::Thresholds.into()));
    let r = run(&s, c.configure(&mut b, &s, LIMITS, 99));
    assert_eq!(r, Err(Invalid::Interval(99).into()));
    // The boot firmware forbids logging: settings change, logging does not.
    sdam(&mut b, BATTERY).page[0x49] = 0;
    run(&s, c.configure(&mut b, &s, LIMITS, 100)).unwrap();
    assert_eq!(sdam(&mut b, BATTERY).page[0x4a], 0);
}
#[test]
fn faults() {
    let s = sim();
    let mut b = bus();
    let mut c = Battery::new(BATTERY);
    run(&s, c.start(&mut b, &s)).unwrap();
    for (fault, want) in [
        (Injection::Ignore(0x4c), Error::from(Fault::Latch(0x4c))),
        (
            Injection::Write(0xe5, Kind::Device),
            Fault::Bus(Kind::Device).into(),
        ),
    ] {
        sdam(&mut b, BATTERY).page.inject(fault);
        let r = run(&s, c.configure(&mut b, &s, LIMITS, 100));
        assert_eq!(r, Err(want));
        let r = run(&s, c.configure(&mut b, &s, LIMITS, 100));
        assert_eq!(r, Err(Invalid::State.into()));
        run(&s, c.stop(&mut b, &s)).unwrap();
        assert_eq!(sdam(&mut b, BATTERY).page[0x4a], 0);
        run(&s, c.start(&mut b, &s)).unwrap();
    }
}
/// Drop each changing call after each transfer. `stop` always ends the
/// record.
#[test]
fn cancellation() {
    let s = sim();
    let mut calls = [0; 3];
    for (kind, calls) in calls.iter_mut().enumerate() {
        for nth in 1..256 {
            let mut b = bus();
            let mut power = Power::new(POWER);
            let mut panel = Panel::new(SUPPLY, PANEL);
            let mut battery = Battery::new(BATTERY);
            run(&s, power.start(&mut b, &s)).unwrap();
            run(&s, panel.start(&mut b, &s, Mode::Continuous)).unwrap();
            run(&s, battery.start(&mut b, &s)).unwrap();
            sample(&mut b, 1, &[1, 2, 3]);
            let mut paused = PauseAfter::new(b, nth);
            let finished = match kind {
                0 => step(pin!(power.overflow(&mut paused, &s))) != Poll::Pending,
                1 => step(pin!(panel.collect(&mut paused, &s, 1))) != Poll::Pending,
                _ => {
                    let f = battery.configure(&mut paused, &s, LIMITS, 100);
                    step(pin!(f)) != Poll::Pending
                }
            };
            let mut b = paused.into_inner();
            if finished {
                *calls = nth - 1;
                break;
            }
            run(&s, power.stop(&mut b, &s)).unwrap();
            run(&s, panel.stop(&mut b, &s)).unwrap();
            run(&s, battery.stop(&mut b, &s)).unwrap();
            assert_eq!(sdam(&mut b, POWER.data).page[0x45], 0);
            assert_eq!(sdam(&mut b, PANEL[0]).page[0x60], 0);
            assert_eq!(sdam(&mut b, BATTERY).page[0x4a], 0);
        }
    }
    println!("transfers {calls:?}");
    assert!(calls.iter().all(|&n| n > 5));
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    let pages = [POWER.config, POWER.fraction, POWER.data, BATTERY];
    for (i, page) in (0..).zip(pages.into_iter().chain(PANEL)) {
        dev.assign(i, page, 0, true);
    }
    dev.assign(8, SUPPLY, 0, true);
    dev.bus = bus();
    dev.secondary = supply();
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(5000), async {
            let mut arbs = [0, 1]
                .map(|i| Arb::<_, 16>::with_capacity(bus_windows(&regs, i), ArbConfig::canoe(i)));
            for arb in &mut arbs {
                arb.start(&s).map_err(|e| {
                    assert_eq!(e, qcom_spmi::Error::Gone);
                    Error::Gone
                })?;
            }
            let [b, other] = &mut arbs;
            let mut power = Power::new(POWER);
            power.start(b, &s).await?;
            power.overflow(b, &s).await?;
            power.stop(b, &s).await?;
            let mut panel = Panel::new(SUPPLY, PANEL);
            panel.identify(other, &s).await?;
            panel.start(b, &s, Mode::Continuous).await?;
            panel.collect(b, &s, 2).await?;
            panel.stop(b, &s).await?;
            let mut battery = Battery::new(BATTERY);
            battery.start(b, &s).await?;
            battery.stop(b, &s).await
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
#[test]
fn send() {
    let mut b = Arb::new(windows(&ZeroMmio), ArbConfig::HOLI);
    let h = NopHal;
    let mut power = Power::new(POWER);
    let mut panel = Panel::new(SUPPLY, PANEL);
    let mut battery = Battery::new(BATTERY);
    let f = power.overflow(&mut b, &h);
    hw::testing::assert_send(&f);
    println!("power {}", size_of_val(&f));
    drop(f);
    let f = panel.collect(&mut b, &h, 0);
    hw::testing::assert_send(&f);
    println!("panel {}", size_of_val(&f));
    drop(f);
    let f = battery.configure(&mut b, &h, LIMITS, 100);
    hw::testing::assert_send(&f);
    println!("battery {}", size_of_val(&f));
}
proptest! {
    /// Any settings page decodes or is refused, and a constant load has the
    /// same mean at any distance between readings.
    #[test]
    fn decode(raw in proptest::array::uniform32(any::<u8>()), periods in 1..=1000u32) {
        let mut page = [0; CONFIG_LEN];
        page[..32].copy_from_slice(&raw);
        if let Ok(config) = Config::decode(&page) {
            prop_assert!(config.channels.iter().flatten().all(|c| c.sid < 32));
        }
        page[..8].copy_from_slice(&[1, 1, 0, 0, 32, 0, raw[0] & 7, 0]);
        let config = Config::decode(&page).unwrap();
        let got = config.average_uw(u64::from(periods) * 77, periods);
        prop_assert_eq!(got, Some(77 * u128::from(config.scale_uw)));
    }
}
