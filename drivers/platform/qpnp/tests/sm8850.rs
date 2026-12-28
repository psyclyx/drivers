//! Peripherals of the SM8850 phone PMICs: independent temperature stages,
//! the newer GPIO subtypes and the die identity.
use core::{pin::pin, task::Poll};
use gpio::Bias;
use hw::{Kind as Bus, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, bus_windows, map_v8};
use qpnp::{
    Error, Fault, Invalid, Pin, StageAlarm, TempAlarm, Unsupported,
    alarm::{self, Sample, State},
    ident::Ecid,
    monitor::Thermal,
    pins::{Buffer, Function, Mode, Pad, Pmic, Settings},
    stages::{Kind, estimate},
};
use qpnp_model::{Fault as Inject, ModelConfig, Page, THERMAL};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::{Injection, PauseAfter, Ram, TargetBus};
use thermal::Zones;

/// pmh0101_tz and pmih010x_lite_tz in the OnePlus 15 device tree.
const PHONE: [i32; 3] = [95_000, 115_000, 145_000];
const PHONE_LITE: [i32; 3] = [125_000, 135_000, 145_000];

fn world(subtype: u8, digital: u16) -> (Sim<FlatRegs>, TargetBus) {
    let page = Page::with_config(ModelConfig {
        addr: THERMAL,
        thermal_type: subtype,
        thermal_rev: digital,
    });
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        TargetBus::default().with(THERMAL, page),
    )
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(500), f).expect("hung")
}
fn page(b: &mut TargetBus) -> &mut Page {
    b.target(THERMAL).unwrap()
}

#[test]
fn dac_stages() {
    let (h, mut b) = world(9, 0x200);
    let mut c = StageAlarm::new(THERMAL, PHONE);
    run(&h, c.start(&mut b, &h)).unwrap();
    assert_eq!((c.kind(), c.trips()), (Some(Kind::Dac), PHONE));
    let regs = [0x47, 0x48, 0x49, 0x46].map(|r| page(&mut b).reg(r));
    assert_eq!(regs, [24, 56, 104, 0x80]);
    assert_eq!(c.cached_temperature(()), Some(37_000));
    for (code, stage, t) in [
        (1, 1, 97_000),
        (2, 1, 97_000),
        (3, 2, 117_000),
        (7, 3, 147_000),
        (4, 2, 143_000),
        (0, 0, 93_000),
    ] {
        assert!(page(&mut b).thermal_state(code));
        let want = Sample {
            stage,
            temperature: t,
        };
        assert_eq!(run(&h, c.sample(&mut b, &h)), Ok(want));
        assert_eq!(c.cached_temperature(()), Some(t));
    }
    let now = run(&h, Thermal::read(&mut b, &h, THERMAL)).unwrap();
    assert_eq!((now.stage, now.trips), (0, [95_000, 115_000, 145_000]));
    // The block for older revisions would program the wrong registers.
    let mut old = TempAlarm::new(alarm::Config {
        page: THERMAL,
        source: alarm::Source::Stages,
        control: alarm::Control::Hardware,
        critical: None,
    });
    assert_eq!(
        run(&h, old.start(&mut b, &h)),
        Err(Unsupported::Page(9).into())
    );
    c.stop(&h);
    assert_eq!(c.cached_temperature(()), None);
    assert_eq!(run(&h, c.sample(&mut b, &h)), Err(Invalid::State.into()));
}

#[test]
fn lite_stages() {
    let (h, mut b) = world(0xc0, 0);
    // Bits around the threshold field belong to firmware.
    page(&mut b).set(0x50, 0xf3);
    page(&mut b).set(0x51, 0xff);
    assert!(page(&mut b).thermal_state(1));
    let mut c = StageAlarm::new(THERMAL, PHONE_LITE);
    run(&h, c.start(&mut b, &h)).unwrap();
    assert_eq!(c.kind(), Some(Kind::Lite));
    assert_eq!(
        [page(&mut b).reg(0x50), page(&mut b).reg(0x51)],
        [0xf7, 0xf7]
    );
    // Started hot, then cooled below the warning.
    assert_eq!(c.cached_temperature(()), Some(125_000));
    assert!(page(&mut b).thermal_state(0));
    assert_eq!(run(&h, c.sample(&mut b, &h)).unwrap().temperature, 123_000);
    let now = run(&h, Thermal::read(&mut b, &h, THERMAL)).unwrap();
    assert_eq!(now.trips, [125_000, 145_000, 145_000]);
}

#[test]
fn rejected_before_writing() {
    for (subtype, digital, trips, error) in [
        (9, 0x200, [79_999, 115_000, 145_000], Invalid::Trip.into()),
        (9, 0x200, [95_000, 95_100, 145_000], Invalid::Trip.into()),
        (9, 0x200, [95_000, 160_000, 161_000], Invalid::Trip.into()),
        (0xc0, 0, [95_000, 115_000, 145_000], Invalid::Trip.into()),
        (0xc0, 0, [145_000, 146_000, 147_000], Invalid::Trip.into()),
        (9, 0x100, PHONE, Unsupported::Page(9).into()),
        (8, 0, PHONE, Unsupported::Page(8).into()),
    ] {
        let (h, mut b) = world(subtype, digital);
        let mut c = StageAlarm::new(THERMAL, trips);
        assert_eq!(run(&h, c.start(&mut b, &h)), Err(error));
        assert_eq!(c.state(), State::Failed);
        assert!(b.log.iter().all(|v| !v.2));
    }
}

#[test]
fn threshold_faults_and_cancellation() {
    for reg in [0x47, 0x48, 0x49, 0x46] {
        let (h, mut b) = world(9, 0x201);
        page(&mut b).inject(Inject::Register(Injection::Ignore(reg)));
        let mut c = StageAlarm::new(THERMAL, PHONE);
        assert_eq!(
            run(&h, c.start(&mut b, &h)),
            Err(Error::Device(Fault::Control(reg)))
        );
        run(&h, c.start(&mut b, &h)).unwrap();
    }
    let mut boundaries = 0;
    loop {
        let (h, b) = world(9, 0x200);
        let mut b = PauseAfter::new(b, boundaries + 1);
        let mut c = StageAlarm::new(THERMAL, PHONE);
        let done = {
            let mut f = pin!(async {
                c.start(&mut b, &h).await?;
                c.sample(&mut b, &h).await
            });
            step(f.as_mut())
        };
        if let Poll::Ready(r) = done {
            r.unwrap();
            break;
        }
        boundaries += 1;
        assert_eq!(c.cached_temperature(()), None);
        let mut b = b.into_inner();
        run(&h, c.start(&mut b, &h)).unwrap();
        assert_eq!(page(&mut b).reg(0x49), 104);
    }
    // Identity, three registers per threshold and enable, two stages.
    assert_eq!(boundaries, 1 + 4 * 3 + 2);
}

#[test]
fn gpio_banks_and_subtypes() {
    let bank = Pmic::Pmk8850.gpios(0).unwrap();
    assert_eq!(bank.page(8), Peripheral::new(0, 0xbf));
    assert_eq!(bank.page(9), None);
    let bank = Pmic::Pmih010x.gpios(7).unwrap();
    assert_eq!(bank.page(18), Peripheral::new(7, 0x99));
    assert_eq!(Pmic::Pmr735d.gpios(16), None);
    let h = NopHal::new();
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for (subtype, sources) in [
        (0x10, 1),
        (0x11, 2),
        (0x12, 2),
        (0x13, 3),
        (0x14, 2),
        (0x15, 3),
    ] {
        let at = bank.page(5).unwrap();
        let mut b = TargetBus::default().with(at, Page::gpio(at, subtype));
        let mut pin = run(&sim, Pin::probe(&mut b, &h, bank, 5)).unwrap();
        let pad = |source| Pad {
            source,
            bias: Bias::None,
            buffer: Buffer::PushPull,
            strength: 1,
        };
        run(
            &sim,
            pin.configure(&mut b, &h, Mode::Output(true), pad(sources - 1)),
        )
        .unwrap();
        assert_eq!(run(&sim, pin.get(&mut b, &h)), Ok(true));
        assert_eq!(
            run(
                &sim,
                pin.configure(&mut b, &h, Mode::Output(true), pad(sources))
            ),
            Err(Invalid::Pad.into())
        );
        // FUNC4 exists on all LV and MV pads.
        let mux = Settings {
            function: Some(Function::Alternate(4)),
            ..Settings::default()
        };
        run(&sim, pin.apply(&mut b, &h, mux)).unwrap();
        assert_eq!(b.target::<Page>(at).unwrap().reg(0x44) & 15, 5);
    }
}

#[test]
fn die_identity() {
    let revid = Peripheral::new(5, 1).unwrap();
    let mut ram = Ram::default();
    for (i, v) in ram.0[0xf3..0xff].iter_mut().enumerate() {
        *v = 0xa0 + i as u8;
    }
    let mut b = TargetBus::default().with(revid, ram);
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let id = run(&sim, Ecid::read(&mut b, &sim, revid)).unwrap();
    assert_eq!(id.to_string(), "0xa0a1a2a3a4a5a6a7a8a9aaab");
    b.inject(Bus::Device);
    assert_eq!(
        run(&sim, Ecid::read(&mut b, &sim, revid)),
        Err(Error::Device(Fault::Bus(Bus::Device)))
    );
}

fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let gpio = Pmic::Pmih010x.gpios(7).unwrap().page(4).unwrap();
    let mut dev = ArbModel::new(qcom_spmi_model::ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    dev.assign(9, THERMAL, 0, true);
    dev.assign(10, gpio, 0, true);
    dev.secondary.attach(
        THERMAL,
        Page::with_config(ModelConfig {
            addr: THERMAL,
            thermal_type: 9,
            thermal_rev: 0x200,
        }),
    );
    dev.secondary.attach(gpio, Page::gpio(gpio, 0x13));
    let s = Sim::new(dev, DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&m, 1), ArbConfig::canoe(1));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut alarm = StageAlarm::new(THERMAL, PHONE);
            alarm.start(&mut arb, &s).await?;
            alarm.sample(&mut arb, &s).await?;
            alarm.stop(&s);
            let bank = Pmic::Pmih010x.gpios(7).unwrap();
            let mut pin = Pin::probe(&mut arb, &s, bank, 4).await?;
            let pad = Pad {
                source: 2,
                bias: Bias::Up,
                buffer: Buffer::OpenDrain,
                strength: 1,
            };
            pin.configure(&mut arb, &s, Mode::Input, pad).await?;
            pin.get(&mut arb, &s).await?;
            Ok(())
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
    let mut b = Arb::new(qcom_spmi_model::windows(&ZeroMmio), ArbConfig::HOLI);
    let mut c = StageAlarm::new(THERMAL, PHONE);
    let f = c.start(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("stage alarm start {}", size_of_val(&f));
    drop(f);
    let f = c.sample(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("stage alarm sample {}", size_of_val(&f));
}

proptest! {
    /// TEMP_DAC_TEMP_TO_REG and the search of temp_map_lite_*.
    #[test]
    fn thresholds(t in 70_000..180_000i32, stage in 0..3usize) {
        let max = [119_375, 159_375, 159_375][stage];
        let dac = (80_000..=max).contains(&t).then(|| {
            let reg = i64::from(t - 80_000) * 8 / 5000;
            (reg.cast_unsigned() as u8, (80_000 + reg * 5000 / 8) as i32)
        });
        prop_assert_eq!(Kind::Dac.code(stage, t), dac);
        let map = [[115, 125, 135, 145], [135, 145, 160, 175]][stage / 2].map(|v| v * 1000);
        let lite = (stage != 1 && (map[0]..=map[3]).contains(&t)).then(|| {
            let i = map.iter().rposition(|&v| t >= v).unwrap();
            ((i as u8) << 2, map[i])
        });
        prop_assert_eq!(Kind::Lite.code(stage, t), lite);
    }
    #[test]
    fn estimates_stay_near_the_crossed_trip(walk in prop::collection::vec(0..4u8, 1..20)) {
        let mut last = Sample { stage: 0, temperature: 37_000 };
        for stage in walk {
            let next = estimate(&PHONE, last, stage);
            prop_assert_eq!(next.stage, stage);
            if stage == last.stage {
                prop_assert_eq!(next, last);
            } else {
                let i = usize::from(stage.max(last.stage)) - 1;
                let i = if stage > last.stage { i } else { usize::from(stage) };
                prop_assert_eq!((next.temperature - PHONE[i]).abs(), 2_000);
            }
            last = next;
        }
    }
}
