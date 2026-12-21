//! Charge completion and software recharge at the PMIC interrupt boundary.
use core::{pin::pin, task::Poll};
use hw::exec::step;
use i2c_model::{PauseAfter, SimI2c};
use max77779::{
    Charger, Controller, Error, Fault, Gauge, Input, Invalid, Sense, Source, Timeouts,
    charger::{ChargeState, Phase},
    irq::{Causes, Pending},
    termination::{Changes, Completion},
};
use max77779_model::{ByteBank, Bytes, CHG, FG, LIMITS, ModelConfig, PMIC, intb};
use sim::{DMA_BASE, FlatRegs, Sim};

fn bank(b: &mut SimI2c) -> &mut Bytes {
    &mut b.bus.target_mut::<ByteBank>(CHG).unwrap().device
}
fn setup() -> (Sim<FlatRegs>, SimI2c, Charger, Completion) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(ModelConfig::default().bus());
    bank(&mut b).reg[0xbc] |= 0x10;
    let mut c = Charger::new(CHG);
    s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
    bank(&mut b).writes.clear();
    (s, b, c, Completion::linux(4000).unwrap())
}
fn causes(bits: Causes) -> Pending {
    Pending::decode(bits, Causes::INTERNAL, Causes::NONE, Causes::INTERNAL)
}

#[test]
fn full_requires_a_serviced_done_and_live_voltage() {
    let (s, mut b, c, mut done) = setup();
    let mut fg = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let uv = s.run(fg.sample(&mut b, &s)).unwrap().voltage;
    assert_eq!(uv, 4_000_000);
    let mut pmic = Controller::new(PMIC);
    s.run(pmic.start(&mut b, &s)).unwrap();
    bank(&mut b).finish_charge();
    assert!(intb(&mut b.bus));
    assert_eq!(s.run(pmic.pending(&mut b, &s)), Ok(Source::Charger.bit()));
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert_eq!(status.phase, Phase::Done);
    assert!(!done.full(status, Some(uv)));
    let flags = s
        .run(c.interrupts(&mut b, &s, Causes::NONE, Causes::INTERNAL))
        .unwrap();
    assert_eq!(flags.internal, Causes::DONE);
    assert!(done.on_irq(flags, Some(uv - 1)).charger);
    assert!(!done.latched());
    assert!(done.on_irq(flags, Some(uv)).charger);
    assert!(done.full(status, Some(uv - 200_000)));
    assert!(!done.full(status, Some(uv - 200_001)));
    assert!(!done.full(status, Some(uv)));
    assert!(done.on_irq(flags, Some(uv)).charger);
    assert!(!done.full(status, None));
    assert!(!done.latched());
}

#[test]
fn owned_edges_override_done_without_clearing_other_latches() {
    let (s, mut b, mut c, mut done) = setup();
    let mask = Causes::WCIN.with(Causes::DONE);
    s.run(c.mask(&mut b, &s, !mask.0)).unwrap();
    bank(&mut b).finish_charge();
    for input in [Input::Wired, Input::Wireless] {
        bank(&mut b).input(input, false);
    }
    let flags = s
        .run(c.interrupts(&mut b, &s, Causes::WCIN, Causes::INTERNAL))
        .unwrap();
    assert_eq!(flags.masked, Causes::CHGIN);
    assert_eq!(flags.nested, Causes::WCIN);
    let e = done.on_irq(flags, Some(4_100_000));
    assert_eq!(
        e,
        Changes {
            wired: false,
            wireless: false,
            charger: true,
            early_topoff: false
        }
    );
    assert!(done.latched());
    let flags = s
        .run(c.interrupts(&mut b, &s, Causes::NONE, Causes::INTERNAL))
        .unwrap();
    let e = done.on_irq(flags, Some(4_100_000));
    assert!(e.charger && e.wireless && !e.wired);
    assert!(!done.latched());
    s.run(c.ack(&mut b, &s, flags.internal.0)).unwrap();
    assert_eq!(s.run(c.pending(&mut b, &s)), Ok(Causes::CHGIN.0));
    let both = causes(Causes::CHGIN.with(Causes::DONE));
    assert!(done.on_irq(both, Some(4_100_000)).wired);
    assert!(!done.latched());
}

#[test]
fn missing_samples_and_unrelated_events() {
    assert!(matches!(
        Completion::new(200, 200),
        Err(Error::Invalid(Invalid::Limits))
    ));
    let mut disabled = Completion::linux(0).unwrap();
    assert!(
        disabled
            .on_irq(causes(Causes::DONE), Some(u32::MAX))
            .charger
    );
    assert!(!disabled.latched());
    let mut done = Completion::new(3900, 0).unwrap();
    let e = done.on_irq(causes(Causes::TOP_OFF), Some(3_899_999));
    assert!(e.early_topoff && !e.charger);
    assert!(done.on_irq(causes(Causes::BAT), None).charger);
    assert!(!done.on_irq(causes(Causes::INSEL), None).charger);
    assert!(done.on_irq(causes(Causes::DONE), None).charger);
    assert!(!done.latched());
}

#[test]
fn explicit_restart_preserves_mode_flags_and_keeps_the_irq() {
    let (s, mut b, mut c, mut done) = setup();
    assert_eq!(s.run(c.recharge(&mut b, &s, &mut done)), Ok(false));
    assert_eq!(bank(&mut b).writes, []);
    bank(&mut b).finish_charge();
    s.run(c.kick(&mut b, &s)).unwrap();
    assert_eq!(s.run(c.status(&mut b, &s)).unwrap().phase, Phase::Done);
    bank(&mut b).writes.clear();
    assert_eq!(s.run(c.recharge(&mut b, &s, &mut done)), Ok(true));
    assert_eq!(bank(&mut b).writes, [(0xbc, 0x10), (0xbc, 0x15)]);
    assert_eq!(c.state(), ChargeState::Charging);
    assert_eq!(s.run(c.status(&mut b, &s)).unwrap().phase, Phase::Current);
    assert_eq!(s.run(c.pending(&mut b, &s)), Ok(Causes::DONE.0));
    assert_eq!(s.run(c.recharge(&mut b, &s, &mut done)), Ok(false));
}

#[test]
fn recharge_never_enables_a_system_only_path() {
    let (s, mut b, mut c, mut done) = setup();
    s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
    assert!(done.on_irq(causes(Causes::DONE), Some(4_100_000)).charger);
    bank(&mut b).writes.clear();
    assert_eq!(s.run(c.recharge(&mut b, &s, &mut done)), Ok(true));
    assert_eq!(bank(&mut b).writes, [(0xbc, 0x10), (0xbc, 0x14)]);
    assert!(!done.latched());
    assert_eq!(c.state(), ChargeState::Ready);
}

#[test]
fn failed_source_and_masked_mode_writes_block_restart() {
    let (s, mut b, mut c, mut done) = setup();
    bank(&mut b).finish_charge();
    bank(&mut b).input(Input::Wired, false);
    assert_eq!(
        s.run(c.recharge(&mut b, &s, &mut done)),
        Err(Fault::Source.into())
    );
    assert_eq!(bank(&mut b).writes, []);
    bank(&mut b).input(Input::Wired, true);
    bank(&mut b).ignore_next(0xbc);
    assert_eq!(
        s.run(c.recharge(&mut b, &s, &mut done)),
        Err(Fault::Mismatch(0xbc).into())
    );
    assert_eq!(c.state(), ChargeState::Failed);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(bank(&mut b).reg[0xbc], 0x14);
}

#[test]
fn interruption_at_every_restart_transfer_requires_a_fresh_mode() {
    let (s, mut b, mut c, mut done) = setup();
    assert!(done.on_irq(causes(Causes::DONE), Some(4_100_000)).charger);
    let before = b.transfers;
    assert_eq!(s.run(c.recharge(&mut b, &s, &mut done)), Ok(true));
    let count = b.transfers - before;
    println!("recharge {count} transfers");
    for index in 1..=count {
        let (s, mut b, mut c, mut done) = setup();
        assert!(done.on_irq(causes(Causes::DONE), Some(4_100_000)).charger);
        let mut pause = PauseAfter::new(&mut b, index as usize);
        assert_eq!(
            step(pin!(c.recharge(&mut pause, &s, &mut done))),
            Poll::Pending
        );
        assert!(done.latched());
        if c.state() == ChargeState::Programming {
            let before = b.transfers;
            assert_eq!(
                s.run(c.recharge(&mut b, &s, &mut done)),
                Err(Invalid::State.into())
            );
            assert_eq!(b.transfers, before);
        } else {
            assert_eq!(bank(&mut b).writes, []);
        }
        s.run(c.stop(&mut b, &s)).unwrap();
        assert!(matches!(bank(&mut b).reg[0xbc] & 15, 0 | 4));
        done.reset();
        s.run(c.configure(&mut b, &s, LIMITS)).unwrap();
        assert_eq!(s.run(c.recharge(&mut b, &s, &mut done)), Ok(false));
    }
}

#[test]
fn send() {
    let mut c = Charger::new(CHG);
    let mut done = Completion::linux(4000).unwrap();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let f = c.recharge(&mut b, &hw::NopHal, &mut done);
    hw::testing::assert_send(&f);
    println!("recharge {}", size_of_val(&f));
}
