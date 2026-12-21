//! Nested INTB ownership and interrupted mask writes.
use core::{pin::pin, task::Poll};
use hw::{exec::step, testing::assert_send};
use i2c_model::{PauseAfter, SimI2c};
use max77779::{
    Charger, Controller, Error, Fault, Gauge, Invalid, Sense, Source, State, Timeouts,
    irq::{Causes, Pending},
};
use max77779_model::{ByteBank, CHG, FG, ModelConfig, PMIC, WordBank, intb};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn setup() -> (Sim<FlatRegs>, SimI2c, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(ModelConfig::default().bus()),
        Controller::new(PMIC),
    )
}
fn dropped(b: &mut SimI2c, reg: u8) {
    b.bus
        .target_mut::<ByteBank>(if reg >= 0xb0 { CHG } else { PMIC.addr })
        .unwrap()
        .device
        .ignore_next(reg);
}
#[test]
fn simultaneous_gauge_and_charger() {
    let (s, mut b, mut p) = setup();
    let mut fuel = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let mut chg = Charger::new(CHG);
    s.run(p.start(&mut b, &s)).unwrap();
    let local = Causes::INTERNAL;
    let external = Causes::COP_WARN.with(Causes::WCIN);
    s.run(chg.mask(&mut b, &s, !local.0)).unwrap();
    s.run(chg.set_interrupts(&mut b, &s, external, external))
        .unwrap();
    b.bus.target_mut::<WordBank>(FG).unwrap().device.reg[0xe0] = 0x80;
    let events = external.with(Causes::COP_ALERT).with(Causes::DONE);
    b.bus.target_mut::<ByteBank>(CHG).unwrap().device.reg[0xb0..=0xb1]
        .copy_from_slice(&events.0.to_le_bytes());
    assert!(intb(&mut b.bus));
    let pending = s.run(p.pending(&mut b, &s)).unwrap();
    assert_eq!(
        Source::pending(pending).collect::<Vec<_>>(),
        [Source::Gauge, Source::Charger]
    );
    // A premature parent ACK cannot deassert either active child.
    s.run(p.ack(&mut b, &s, pending)).unwrap();
    assert!(intb(&mut b.bus));
    assert_eq!(s.run(p.pending(&mut b, &s)), Ok(pending));
    let gauge = s.run(fuel.pending(&mut b, &s)).unwrap();
    s.run(fuel.ack(&mut b, &s, gauge)).unwrap();
    s.run(p.ack(&mut b, &s, Source::Gauge.bit())).unwrap();
    assert_eq!(s.run(p.pending(&mut b, &s)), Ok(Source::Charger.bit()));
    let flags = s.run(chg.interrupts(&mut b, &s, external, local)).unwrap();
    assert_eq!(
        flags.nested.lines().collect::<Vec<_>>(),
        [Causes::WCIN, Causes::COP_WARN]
    );
    assert_eq!(flags.masked, Causes::COP_ALERT);
    assert_eq!(flags.internal, Causes::DONE);
    assert!(flags.unclaimed.is_empty());
    s.run(chg.ack(&mut b, &s, flags.nested.0)).unwrap();
    assert!(b.bus.irq_asserted(CHG));
    s.run(chg.ack(&mut b, &s, flags.internal.0)).unwrap();
    s.run(p.ack(&mut b, &s, Source::Charger.bit())).unwrap();
    assert!(!intb(&mut b.bus));
    assert_eq!(s.run(chg.pending(&mut b, &s)), Ok(Causes::COP_ALERT.0));
    s.run(chg.set_interrupts(&mut b, &s, Causes::COP_ALERT, Causes::COP_ALERT))
        .unwrap();
    assert!(intb(&mut b.bus));
    let flags = s.run(chg.interrupts(&mut b, &s, external, local)).unwrap();
    assert_eq!(flags.unclaimed, Causes::COP_ALERT);
}

#[test]
fn mask_failures_are_visible_and_retryable() {
    let (s, mut b, mut p) = setup();
    dropped(&mut b, 0x24);
    assert_eq!(
        s.run(p.start(&mut b, &s)),
        Err(Error::Device(Fault::Mismatch(0x24)))
    );
    assert_eq!(p.state(), State::Masking);
    assert_eq!(
        s.run(p.pending(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(p.start(&mut b, &s)).unwrap();
    dropped(&mut b, 0x27);
    assert_eq!(
        s.run(p.droop_unmask(&mut b, &s, 1)),
        Err(Error::Device(Fault::Mismatch(0x27)))
    );
    s.run(p.droop_unmask(&mut b, &s, 1)).unwrap();
    dropped(&mut b, 0x24);
    assert_eq!(
        s.run(p.unmask(&mut b, &s, 1)),
        Err(Error::Device(Fault::Mismatch(0x24)))
    );
    assert_eq!(p.state(), State::Masking);
    s.run(p.unmask(&mut b, &s, 1)).unwrap();
    dropped(&mut b, 0x24);
    assert_eq!(
        s.run(p.stop(&mut b, &s)),
        Err(Error::Device(Fault::Mismatch(0x24)))
    );
    assert_eq!(p.state(), State::Masking);
    s.run(p.stop(&mut b, &s)).unwrap();
    assert_eq!(p.state(), State::Stopped);

    let mut chg = Charger::new(CHG);
    let own = Causes::COP_ALERT.with(Causes::WCIN);
    for r in [0xb3, 0xb4] {
        s.run(chg.mask(&mut b, &s, u16::MAX)).unwrap();
        dropped(&mut b, r);
        assert_eq!(
            s.run(chg.set_interrupts(&mut b, &s, own, own)),
            Err(Error::Device(Fault::Mismatch(r)))
        );
        s.run(chg.set_interrupts(&mut b, &s, own, own)).unwrap();
        assert_eq!(s.run(chg.enabled_interrupts(&mut b, &s)), Ok(own));
    }
    let count = b.transfers;
    assert_eq!(
        s.run(chg.set_interrupts(&mut b, &s, own, Causes::INLIM)),
        Err(Error::Invalid(Invalid::Mask))
    );
    assert_eq!(b.transfers, count);
}

#[test]
fn incomplete_parent_masks_block_dispatch() {
    for op in 0..3 {
        for at in 1..=if op == 0 { 4 } else { 2 } {
            let (s, mut b, mut p) = setup();
            if op != 0 {
                s.run(p.start(&mut b, &s)).unwrap();
            }
            let interrupted = {
                let mut bus = PauseAfter::new(&mut b, at);
                match op {
                    0 => step(pin!(p.start(&mut bus, &s))).map(|v| v.map(|_| ())),
                    1 => step(pin!(p.unmask(&mut bus, &s, 1))),
                    _ => step(pin!(p.stop(&mut bus, &s))),
                }
            };
            assert_eq!(interrupted, Poll::Pending);
            let expected = if op == 0 && at < 3 {
                State::Starting
            } else {
                State::Masking
            };
            assert_eq!(p.state(), expected);
            let before = b.transfers;
            assert_eq!(
                s.run(p.pending(&mut b, &s)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(
                s.run(p.ack(&mut b, &s, 1)),
                Err(Error::Invalid(Invalid::State))
            );
            assert_eq!(b.transfers, before);
            match op {
                0 => s.run(p.start(&mut b, &s)).map(|_| ()),
                1 => s.run(p.unmask(&mut b, &s, 1)),
                _ => s.run(p.stop(&mut b, &s)),
            }
            .unwrap();
            let bits = match op {
                0 => PMIC.enabled,
                1 => 1,
                _ => 0,
            };
            assert_eq!(
                b.bus.target::<ByteBank>(PMIC.addr).unwrap().device.reg[0x24],
                !bits
            );
            assert_eq!(
                p.state(),
                if op == 2 {
                    State::Stopped
                } else {
                    State::Running
                }
            );
        }
    }
}

#[test]
fn child_retries_preserve_independent_clients() {
    for at in 1..=3 {
        let (s, mut b, _) = setup();
        let mut chg = Charger::new(CHG);
        s.run(chg.mask(&mut b, &s, !Causes::INTERNAL.0)).unwrap();
        let owned = Causes::COP_WARN.with(Causes::INLIM);
        let r = {
            let mut bus = PauseAfter::new(&mut b, at);
            step(pin!(chg.set_interrupts(&mut bus, &s, owned, owned)))
        };
        assert_eq!(r, Poll::Pending);
        s.run(chg.set_interrupts(&mut b, &s, Causes::CC, Causes::CC))
            .unwrap();
        s.run(chg.set_interrupts(&mut b, &s, owned, owned)).unwrap();
        assert_eq!(
            s.run(chg.enabled_interrupts(&mut b, &s)),
            Ok(Causes::INTERNAL.with(owned).with(Causes::CC))
        );
    }
}

#[test]
fn send() {
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let hal = hw::NopHal::new();
    let mut charger = Charger::new(CHG);
    let mut parent = Controller::new(PMIC);
    {
        let f = charger.interrupts(&mut bus, &hal, Causes::COP_WARN, Causes::INTERNAL);
        assert_send(&f);
        println!("irq snapshot {}", size_of_val(&f));
    }
    {
        let f = charger.set_interrupts(&mut bus, &hal, Causes::COP_WARN, Causes::COP_WARN);
        assert_send(&f);
        println!("irq masks {}", size_of_val(&f));
    }
    {
        let f = parent.take_droop(&mut bus, &hal);
        assert_send(&f);
        println!("droop snapshot {}", size_of_val(&f));
    }
    {
        let f = parent.counters(&mut bus, &hal, Some(1), [3; 4]);
        assert_send(&f);
        println!("counter setup {}", size_of_val(&f));
    }
    {
        let f = parent.unmask(&mut bus, &hal, Source::Charger.bit());
        assert_send(&f);
        println!("parent mask {}", size_of_val(&f));
    }
    let mut fg = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    {
        let f = parent.ack_gauge(&mut bus, &hal, &mut fg, max77779::ctrl::alarm::Alerts::SOC);
        assert_send(&f);
        println!("gauge ack {}", size_of_val(&f));
    }
    {
        let f = parent.rearm_gauge(&mut bus, &hal, &mut fg);
        assert_send(&f);
        println!("gauge rearm {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn masks_partition_the_snapshot(status in any::<u16>(),enabled in any::<u16>(),nested in any::<u16>(),local in any::<u16>(),line in any::<u32>()) {
        let groups=Pending::decode(Causes(status),Causes(enabled),Causes(nested),Causes(local));
        let mut want=[0u16;4];
        for i in 0..16{
            let bit=1<<i;
            if status & bit!=0 {
                let group=if enabled&bit==0{3}else if nested&bit!=0{0}else if local&bit!=0{1}else{2};
                want[group]|=bit;
            }
        }
        prop_assert_eq!(want,[groups.nested.0,groups.internal.0,groups.unclaimed.0,groups.masked.0]);
        prop_assert_eq!(Source::from_index(line).map(Source::bit),1u8.checked_shl(line));
        prop_assert_eq!(Causes::line(line).map(|v|v.0),1u16.checked_shl(line));
        prop_assert_eq!(Source::pending(status as u8).map(Source::bit).sum::<u8>(),status as u8);
        prop_assert_eq!(Causes(status).lines().map(|v|v.0).sum::<u16>(),status);
    }
}
