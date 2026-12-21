//! Independent selection of TLMM mux, pad and drive fields.
use gpio::{Bias, Gpio, Trigger};
use probe::{Faulty, fault::DropWrites};
use proptest::prelude::*;
use qcom_tlmm::{Controller, Mode, Pin, Settings, regs, wire};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim};

#[test]
fn mux_alone_preserves_output_enable_and_latch() {
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio());
    let p = Pin::new(0).unwrap();
    c.configure(p, Mode::Output(true), Bias::Up, 8).unwrap();
    let gpio = c.save(p).unwrap();
    let alternate = Settings {
        mode: Some(Mode::Function("qup00")),
        ..Settings::default()
    };
    c.apply(p, alternate).unwrap();
    assert!(c.matches(p, alternate).unwrap());
    assert!(c.set(p, false).is_err());
    let returning = Settings {
        mode: Some(Mode::Function("gpio")),
        ..Settings::default()
    };
    c.apply(p, returning).unwrap();
    assert!(c.get(p).unwrap());
    assert_eq!(c.save(p).unwrap(), gpio);
    c.set(p, false).unwrap();
}

#[test]
fn electrical_change_keeps_live_irq_and_extended_mux() {
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio());
    let p = Pin::new(0).unwrap();
    let pad = Settings {
        drive_ma: Some(6),
        bias: Some(Bias::Up),
        mode: None,
    };
    assert!(
        c.apply(
            p,
            Settings {
                mode: Some(Mode::Function("gpio0")),
                ..pad
            }
        )
        .is_err()
    );
    assert!(
        c.apply(
            p,
            Settings {
                drive_ma: Some(3),
                ..pad
            }
        )
        .is_err()
    );
    c.apply(p, Settings::default()).unwrap();
    assert!(c.matches(p, Settings::default()).unwrap());
    assert_eq!(h.records().len(), 0);
    c.interrupt(p, Trigger::Rising).unwrap();
    h.with_device(|d, _| {
        d.extended(p);
        d.input(p, true);
    });
    assert!(h.irq_asserted());
    c.apply(p, pad).unwrap();
    assert!(c.matches(p, pad).unwrap());
    h.with_device(|d, _| assert_eq!(d.reg(regs::GPIO_CFG), 0x883));
    assert!(h.irq_asserted());
    assert!(c.take_irq(p).unwrap());
    c.apply(
        p,
        Settings {
            mode: Some(Mode::Output(true)),
            ..Settings::default()
        },
    )
    .unwrap();
    h.with_device(|d, _| assert_eq!(d.reg(regs::GPIO_CFG), 0x1a83));
}
#[test]
fn readback_checks_both_mux_and_latch() {
    let p = Pin::new(0).unwrap();
    let fields = Settings {
        mode: Some(Mode::Output(true)),
        drive_ma: Some(8),
        bias: None,
    };
    for reg in [regs::GPIO_CFG, regs::GPIO_IN_OUT] {
        let h = Sim::new(TlmmModel::default(), DMA_BASE);
        let mut c = Controller::new(Faulty::new(h.mmio(), DropWrites { offset: reg.offset }));
        assert_eq!(
            c.apply(p, fields),
            Err(qcom_tlmm::Error::Device(qcom_tlmm::Fault::Readback(
                reg.offset
            )))
        );
        assert!(!c.matches(p, fields).unwrap());
    }
}
proptest! {
    #[test]
    fn independent_fields(old in any::<u32>(), mux in proptest::option::of(0u8..16), strength in proptest::option::of(0u32..8), oe in proptest::option::of(any::<bool>())){
        let bits=wire::patch(old,mux,None,strength,oe);
        let first=wire::patch(old,mux,None,None,None);
        let both=wire::patch(first,None,None,strength,oe);
        prop_assert_eq!(bits,both);
        prop_assert_eq!(bits & 3,old & 3);
        prop_assert_eq!(bits,wire::patch(bits,mux,None,strength,oe));
    }
}

fn lost(reg: hw::Reg<u32>) -> DropWrites {
    DropWrites { offset: reg.offset }
}

#[test]
fn lost_preload_never_enables_the_driver() {
    use gpio::Direction;
    let pin = Pin::new(0).unwrap();
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(Faulty::new(h.mmio(), lost(regs::GPIO_IN_OUT)));
    for result in [
        c.configure(pin, Mode::Output(true), Bias::Up, 8),
        c.set_direction(pin, Some(true)),
    ] {
        assert!(
            matches!(result, Err(qcom_tlmm::Error::Device(_))),
            "{result:?}"
        );
        h.with_device(|d, _| assert_eq!(d.reg(regs::GPIO_CFG) & (1 << 9), 0));
    }
}

#[test]
fn restore_requires_the_pad_before_rearming_irq() {
    let pin = Pin::new(0).unwrap();
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio());
    c.configure(pin, Mode::Input, Bias::Up, 4).unwrap();
    c.interrupt(pin, Trigger::Falling).unwrap();
    let snap = c.save(pin).unwrap();
    c.configure(pin, Mode::Output(true), Bias::Down, 8).unwrap();
    for reg in [regs::GPIO_CFG, regs::GPIO_IN_OUT] {
        let mut flaky = Controller::new(Faulty::new(h.mmio(), lost(reg)));
        let result = flaky.restore(snap);
        assert!(
            matches!(result, Err(qcom_tlmm::Error::Device(_))),
            "{result:?}"
        );
        h.with_device(|d, _| assert_eq!(d.reg(regs::GPIO_INTR_CFG) & 1, 0));
    }
    c.restore(snap).unwrap();
    assert_eq!(c.save(pin), Ok(snap));
}

#[test]
fn lost_storage_drive_or_reset_is_reported() {
    use qcom_tlmm::{Error, Fault, Pad};
    let h = Sim::new(TlmmModel::default(), DMA_BASE);
    for (pad, reg) in [
        (Pad::EmmcRclk, regs::SDC1_RCLK_CTL),
        (Pad::EmmcClk, regs::SDC1_CTL),
        (Pad::SdData, regs::SDC2_CTL),
        (Pad::UfsReset, regs::UFS_RESET_CTL),
    ] {
        let drive = (pad != Pad::EmmcRclk).then_some(10);
        let mut c = Controller::new(h.mmio());
        let before = c.save_pad(pad).unwrap();
        let mut flaky = Controller::new(Faulty::new(h.mmio(), lost(reg)));
        let error = Err(Error::Device(Fault::Readback(reg.offset)));
        assert_eq!(flaky.pad(pad, Bias::Down, drive), error);
        c.pad(pad, Bias::Down, drive).unwrap();
        assert_ne!(before, c.save_pad(pad).unwrap());
        assert_eq!(flaky.restore_pad(before), error);
        c.restore_pad(before).unwrap();
        assert_eq!(before, c.save_pad(pad).unwrap());
    }
    let mut c = Controller::new(Faulty::new(h.mmio(), lost(regs::UFS_RESET_IO)));
    assert_eq!(
        c.ufs_reset(false),
        Err(Error::Device(Fault::Readback(regs::UFS_RESET_IO.offset)))
    );
    c.ufs_reset(true).unwrap();
}

#[test]
fn restoring_a_storage_pad_keeps_newer_requests_on_the_same_word() {
    use qcom_tlmm::Pad::*;
    for group in [[EmmcClk, EmmcCmd, EmmcData], [SdClk, SdCmd, SdData]] {
        let h = Sim::new(TlmmModel::default(), DMA_BASE);
        let mut c = Controller::new(h.mmio());
        for owner in group {
            c.pad(owner, Bias::Down, Some(4)).unwrap();
            let old = c.save_pad(owner).unwrap();
            for neighbor in group {
                if owner == neighbor {
                    continue;
                }
                c.pad(owner, Bias::Up, Some(16)).unwrap();
                c.pad(neighbor, Bias::Up, Some(16)).unwrap();
                let keep = c.save_pad(neighbor).unwrap();
                c.restore_pad(old).unwrap();
                assert_eq!(c.save_pad(neighbor), Ok(keep));
                assert_eq!(c.save_pad(owner), Ok(old));
                c.pad(neighbor, Bias::None, Some(2)).unwrap();
            }
        }
    }
}
