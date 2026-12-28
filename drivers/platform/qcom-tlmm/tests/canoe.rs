//! The SM8850 pads: geometry, wake gates, second owners and storage.
use gpio::{Bias, Gpio, Trigger};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{
    Controller, Error, Invalid, Mode, Pad, Pin, Settings, Soc, Unsupported,
    pins::EGPIO,
    regs::canoe::{self, TLMM_CANOE},
};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim};

fn pin(n: u8) -> Pin {
    Pin::on(Soc::Canoe, n).unwrap()
}
fn world() -> Sim<TlmmModel> {
    Sim::new(TlmmModel::canoe(), DMA_BASE)
}

#[test]
fn geometry() {
    assert_eq!(pin(0).mux("qup2_se0_l0"), Ok(1));
    assert_eq!(pin(0).mux("egpio"), Ok(EGPIO));
    assert_eq!(pin(10).mux("tsense_pwm2"), Ok(4));
    assert_eq!(pin(47).mux("dp_hot"), Ok(2));
    assert_eq!(pin(60).mux("ibi_i3c"), Ok(3));
    assert_eq!(pin(87).mux("tsense_pwm1"), Ok(7));
    assert_eq!(pin(151).mux("vfr_1"), Ok(2));
}

#[test]
fn reserved_and_foreign_pins_touch_nothing() {
    assert_eq!(
        Pin::on(Soc::Canoe, 120),
        Err(Error::Unsupported(Unsupported::Reserved(120)))
    );
    assert_eq!(
        Pin::on(Soc::Canoe, 217),
        Err(Error::Invalid(Invalid::Pin(217)))
    );
    // Reserved on Holi, free here.
    assert_eq!(pin(13).pdc(), None);
    assert_eq!(pin(216).pdc(), Some(176));
    assert_eq!(pin(198).pdc(), Some(87));
    let s = world();
    let mut c = Controller::on(Soc::Canoe, s.mmio());
    let holi = Pin::new(22).unwrap();
    let foreign = Err(Error::Invalid(Invalid::Soc(22)));
    assert_eq!(c.configure(holi, Mode::Input, Bias::Up, 2), foreign);
    assert_eq!(c.wake(holi, true), foreign);
    assert_eq!(c.irq_handle().take_irq(holi).map(|_| ()), foreign);
    assert!(Controller::new(s.mmio()).wake(pin(0), true).is_err());
    assert_eq!(
        c.pad(Pad::EmmcClk, Bias::Up, Some(2)),
        Err(Error::Unsupported(Unsupported::Pad))
    );
    assert_eq!(c.i3c_mode(11), Err(Error::Invalid(Invalid::Engine(11))));
    assert_eq!(s.records().len(), 0);
}

#[test]
fn summary_interrupt_targets_the_application_processor() {
    let s = world();
    let mut c = Controller::on(Soc::Canoe, s.mmio());
    let p = pin(3);
    c.configure(p, Mode::Input, Bias::Up, 2).unwrap();
    c.wake_checked(p, true).unwrap();
    c.interrupt(p, Trigger::Falling).unwrap();
    s.with_device(|d, _| {
        // Target 3 above the untouched gate and its flag.
        assert_eq!(d.reg(canoe::GPIO_INTR_CFG.at(3, 0x1000)), 0x3db);
        d.input(p, true);
        d.input(p, false);
    });
    assert!(s.irq_asserted());
    assert!(c.irq_handle().take_irq(p).unwrap());
    assert!(!s.irq_asserted());
    let armed = c.save(p).unwrap();
    c.mask(p).unwrap();
    assert!(c.wake_enabled(p).unwrap());
    c.wake_checked(p, false).unwrap();
    c.restore(armed).unwrap();
    assert_eq!(c.save(p), Ok(armed));
}

#[test]
fn the_wake_gate_opens_the_way_to_the_pdc() {
    let s = world();
    let mut c = Controller::on(Soc::Canoe, s.mmio());
    let p = pin(18);
    assert_eq!(p.pdc(), Some(127));
    c.configure(p, Mode::Input, Bias::None, 2).unwrap();
    s.with_device(|d, _| {
        d.input(p, true);
        assert_eq!(d.pdc_input(p), None);
    });
    c.wake_checked(p, true).unwrap();
    s.with_device(|d, _| assert_eq!(d.pdc_input(p), Some(true)));
    // The summary line stays quiet: the PDC delivers this pin.
    assert!(!s.irq_asserted());
    // A pad without the flag has no gate.
    assert_eq!(
        c.wake_checked(pin(1), true),
        Err(Error::Unsupported(Unsupported::Wake))
    );
}

#[test]
fn a_pad_changes_owner_and_keeps_its_mux() {
    let s = world();
    let mut c = Controller::on(Soc::Canoe, s.mmio());
    let p = pin(48);
    let cfg = |s: &Sim<TlmmModel>| s.with_device(|d, _| d.reg(canoe::GPIO_CFG.at(48, 0x1000)));
    c.configure(p, Mode::Function("qup4_se0_l0"), Bias::Up, 2)
        .unwrap();
    assert_eq!(cfg(&s), 0x1807);
    c.apply(
        p,
        Settings {
            mode: Some(Mode::Function("egpio")),
            ..Settings::default()
        },
    )
    .unwrap();
    assert_eq!(cfg(&s), 0x0807);
    assert_eq!(c.set_remote(p, false), Ok(true));
    assert_eq!(cfg(&s), 0x1807);
    // GPIO 8 has one owner only.
    assert_eq!(c.set_remote(pin(8), true), Ok(false));
    assert!(pin(8).mux("egpio").is_err());
}

#[test]
fn storage_and_i3c() {
    let s = world();
    let mut c = Controller::on(Soc::Canoe, s.mmio());
    c.pad(Pad::SdClk, Bias::None, Some(16)).unwrap();
    c.pad(Pad::SdCmd, Bias::Up, Some(10)).unwrap();
    c.pad(Pad::UfsReset, Bias::Down, Some(8)).unwrap();
    c.ufs_reset(false).unwrap();
    c.set_i3c_mode(10, 0x15).unwrap();
    assert_eq!(c.i3c_mode(10), Ok(0x15));
    s.with_device(|d, _| {
        assert_eq!(d.reg(canoe::SDC2_CTL), 0x19e0);
        assert_eq!(d.reg(canoe::UFS_RESET_CTL), 0xb);
        assert_eq!(d.reg(canoe::UFS_RESET_IO), 1);
        assert_eq!(d.reg(canoe::QUP_I3C_MODE.at(9, 0x1000)), 0x15);
    });
}

fn bring_up(plan: &Removal) -> (Sim<TlmmModel>, Result<(), Error>) {
    let s = world();
    let r = (|| {
        let mut c = Controller::on(Soc::Canoe, Faulty::new(s.mmio(), plan));
        let p = pin(51);
        let old = c.save(p)?;
        c.set_remote(p, true)?;
        c.set_remote(p, false)?;
        c.configure(p, Mode::Input, Bias::Up, 2)?;
        c.wake_checked(p, true)?;
        c.interrupt(p, Trigger::Both)?;
        c.take_irq(p)?;
        c.get(p)?;
        c.restore(old)?;
        let card = c.save_pad(Pad::SdData)?;
        c.pad(Pad::SdData, Bias::Up, Some(10))?;
        c.restore_pad(card)?;
        c.ufs_reset(false)?;
        c.set_i3c_mode(1, 1)?;
        c.i3c_mode(1)?;
        Ok(())
    })();
    (s, r)
}

#[test]
fn audit_and_removal() {
    let whole = Removal::after(u64::MAX);
    let (s, r) = bring_up(&whole);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, TLMM_CANOE).count(), 0);
    assert_eq!(audit::sync(&trace, TLMM_CANOE).count(), 0);
    for k in 0..=whole.accesses() {
        let cut = Removal::after(k);
        match bring_up(&cut).1 {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
