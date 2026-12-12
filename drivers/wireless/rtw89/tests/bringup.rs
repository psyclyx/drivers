//! Bring-up against the model: power-on (table and function forms),
//! the download-mode DLE, the PCIe pre-init, the firmware download, start
//! and stop; and the chips whose bring-up is a gap say so.

mod common;

use common::*;
use hw::Kind;
use rtw89::State;
use rtw89::error::{Error, Unsupported};
use rtw89::irq::IntrMode;
use rtw89::regs;
use rtw89_model::{ModelConfig, container, firmware_v0, test_firmware};

#[test]
fn rtl8852b_comes_up_with_firmware_running() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    let v = bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert_eq!((v.major, v.minor, v.sub, v.idx), (0, 29, 41, 2));
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(ctrl.firmware(), Some(v));
    sim.with_device(|m, _| {
        assert!(m.powered() && m.firmware_running());
        // Every section byte arrived (5000 + 1024 + 300), in 2020-byte parts.
        assert_eq!(m.stats.fwdl_bytes, 6324);
        assert_eq!(m.stats.fwdl_packets, 3 + 1 + 1);
        // The XTAL SI writes of rtw8852b_pwr_on_func().
        assert_eq!(m.stats.xtal_writes, 11);
        // The normal interrupt masks.
        assert_eq!(
            m.reg(regs::PCIE_HIMR00.offset),
            rtw89::irq::MASKS_AX.normal.isr0
        );
        assert_eq!(m.reg(regs::HIMR0.offset), rtw89::irq::MASKS_AX.normal.halt);
        // The rings: FWCMD length and base.
        assert_eq!(m.reg(regs::CH12_TXBD_NUM.offset) & 0xffff, 64);
        assert_ne!(m.reg(regs::CH12_TXBD_DESA_L.offset), 0);
        // RTL8852B has a single band: ACH4 was never programmed.
        assert_eq!(m.reg(regs::ACH0_TXBD_DESA_L.at(4, 8).offset), 0);
    });
    let ev = sim.events();
    assert!(ev.iter().any(|e| e.contains("FwReady")), "{ev:?}");
    assert!(ev.iter().any(|e| e.contains("Running")), "{ev:?}");
}

#[test]
fn rtl8852a_runs_linux_s_power_table() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852a());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    sim.with_device(|m, _| {
        assert!(m.firmware_running());
        // No XTAL SI in the table form; MDIO tuning from the 8852A pre-init (deglitch, l2_rxen_lat).
        assert_eq!(m.stats.xtal_writes, 0);
        assert_eq!(m.stats.mdio_writes, 4);
    });
    // The CBV cut sets the trunc modes (rtw89_pci_mode_op()).
    let cfg1 = sim.with_device(|m, _| m.reg(regs::PCIE_INIT_CFG1.offset));
    assert_ne!(cfg1 & (1 << 5), 0);
}

#[test]
fn rtl8851b_comes_up() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8851b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| {
        // rtw8851b_pwr_on_func() has one XTAL SI write fewer than 8852B's... and DRV_LATCH.
        assert_eq!(m.stats.xtal_writes, 10);
        assert_eq!(m.stats.mdio_writes, 2, "dphy_delay and autok_x");
    });
}

#[test]
fn a_mac_left_on_is_powered_off_and_on_again() {
    let cfg = ModelConfig {
        mac_on_at_start: true,
        ..ModelConfig::rtl8852b()
    };
    let (sim, mut ctrl, pci, mut rings) = world(cfg);
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("already powered on"))
    );
}

#[test]
fn the_closest_cut_is_downloaded_from_a_container() {
    let old = firmware_v0((0, 1, 0, 0), &[(5, 0, vec![1; 100], false)]);
    let newer = test_firmware();
    let too_new = firmware_v0((0, 9, 0, 0), &[(5, 0, vec![2; 100], false)]);
    let file = container(&[(0, 1, old), (1, 1, newer), (5, 1, too_new)]);
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    let plans = rings.plans();
    let v = sim
        .run(ctrl.bring_up(&sim, &pci, &plans, &mut rings.fwcmd, &file))
        .unwrap();
    assert_eq!(v.minor, 29, "cut 1 picks the cut-1 entry");
}

#[test]
fn stop_powers_off() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    sim.run(ctrl.stop(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
    sim.with_device(|m, _| {
        assert!(!m.powered());
        assert_eq!(m.reg(regs::PCIE_HIMR00.offset), 0);
    });
    // And it comes back up.
    rings.fwcmd.reset();
    rings.rxq.reset();
    rings.rpq.reset();
    rings.ach0.reset(|_| {});
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn chips_without_a_power_sequence_say_so() {
    for cfg in [
        ModelConfig {
            chip: &rtw89::chip::RTL8852C,
            device_id: 0xc852,
            ..ModelConfig::rtl8852b()
        },
        ModelConfig::rtl8922a(),
    ] {
        let (sim, mut ctrl, _pci, _rings) = world(cfg);
        let e = sim.run(ctrl.power_on(&sim)).unwrap_err();
        assert!(
            matches!(e, Error::Unsupported(Unsupported::Sequence { .. })),
            "{e:?}"
        );
        assert_eq!(e.kind(), Kind::Unsupported);
    }
}

#[test]
fn recovery_masks_are_programmed_by_mode() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert_eq!(
        ctrl.irq_mode_for(rtw89::ser::SerAction::RecoveryStart),
        Some(IntrMode::Recovery)
    );
    let m = sim.with_device(|m, _| m.reg(regs::PCIE_HIMR00.offset));
    assert_eq!(m, rtw89::irq::MASKS_AX.recovery.isr0);
    ctrl.irq_mode_for(rtw89::ser::SerAction::RecoveryComplete);
    let m = sim.with_device(|m, _| m.reg(regs::PCIE_HIMR00.offset));
    assert_eq!(m, rtw89::irq::MASKS_AX.normal.isr0);
}
