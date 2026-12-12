//! Bring-up against the model: power-on (table and function forms),
//! the download-mode DLE, the PCIe pre-init, the firmware download, start
//! and stop, for every chip row (RTL8852C's HAXI layout, RTL8922A's BE MAC
//! and PCIe); a row without a sequence says so, and the model refuses
//! another chip's power sequence.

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
fn a_chip_row_without_a_power_sequence_says_so() {
    let chip: &'static rtw89::ChipInfo = Box::leak(Box::new(rtw89::ChipInfo {
        power_on: None,
        ..rtw89::chip::RTL8852C
    }));
    let cfg = ModelConfig::rtl8852c();
    let config = rtw89::Config {
        chip,
        ..config_for(&cfg)
    };
    let (sim, mut ctrl, _pci, _rings) = world_with(cfg, config);
    let e = sim.run(ctrl.power_on(&sim)).unwrap_err();
    assert!(
        matches!(e, Error::Unsupported(Unsupported::Sequence { .. })),
        "{e:?}"
    );
    assert_eq!(e.kind(), Kind::Unsupported);
}

#[test]
fn rtl8852c_comes_up_over_haxi() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852c());
    let v = bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert_eq!(v.minor, 29);
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| {
        assert!(m.powered() && m.firmware_running());
        assert_eq!(m.stats.fwdl_bytes, 6324);
        // rtw8852c_pwr_on_func(): 10 XTAL SI writes; rtw8852c_mac_enable_bb_rf(): 5.
        assert_eq!(m.stats.xtal_writes, 15);
        // dmac_func_pre_en: the AXI DMA on, HAXI in PCIe 1B mode.
        assert_ne!(m.reg(regs::PLATFORM_ENABLE.offset) & (1 << 3), 0);
        // The OCP level the power function sets before its RDY_SYSPWR poll.
        assert_eq!(
            m.reg(regs::SPS_DIG_ON_CTRL0.offset) & (0x7 << 13),
            0x7 << 13
        );
        // The ACH0 ring over the v1 (HAXI) descriptor-address registers.
        let a = rtw89::chip::DMA_AX_V1.tx[0].desa_l as usize;
        assert_ne!(m.reg(a), 0);
        assert_eq!(
            m.reg(regs::HAXI_HIMR00.offset),
            rtw89::irq::MASKS_AX_V1.normal.isr0
        );
    });
    // A frame out and back over the HAXI rings.
    frame_round_trip(&sim, &ctrl, &mut rings);
}

#[test]
fn rtl8922a_comes_up_with_the_be_mac_and_pcie() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8922a());
    let v = bring_up(&sim, &mut ctrl, &pci, &mut rings);
    assert_eq!((v.hdr_ver, v.minor, v.sub), (1, 35, 54));
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| {
        assert!(m.powered() && m.firmware_running());
        // Every section byte, in the header's 2000-byte parts.
        assert_eq!(m.stats.fwdl_bytes, 6324);
        assert_eq!(m.stats.fwdl_packets, 3 + 1 + 1);
        // rtw8922a_pwr_on_func(): 16 XTAL SI writes.
        assert_eq!(m.stats.xtal_writes, 16);
        // The BE DLE layout: the PLE starts 26 bound units in (212992 bytes).
        assert_eq!((m.reg(regs::PLE_PKTBUF_CFG.offset) >> 8) & 0x7f, 26);
        // hfc_h2c_cfg_be(): CH12 flow control on, FC off.
        assert_eq!(m.reg(regs::BE_HCI_FC_CTRL.offset) & 0x9, 0x8);
        // rtw89_mac_fwdl_preconfig_be(), the secure-boot allocation.
        assert_eq!(m.reg(regs::BE_FW_AUTO_CAL_DELAY.offset) & 0xffff, 0);
        assert_eq!(
            m.reg(regs::BE_SECURE_BOOT_MALLOC_INFO.offset),
            regs::bits::BE_SECURE_BOOT_MALLOC_8922A
        );
        // Post-init: WP DMA and every TX channel running; CH13/14 stopped.
        let stop = m.reg(regs::BE_HAXI_DMA_STOP1.offset);
        assert_eq!(stop & (1 << 31 | 0x1fff), 0);
        assert_eq!(stop & (0x3 << 13), 0x3 << 13);
        // RX interrupt mitigation and LTR.
        assert_eq!(m.reg(regs::BE_PCIE_MIT0_CNT.offset) >> 24, 128);
        assert_eq!(m.reg(regs::BE_LTR_LATENCY_IDX3_V1.offset), 0x9003_9003);
        assert_eq!(
            m.reg(regs::BE_HAXI_HIMR00.offset),
            rtw89::irq::MASKS_BE.normal.isr0
        );
    });
    frame_round_trip(&sim, &ctrl, &mut rings);
}

#[test]
fn rtl8922a_resets_a_mac_left_on_without_a_retry() {
    let cfg = ModelConfig {
        mac_on_at_start: true,
        ..ModelConfig::rtl8922a()
    };
    let (sim, mut ctrl, pci, mut rings) = world(cfg);
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    // rtw89_mac_reset_pwr_state_be() powers it off itself: no AX-style
    // "already powered on" error and retry.
    assert!(
        !sim.logs()
            .iter()
            .any(|(_, l)| l.contains("already powered on"))
    );
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn new_chips_stop_and_come_back() {
    for cfg in [ModelConfig::rtl8852c(), ModelConfig::rtl8922a()] {
        let (sim, mut ctrl, pci, mut rings) = world(cfg);
        bring_up(&sim, &mut ctrl, &pci, &mut rings);
        sim.run(ctrl.stop(&sim)).unwrap();
        assert_eq!(ctrl.state(), State::Stopped);
        sim.with_device(|m, _| assert!(!m.powered()));
        rings.fwcmd.reset();
        rings.rxq.reset();
        rings.rpq.reset();
        rings.ach0.reset(|_| {});
        bring_up(&sim, &mut ctrl, &pci, &mut rings);
        assert_eq!(ctrl.state(), State::Running);
        frame_round_trip(&sim, &ctrl, &mut rings);
    }
}

/// A chip row with another chip's power table: the model's power state
/// machine never confirms, and the driver times out on the poll.
fn wrong_power_table(cfg: ModelConfig, table: &'static [rtw89::prog::Op]) -> Error {
    let chip: &'static rtw89::ChipInfo = Box::leak(Box::new(rtw89::ChipInfo {
        power_on: Some(table),
        ..*cfg.chip
    }));
    let config = rtw89::Config {
        chip,
        ..config_for(&cfg)
    };
    let (sim, mut ctrl, _pci, _rings) = world_with(cfg, config);
    let e = sim.run(ctrl.power_on(&sim)).unwrap_err();
    sim.with_device(|m, _| assert!(!m.powered()));
    e
}

#[test]
fn the_model_rejects_another_chip_s_power_sequence() {
    // RTL8852B's function never sets RTL8852C's OCP level: RDY_SYSPWR never comes.
    let e = wrong_power_table(ModelConfig::rtl8852c(), rtw89::power::RTL8852B_ON);
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: rtw89::error::Wait::PowerPoll(4),
                ..
            }
        ),
        "{e:?}"
    );
    // RTL8852C's function never arms RTL8922A's CMAC LPS restore: APFN_ONMAC
    // never self-clears.
    let e = wrong_power_table(ModelConfig::rtl8922a(), rtw89::power::RTL8852C_ON);
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: rtw89::error::Wait::PowerPoll(4),
                ..
            }
        ),
        "{e:?}"
    );
}

#[test]
fn rtl8922a_without_the_secure_boot_allocation_fails_security() {
    let cfg = ModelConfig::rtl8922a();
    let chip: &'static rtw89::ChipInfo = Box::leak(Box::new(rtw89::ChipInfo {
        secure_boot_malloc: 0,
        ..rtw89::chip::RTL8922A
    }));
    let config = rtw89::Config {
        chip,
        ..config_for(&cfg)
    };
    let (sim, mut ctrl, pci, mut rings) = world_with(cfg, config);
    let plans = rings.plans();
    let fw = rtw89_model::test_firmware_for(&rtw89::chip::RTL8922A);
    let r = sim.run(ctrl.bring_up(&sim, &pci, &plans, &mut rings.fwcmd, &fw));
    // fwdl_status_map[5] = RTW89_FWDL_SECURITY_FAIL, seen at the
    // WCPU_FWDL_DONE check after the sections.
    assert_eq!(r, Err(Error::Device(rtw89::Fault::Fwdl(3))));
    assert_eq!(ctrl.state(), State::Failed);
}

/// One frame through ACH0 and back on RXQ, released on RPQ.
fn frame_round_trip(sim: &S, ctrl: &Ctrl, rings: &mut Rings) {
    use hw::{DmaBuffer, Segment};
    let bytes: Vec<u8> = (0..300u32).map(|i| (i * 3) as u8).collect();
    let mut buf = sim.alloc(300, 8);
    buf.write_bytes(0, &bytes);
    buf.sync_for_device(0, 300);
    let body = [0u8; 32];
    let n = ctrl.chip().txwd.body_size();
    rings
        .ach0
        .transmit(&body[..n], Segment::new(buf.bus_addr(), 300))
        .unwrap();
    rings.ach0.kick(sim);
    rings.rxq.poll(sim).unwrap();
    let mut got = Vec::new();
    while let rtw89::RxNext::Buf(b) = rings.rxq.next_buf().unwrap() {
        let mut v = vec![0u8; usize::from(b.len)];
        rings.rxq.read(&b, 0, &mut v);
        got.extend_from_slice(&v);
        rings.rxq.release(&b);
    }
    rings.rxq.publish(sim);
    assert_eq!(&got[..300], &bytes[..]);
    let (rpq, ach0) = (&mut rings.rpq, &mut rings.ach0);
    let mut released = 0;
    rpq.release_reports(sim, |r| {
        ach0.on_release(&r).unwrap();
        released += 1;
    })
    .unwrap();
    assert_eq!(released, 1);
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
