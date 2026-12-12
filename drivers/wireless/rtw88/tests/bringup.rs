//! Bring-up against the model, every chip row: probe (e-fuse, feature
//! report), PCIe PHY setup, power on, firmware download (reserved page +
//! DDMA on 3081 parts, the register window on RTL8723D), the TX FIFO and
//! H2C queue, start, and the general/PHY-DM info H2C packets.

mod common;

use common::*;
use rtw88::ctrl::State;
use rtw88::queue::TxQueue;
use rtw88::regs::{self, ocp};
use rtw88::wire::fw::{FwImage, Mem};
use rtw88::wire::h2c;
use rtw88::{Error, Invalid};
use rtw88_model::{ModelConfig, firmware_for};

fn each_chip() -> [ModelConfig; 5] {
    [
        ModelConfig::rtl8822b(),
        ModelConfig::rtl8822c(),
        ModelConfig::rtl8821c(),
        ModelConfig::rtl8723d(),
        ModelConfig::rtl8814a(),
    ]
}

#[test]
fn every_chip_comes_up() {
    for cfg in each_chip() {
        let name = cfg.chip.name;
        let (sim, mut ctrl, _pci, mut rings) = world(cfg);
        let v = bring_up(&sim, &mut ctrl, &mut rings);
        assert_eq!(ctrl.state(), State::Running, "{name}");
        assert_eq!(ctrl.firmware(), Some(v));
        let chip = ctrl.chip();
        sim.with_device(|m, _| {
            assert!(m.powered() && m.firmware_running(), "{name}");
            let fw = firmware_for(chip);
            if chip.is_3081() {
                assert_eq!(v.to_string(), "9.9.15");
                let img = FwImage::parse(&fw, chip.wcpu).unwrap();
                for p in img.parts() {
                    let at = p.offset as usize;
                    assert_eq!(
                        m.mem(p.dst, p.len as usize),
                        &fw[at..at + p.len as usize],
                        "{name} {:?}",
                        p.mem
                    );
                }
                let total: u32 = img.parts().map(|p| p.len).sum();
                assert_eq!(m.stats.ddma.1, u64::from(total));
                // linux: rtw_fw_send_general_info() and rtw_fw_send_phydm_info()
                let subs: Vec<_> = m.h2c_pkts.iter().map(|(h, _)| (h.sub_cmd, h.seq)).collect();
                assert_eq!(
                    subs,
                    [(h2c::pkt::GENERAL_INFO, 0), (h2c::pkt::PHYDM_INFO, 1)],
                    "{name}"
                );
            } else {
                assert_eq!(v.to_string(), "48.0.0");
                assert_eq!(&m.legacy_code()[..9000], &fw[32..]);
                assert!(m.h2c_pkts.is_empty(), "no H2C queue on 8051 parts");
            }
            if chip.recover_bt_device {
                assert_eq!(
                    m.h2c_cmds.first().map(|c| c[0]),
                    Some(h2c::cmd::RECOVER_BT_DEV)
                );
            }
        });
        // linux: priority_queue_cfg() and txdma_queue_mapping()
        let l = ctrl.fifo().unwrap();
        if chip.is_3081() {
            let info1 = sim.with_device(|m, _| m.reg(regs::fifopage_info(1).offset));
            assert_eq!(info1 & 0xffff, u32::from(chip.page_table.hq), "{name}");
            let fp = sim.with_device(|m, _| m.reg(regs::FIFOPAGE_CTRL_2.offset));
            assert_eq!(fp & 0xfff, u32::from(l.rsvd_boundary), "{name}");
            let head = sim.with_device(|m, _| m.reg(regs::H2C_HEAD.offset));
            assert_eq!(head & 0x3ffff, l.h2cq().0);
        }
        let map = sim.with_device(|m, _| m.reg(regs::TXDMA_PQ_MAP.offset)) & 0xffff;
        assert_eq!(map, u32::from(rtw88::fifo::pq_map(&chip.rqpn)));
        // Interrupts on: the masks Linux programs.
        let himr0 = sim.with_device(|m, _| m.reg(regs::HIMR0.offset));
        assert_eq!(himr0, ctrl.config().masks.imr0);
    }
}

#[test]
fn probe_reads_the_efuse_and_feature_report() {
    for cfg in each_chip() {
        let name = cfg.chip.name;
        let (sim, mut ctrl, _pci, mut rings) = world(cfg.clone());
        let p = probe(&sim, &mut ctrl, &mut rings);
        assert!(p.efuse.mac_valid(), "{name}");
        assert_eq!(p.efuse.mac_addr[..3], [0x00, 0xe0, 0x4c]);
        assert_eq!(p.efuse.channel_plan, 0x20);
        assert!(p.efuse.btcoex, "rf_board_option 0x21");
        if ctrl.chip().efuse.rfe {
            assert_eq!(p.efuse.rfe_option, rfe_of(&cfg));
        } else {
            assert_eq!(p.efuse.rfe_option, 0, "RTL8723D reads no RFE option");
        }
        if ctrl.chip().hw_feature_report {
            let cap = p.hw_cap.unwrap();
            assert!(cap.nss >= 1 && cap.nss <= ctrl.rf_paths(), "{name}");
        } else {
            assert_eq!(p.hw_cap, None);
        }
        // linux: rtw_chip_efuse_disable(): powered off afterwards
        assert_eq!(ctrl.state(), State::Stopped);
        sim.with_device(|m, _| {
            assert!(!m.powered());
            assert_eq!(m.stats.efuse_reads, u32::from(ctrl.chip().phy_efuse_size));
        });
        assert_eq!(ctrl.detected().efuse, Some(p.efuse));
        // A probe then an open, as Linux does.
        rings.reset();
        bring_up(&sim, &mut ctrl, &mut rings);
        assert_eq!(ctrl.state(), State::Running);
    }
}

fn rfe_of(cfg: &ModelConfig) -> u8 {
    match cfg.chip.id {
        rtw88::ChipId::Rtl8822B => 2,
        rtw88::ChipId::Rtl8822C => 5,
        _ => 1,
    }
}

#[test]
fn pcie_phy_setup_follows_the_chip_row() {
    // RTL8822BE cut C: ten Gen1 and ten Gen2 PHY parameters over MDIO, CLKREQ on.
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8822b());
    probe(&sim, &mut ctrl, &mut rings);
    sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.stats.mdio.len(), 20);
        assert_eq!(m.stats.mdio[0], (0, 0x01, 0xa841));
        assert_eq!(m.stats.mdio[10], (2, 0x01, 0xa841), "Gen2 page");
        assert_eq!(
            m.stats.mdio[19],
            (3, 0x0a, 0x3040),
            "address 0x2a: page 3, register 0x0a"
        );
        assert_eq!(m.dbi(0x0719) & (1 << 4), 1 << 4, "CLKREQ_SW_EN");
    });
    assert_eq!(ctrl.detected().link_ctrl, Some(0x0102));

    // RTL8822CE: no PHY rows, CLKDLY cleared, RFE 5 sets CF_L_V2.
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8822c());
    probe(&sim, &mut ctrl, &mut rings);
    sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.stats.mdio, []);
        assert!(m.stats.dbi.contains(&(0x0725, 0)));
        assert_eq!(m.reg(regs::ANAPARSW_MAC_0.offset) >> 28 & 3, 1);
    });

    // RTL8821CE: completion timeout disabled in configuration space.
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8821c());
    probe(&sim, &mut ctrl, &mut rings);
    sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    let cap = hw::pci::pcie::ExpCap::find(&pci).unwrap();
    assert_ne!(cap.read16(&pci, hw::pci::pcie::PCI_EXP_DEVCTL2) & 0x10, 0);

    // ASPM disabled by a DMI quirk: CLKREQ left alone.
    let mut config = config_for(&ModelConfig::rtl8822b());
    config.quirks = rtw88::quirks::Quirks::NO_ASPM;
    let (sim, mut ctrl, pci, _rings) = world_with(ModelConfig::rtl8822b(), config);
    sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.dbi(0x0719), 0));
}

#[test]
fn a_mac_left_on_is_powered_off_first() {
    let cfg = ModelConfig {
        mac_on_at_start: true,
        ..ModelConfig::rtl8822b()
    };
    let (sim, mut ctrl, _pci, mut rings) = world(cfg);
    bring_up(&sim, &mut ctrl, &mut rings);
    sim.with_device(|m, _| {
        assert_eq!((m.stats.power_offs, m.stats.power_ons), (1, 1));
    });
}

#[test]
fn stop_and_restart() {
    let (sim, mut ctrl, _pci, mut rings) = world(ModelConfig::rtl8822c());
    bring_up(&sim, &mut ctrl, &mut rings);
    sim.run(ctrl.stop(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
    assert_eq!(sim.with_device(|m, _| m.reg(regs::HIMR0.offset)), 0);
    sim.with_device(|m, _| assert!(!m.powered()));
    rings.reset();
    bring_up(&sim, &mut ctrl, &mut rings);
    assert_eq!(ctrl.state(), State::Running);
    sim.with_device(|m, _| assert_eq!(m.stats.power_ons, 2));
}

#[test]
fn out_of_order_calls_are_refused() {
    let (sim, mut ctrl, _pci, mut rings) = world(ModelConfig::rtl8822b());
    let fw = firmware_for(ctrl.chip());
    let r = sim.run(ctrl.download_firmware(&sim, &mut rings.rsvd, &fw));
    assert_eq!(r, Err(Error::Invalid(Invalid::State)));
    assert_eq!(
        sim.run(ctrl.init_trx(&sim)),
        Err(Error::Invalid(Invalid::State))
    );
    assert!(ctrl.start(&sim).is_err());
    assert!(ctrl.try_h2c_command(&[0; 8]).is_err());
    let r = ctrl.submit_h2c_packet(&sim, &mut rings.beq, 1, &[]);
    assert!(r.is_err());
    // A non-H2C ring is refused once running too.
    bring_up(&sim, &mut ctrl, &mut rings);
    let r = ctrl.submit_h2c_packet(&sim, &mut rings.beq, 1, &[]);
    assert_eq!(r, Err(Error::Invalid(Invalid::Queue(TxQueue::Be as u8))));
}

#[test]
fn the_ddma_destinations_are_the_headers() {
    let (sim, mut ctrl, _pci, mut rings) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut rings);
    let fw = firmware_for(ctrl.chip());
    let img = FwImage::parse(&fw, ctrl.chip().wcpu).unwrap();
    let dsts: Vec<_> = img.parts().map(|p| (p.mem, p.dst)).collect();
    assert_eq!(dsts, [(Mem::Dmem, ocp::DMEM), (Mem::Imem, ocp::IMEM)]);
}
