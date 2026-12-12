//! The phylib parts (5785, 57780): the external PHY found on MDIO, the
//! driver Linux would bind to it configured as that driver does, the
//! 5785's MAC-side PHY interface, autonegotiation through the generic
//! clause-22 registers, and the link reported to the MAC as
//! `tg3_adjust_link()` does.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use eth::mii::{CTL1000_AS_MASTER, CTL1000_ENABLE_MASTER, MII_BMCR, MII_CTRL1000};
use eth::{Duplex, Speed};
use hw::DmaBuffer;
use sim::{DMA_BASE, Sim};
use tg3::phy::PhyFlags;
use tg3::phylib::reg as preg;
use tg3::regs::{self, mac_mode, mi, phycfg, sram};
use tg3::tx::Segment;
use tg3::wire::phylib::{Driver, Interface, id};
use tg3::{Error, LinkEvent, TxOpts, Unsupported};
use tg3_model::{Chip, ConfigSpace, ModelConfig, Tg3Model};

fn on(chip: Chip, phy: Option<u32>) -> ModelConfig {
    ModelConfig {
        ext_phy: phy,
        ..model(chip)
    }
}

/// A controller probed on `cfg`: the PHY driver's `config_init` has run
/// (`tg3_phy_init()`); `tg3_phy_reset()` at open resets the PHY again,
/// as Linux's does.
fn probed(cfg: ModelConfig) -> (S, Ctrl) {
    let sim = Sim::new(Tg3Model::new(cfg), DMA_BASE);
    let mut ctrl = world_with(&sim, config_for(&sim));
    bring_up(&sim, &mut ctrl);
    (sim, ctrl)
}

/// The link as last set up.
fn link_of(l: &Live) -> (bool, Option<Speed>, Option<Duplex>) {
    let k = l.ctrl.link();
    (k.up, k.speed, k.duplex)
}

#[test]
fn a_5785_with_a_bcm50610m_links_at_gigabit_over_rgmii() {
    let mut l = live(on(Chip::Bcm5785, None));
    let ext = *l.ctrl.ext_phy().expect("phylib PHY");
    assert_eq!(ext.driver, Driver::Bcm50610M);
    assert_eq!(ext.attach.interface, Interface::Rgmii);
    assert!(ext.gigabit);
    assert_eq!(link_of(&l), (true, Some(Speed::M1000), Some(Duplex::Full)));
    // A 5785 without a PCIe capability is PCI Express to the driver.
    assert!(l.ctrl.detected().bus.pcie);
    // tg3_mdio_config_5785(): the BCM50610 LED modes and in-band status
    // (the straps leave it on), the RGMII clock timeouts.
    let (cfg2, cfg1) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::MAC_PHYCFG2.offset),
            m.reg(regs::MAC_PHYCFG1.offset),
        )
    });
    assert_eq!(
        cfg2,
        phycfg::CFG2_50610_LED_MODES
            | phycfg::CFG2_EMODE_MASK_MASK
            | phycfg::CFG2_FMODE_MASK_MASK
            | phycfg::CFG2_GMODE_MASK_MASK
            | phycfg::CFG2_ACT_MASK_MASK
            | phycfg::CFG2_QUAL_MASK_MASK
            | phycfg::CFG2_INBAND_ENABLE
    );
    assert_ne!(cfg1 & phycfg::CFG1_RGMII_INT, 0);
    // bcm54xx_config_init(): RGMII mode cleared, auto power-down on, the
    // 125 MHz clock off (RX_REFCLK_UNUSED), the interop fix, jumbo.
    let (sim, _c) = probed(on(Chip::Bcm5785, None));
    sim.with_device(|m, _| {
        assert_eq!(m.phy_shadow(usize::from(preg::SHD_RGMII_MODE)), 0);
        assert_ne!(
            m.phy_shadow(usize::from(preg::SHD_APD)) & preg::SHD_APD_EN,
            0
        );
        assert_ne!(
            m.phy_shadow(usize::from(preg::SHD_SCR3)) & preg::SHD_SCR3_TRDDAPD,
            0
        );
        assert_eq!(
            m.phy_dsp(preg::EXP_EXP08),
            preg::EXP_EXP08_RJCT_2MHZ,
            "interop fix"
        );
        assert_ne!(m.phy_reg(preg::BCM54XX_ECR) & preg::BCM54XX_ECR_FIFOE, 0);
    });
    // tg3_adjust_link(): GMII, full duplex, the link attention enabled.
    let (mode, mistat) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::MAC_MODE.offset),
            m.reg(regs::MAC_MI_STAT.offset),
        )
    });
    assert_eq!(mode & mac_mode::PORT_MODE_MASK, mac_mode::PORT_MODE_GMII);
    assert_eq!(mode & mac_mode::HALF_DUPLEX, 0);
    assert_eq!(mistat, mi::STAT_LNKSTAT_ATTN_ENAB);
    // A frame each way.
    let f = test_frame(300);
    let mut b = l.sim.alloc(f.len(), 64);
    b.write_bytes(0, &f);
    b.sync_for_device(0, f.len());
    l.tx.transmit(
        &l.sim,
        core::iter::once(Segment::new(b.bus_addr(), f.len() as u32)),
        TxOpts::default(),
    )
    .expect("transmit");
    assert_eq!(l.sim.with_device(|m, _| m.take_transmitted()).len(), 1);
    let g = udp_frame(64);
    let r = l.inject(&g).expect("received");
    assert_eq!(l.rx_bytes(&r), g);
}

#[test]
fn a_5785f_with_a_bcmac131_fet_links_at_100_over_mii() {
    let cfg = on(Chip::Bcm5785, Some(id::BCMAC131 | 2));
    let (sim, _c) = probed(cfg.clone());
    sim.with_device(|m, _| {
        // brcm_fet_config_init(): LED mode 1, auto MDI-X, auto power-down,
        // the shadow bank closed again.
        assert_eq!(
            m.phy_fet_shadow(preg::FET_SHDW_AUXMODE4) & preg::FET_SHDW_AM4_LED_MASK,
            preg::FET_SHDW_AM4_LED_MODE1
        );
        assert_ne!(
            m.phy_fet_shadow(preg::FET_SHDW_MISCCTRL) & preg::FET_SHDW_MC_FAME,
            0
        );
        assert_ne!(
            m.phy_fet_shadow(preg::FET_SHDW_AUXSTAT2) & preg::FET_SHDW_AS2_APDE,
            0
        );
        assert_eq!(m.phy_reg(preg::FET_BRCMTEST) & preg::FET_BT_SRE, 0);
    });
    let l = live(cfg);
    let ext = *l.ctrl.ext_phy().unwrap();
    assert_eq!(ext.driver, Driver::BcmAc131);
    assert!(!ext.gigabit);
    let phy = *l.ctrl.phy().unwrap();
    // tg3_mdio_init() marks it a FET, so the board is 10/100.
    assert!(phy.flags.contains(PhyFlags::IS_FET));
    assert!(phy.flags.contains(PhyFlags::TEN_100_ONLY));
    assert_eq!(link_of(&l), (true, Some(Speed::M100), Some(Duplex::Full)));
    l.sim.with_device(|m, _| {
        // MII: the LED modes alone, no in-band status.
        assert_eq!(
            m.reg(regs::MAC_PHYCFG2.offset),
            phycfg::CFG2_AC131_LED_MODES
        );
        assert_eq!(m.reg(regs::MAC_PHYCFG1.offset) & phycfg::CFG1_RGMII_INT, 0);
        assert_eq!(
            m.reg(regs::MAC_MODE.offset) & mac_mode::PORT_MODE_MASK,
            mac_mode::PORT_MODE_MII
        );
    });
}

#[test]
fn realtek_phys_take_their_drivers_quirks() {
    // RTL8211C: its own driver forces master mode; tg3 names no LED modes
    // for that driver.
    let (sim, _c) = probed(on(Chip::Bcm5785, Some(id::RTL8211C)));
    let c1000 = sim.with_device(|m, _| m.phy_reg(MII_CTRL1000));
    let l = live(on(Chip::Bcm5785, Some(id::RTL8211C)));
    assert_eq!(l.ctrl.ext_phy().unwrap().driver, Driver::Rtl8211C);
    assert_eq!(link_of(&l), (true, Some(Speed::M1000), Some(Duplex::Full)));
    assert_eq!(
        c1000 & (CTL1000_AS_MASTER | CTL1000_ENABLE_MASTER),
        CTL1000_AS_MASTER | CTL1000_ENABLE_MASTER
    );
    assert_eq!(l.sim.with_device(|m, _| m.reg(regs::MAC_PHYCFG2.offset)), 0);
    // The RTL8211 driver's id is tg3's PHY_ID_RTL8211C: RGMII and its LEDs.
    let l = live(on(Chip::Bcm5785, Some(id::RTL8211)));
    assert_eq!(l.ctrl.ext_phy().unwrap().driver, Driver::Rtl8211);
    assert_eq!(l.ctrl.ext_phy().unwrap().attach.interface, Interface::Rgmii);
    assert!(l.ctrl.link().up);
    assert_eq!(
        l.sim.with_device(|m, _| m.reg(regs::MAC_PHYCFG2.offset)) & phycfg::CFG2_RTL8211C_LED_MODES,
        phycfg::CFG2_RTL8211C_LED_MODES
    );
}

#[test]
fn the_57780_drives_its_bcm57780_through_phylib() {
    let l = live(on(Chip::Bcm57780, None));
    let ext = *l.ctrl.ext_phy().unwrap();
    assert_eq!(ext.driver, Driver::Bcm57780);
    assert_eq!(ext.attach.interface, Interface::Gmii);
    assert_eq!(link_of(&l), (true, Some(Speed::M1000), Some(Duplex::Full)));
    l.sim.with_device(|m, _| {
        // bcm54xx_phydsp_config(): the oscillator bit.
        assert_ne!(m.phy_dsp(preg::EXP_EXP75) & preg::EXP_EXP75_CM_OSC, 0);
        // The 57780's PCIe fix-ups at reset.
        assert_ne!(
            m.reg(regs::TG3_PCIE_LNKCTL.offset) & regs::pcie::LNKCTL_L1_PLL_PD_DIS,
            0
        );
        assert_eq!(
            m.reg(regs::TG3_PCIE_EIDLE_DELAY.offset) & regs::pcie::EIDLE_DELAY_MASK,
            regs::pcie::EIDLE_DELAY_13_CLKS
        );
        // No MAC_PHYCFG writes on a 57780.
        assert_eq!(m.reg(regs::MAC_PHYCFG2.offset), 0);
    });
}

#[test]
fn link_loss_and_return_are_found_by_the_timer() {
    let mut l = live(on(Chip::Bcm5785, None));
    let pci = ConfigSpace(&l.sim);
    l.sim.with_device(|m, cx| m.set_link(cx, false));
    assert_eq!(
        l.sim.run(l.ctrl.poll_link(&l.sim, &pci)),
        Ok(LinkEvent::Down)
    );
    assert_eq!(
        l.sim.with_device(|m, _| m.reg(regs::MAC_MODE.offset)) & mac_mode::PORT_MODE_MASK,
        mac_mode::PORT_MODE_GMII
    );
    l.sim.with_device(|m, cx| m.set_link(cx, true));
    assert_eq!(l.wait_link(), Ok(true));
    assert_eq!(l.ctrl.link().speed, Some(Speed::M1000));
    // Nothing changed: no event, no MAC writes.
    let pci = ConfigSpace(&l.sim);
    assert_eq!(
        l.sim.run(l.ctrl.poll_link(&l.sim, &pci)),
        Ok(LinkEvent::NoChange)
    );
}

#[test]
fn a_forced_100_mb_link_is_written_to_bmcr() {
    let l = live_with(
        on(Chip::Bcm5785, None),
        |c| {
            c.link.autoneg = false;
            c.link.speed = Speed::M100;
            c.link.duplex = Duplex::Full;
        },
        None,
    );
    assert_eq!(link_of(&l), (true, Some(Speed::M100), Some(Duplex::Full)));
    let bmcr = l.sim.with_device(|m, _| m.phy_reg(MII_BMCR));
    assert_eq!(bmcr & eth::mii::BMCR_ANENABLE, 0);
    assert_ne!(bmcr & eth::mii::BMCR_SPEED100, 0);
    assert_eq!(
        l.sim.with_device(|m, _| m.reg(regs::MAC_MODE.offset)) & mac_mode::PORT_MODE_MASK,
        mac_mode::PORT_MODE_MII
    );
}

#[test]
fn recovery_restarts_the_phy() {
    let mut l = live(on(Chip::Bcm57780, None));
    l.rx.reset();
    l.rx.fill(l.bufs.iter().map(DmaBuffer::bus_addr));
    let pci = ConfigSpace(&l.sim);
    l.sim
        .run(
            l.ctrl
                .recover(&l.sim, &pci, &mut l.sb, &mut l.tx, &mut l.rx),
        )
        .expect("recover");
    assert_eq!(l.wait_link(), Ok(true));
}

#[test]
fn the_5785_straps_select_the_rgmii_in_band_status() {
    let cfg4 = sram::cfg::CFG_4_RGMII_EXT_IBND_RX_EN | sram::cfg::CFG_4_RGMII_EXT_IBND_TX_EN;
    let l = live(ModelConfig {
        cfg4,
        ..on(Chip::Bcm5785, None)
    });
    assert!(l.ctrl.detected().rgmii.ext_ibnd_rx);
    let (cfg1, ext) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::MAC_PHYCFG1.offset),
            m.reg(regs::MAC_EXT_RGMII_MODE.offset),
        )
    });
    assert_ne!(cfg1 & phycfg::CFG1_RGMII_EXT_RX_DEC, 0);
    assert_ne!(cfg1 & phycfg::CFG1_RGMII_SND_STAT_EN, 0);
    assert_eq!(ext & 0x0f07, 0x0f07);
    // In-band status off: none of it.
    let l = live(ModelConfig {
        cfg4: sram::cfg::CFG_4_RGMII_INBAND_DISABLE | cfg4,
        ..on(Chip::Bcm5785, None)
    });
    let (cfg2, ext) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::MAC_PHYCFG2.offset),
            m.reg(regs::MAC_EXT_RGMII_MODE.offset),
        )
    });
    assert_eq!(cfg2, phycfg::CFG2_50610_LED_MODES);
    assert_eq!(ext, 0);
}

#[test]
fn no_phy_on_the_bus_fails_probe() {
    let sim = Sim::new(
        Tg3Model::new(on(Chip::Bcm5785, Some(0xffff_ffff))),
        DMA_BASE,
    );
    let mut ctrl = world_with(&sim, config_for(&sim));
    let pci = ConfigSpace(&sim);
    ctrl.init_pci(&pci).unwrap();
    assert_eq!(
        sim.run(ctrl.probe(&sim, &pci)),
        Err(Error::Unsupported(Unsupported::NoPhy))
    );
}
