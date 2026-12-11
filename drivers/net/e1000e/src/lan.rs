//! 82571/82572/82573/82574/82583 specifics (Linux `82571.c`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`reset_hw`] | `e1000_reset_hw_82571()` |
//! | [`init_hw`] | `e1000_init_hw_82571()` |
//! | [`initialize_hw_bits`] | `e1000_initialize_hw_bits_82571()` |
//! | [`setup_link`] | `e1000_setup_link_82571()` + `e1000e_setup_link_generic()` |
//! | [`setup_copper_link`] | `e1000_setup_copper_link_82571()` |
//! | [`setup_fiber_serdes_link`] | `e1000_setup_fiber_serdes_link_82571()` |
//! | [`check_serdes_link`] | `e1000_check_for_serdes_link_82571()` |
//! | [`wait_cfg_done`] | `e1000_get_cfg_done_82571()` |
//! | [`get_phy_id`] | `e1000_get_phy_id_82571()` + the id check in `e1000_init_phy_params_82571()` |
//! | [`clear_smbi_on_init`] | the `SWSM2`/`SWSM` dance in `e1000_init_mac_params_82571()` |
//! | [`set_d0_lplu_igp`] / [`set_d0_lplu_poemb`] / [`set_d3_lplu_state_82574`] | the LPLU setters |
//! | [`check_phy_hang`] | `e1000_check_phy_82574()` |
//! | [`clear_vfta_keeping_mng`] | `e1000_clear_vfta_82571()` |
//! | [`led_on_inverted`] | `e1000_led_on_82574()` |
//! | [`check_mng_mode_fwsm`] | `e1000e_check_mng_mode_generic()` on 82573's `FWSM` |

use hw::{Diag, Mmio, Sleep, log};

use crate::chip::{AfterAutoRead, Chip, PhyIdRead, SmbiInit};
use crate::ctx::Hw;
use crate::error::{Error, Fault, Wait};
use crate::mac::{FcMode, Mac, SerdesLinkState};
use crate::nvm::{Nvm, NvmKind};
use crate::phy::{CfgDone, Phy, adv, id as phy_id, mii, reg as pr};
use crate::quirks::{MacType, MediaType, PhyType};
use crate::regs::{
    self, CTRL, CTRL_EXT, Ctrl, CtrlExt, EECD, EEMNGCTL, Eecd, FWSM, Fwsm, GCR, GCR2, ICR, IMC,
    Icr, LEDCTL, PBA_ECC, PHY_CTRL, PhyCtrl, RCTL, RFCTL, RXCW, Rctl, Rfctl, Rxcw, SCTL, STATUS,
    SWSM, SWSM2, Status, Swsm, TCTL, TXCW, Tctl, Txcw, led, nvm_word, tarc, txdctl, vfta,
};
use crate::sem::{Semaphore, acquire_mdio_ownership, release_mdio_ownership};

/// `E1000_SCTL_DISABLE_SERDES_LOOPBACK`.
pub const SCTL_DISABLE_SERDES_LOOPBACK: u32 = 0x0400;
/// `SPEED_MODE_BIT` in `TARC(0)` (`e1000_configure_tx()`).
pub const TARC0_SPEED_MODE_BIT: u32 = 1 << 21;

/// The `SWSM2`/`SWSM` clearing in `e1000_init_mac_params_82571()`: make
/// sure the inter-port `SMBI` lock is clear before the first NVM or PHY
/// access. On 82571/82572 only the first interface on a card does this
/// (guarded by `SWSM2.LOCK`); single-port parts always do.
pub fn clear_smbi_on_init<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, mac: MacType) {
    let force_clear = match Chip::of(mac).smbi_init {
        SmbiInit::None => false,
        SmbiInit::SharedLock => {
            let swsm2 = hw.read(SWSM2);
            if swsm2 & regs::SWSM2_LOCK == 0 {
                hw.write(SWSM2, swsm2 | regs::SWSM2_LOCK);
                true
            } else {
                false
            }
        }
        SmbiInit::Always => true,
    };
    if force_clear {
        let swsm = hw.read(SWSM);
        if swsm.is_set(Swsm::SMBI) {
            log!(hw.hal, Debug, "please update your 82571 Bootagent");
        }
        hw.write(SWSM, swsm.without(Swsm::SMBI));
    }
}

/// `e1000_get_phy_id_82571()` plus the "Verify phy id" switch of
/// `e1000_init_phy_params_82571()`. 82571/82572 take the IGP id on faith
/// ("firmware may still be configuring the PHY"); the others read it.
pub async fn get_phy_id<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    match Chip::of(phy.mac()).phy_id {
        PhyIdRead::AssumeIgp => {
            phy.id = phy_id::IGP01E1000_I;
        }
        PhyIdRead::Generic => {
            phy.get_id(hw, sem).await?;
        }
        PhyIdRead::Bm => {
            let hi = phy.read(hw, sem, mii::PHYSID1).await?;
            hw.sleep(hw.t.phy_id_gap).await;
            let lo = phy.read(hw, sem, mii::PHYSID2).await?;
            phy.id = (u32::from(hi) << 16) | u32::from(lo);
            phy.revision = u32::from(lo) & !phy_id::REVISION_MASK;
        }
    }
    let expected = Chip::of(phy.mac()).phy_id_expected;
    if phy.id != expected {
        return Err(Error::Device(Fault::UnknownPhy { id: phy.id }));
    }
    Ok(())
}

/// `e1000_get_cfg_done_82571()`: poll `EEMNGCTL` for the port's config
/// done bit.
pub async fn wait_cfg_done<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    port_b: bool,
) -> Result<(), Error> {
    let bit = if port_b {
        nvm_word::CFG_DONE_PORT_1
    } else {
        nvm_word::CFG_DONE_PORT_0
    };
    let t = hw.t;
    hw::wait::until(hw.hal, Wait::PhyCfgDone, t.phy_cfg_done, || {
        (hw.read(EEMNGCTL) & bit != 0).then_some(())
    })
    .await
    .map_err(Error::from)
}

/// `e1000_reset_hw_82571()`: master disable, mask interrupts, stop Tx/Rx,
/// take MDIO ownership (82573-class), global reset, release, `EE_RST` on
/// flash parts, wait for auto-read, family settle, clear interrupts, and
/// install any alternate MAC address (82571). Returns the alternate MAC
/// address installed, if any.
pub async fn reset_hw<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    nvm: &Nvm,
    sem: &mut Semaphore,
) -> Result<Option<[u8; 6]>, Error> {
    let t = hw.t;
    // Prevent the PCI-E bus from sticking if there is no TLP connection on
    // the last TLP read/write transaction when MAC is reset.
    if Mac::disable_pcie_master(hw).await.is_err() {
        log!(hw.hal, Debug, "PCI-E master disable polling has failed");
    }
    hw.write(IMC, Icr::ALL);
    hw.write(RCTL, Rctl(0));
    hw.modify(TCTL, |t| t.without(Tctl::EN));
    hw.flush();
    hw.sleep(t.after_tx_rx_disable).await;

    // Must acquire the MDIO ownership before MAC reset. Ownership defaults
    // to firmware after a reset.
    let chip = Chip::of(mac.mac_type);
    let owned = if chip.mdio_owned_reset {
        acquire_mdio_ownership(hw).await.is_ok()
    } else {
        false
    };
    let ctrl = hw.read(CTRL);
    log!(hw.hal, Debug, "issuing a global reset to MAC");
    hw.write(CTRL, ctrl.with(Ctrl::RST, 1));
    // Must release MDIO ownership and mutex after MAC reset.
    if owned {
        release_mdio_ownership(hw);
    }
    if nvm.kind == NvmKind::FlashHw {
        hw.sleep(t.before_ee_rst).await;
        hw.modify(CTRL_EXT, |c| c.with(CtrlExt::EE_RST, 1));
        hw.flush();
    }
    // We don't want to continue accessing MAC registers.
    Mac::get_auto_rd_done(hw).await?;

    // Phy configuration from NVM just starts after EECD_AUTO_RD is set.
    match chip.after_auto_read {
        AfterAutoRead::ClearGrant => {
            // REQ and GNT bits need to be cleared when using AUTO_RD to access the EEPROM.
            hw.modify(EECD, |e| e.without(Eecd::REQ).without(Eecd::GNT));
        }
        AfterAutoRead::Settle => hw.sleep(t.after_mac_reset_82573).await,
    }
    // Clear any pending interrupt events.
    hw.write(IMC, Icr::ALL);
    let _ = hw.read(ICR);

    let mut alt = None;
    if chip.laa_copy {
        // Install any alternate MAC address into RAR0
        alt = nvm.check_alt_mac_addr(hw, sem, mac.port_b).await?;
        if let Some(a) = alt {
            Mac::rar_set(hw.regs, &a, 0);
        }
        // e1000e_set_laa_state_82571(hw, true): hold a copy of the LAA in
        // RAR[14] so a reset of the other port cannot drop our traffic.
        Mac::rar_set(hw.regs, &mac.addr, usize::from(mac.rar_entry_count) - 1);
    }
    if mac.media == MediaType::InternalSerdes {
        mac.serdes_link_state = SerdesLinkState::Down;
    }
    Ok(alt)
}

/// `e1000_initialize_hw_bits_82571()`.
pub fn initialize_hw_bits<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, mac: MacType) {
    // Transmit Descriptor Control 0 and 1: bit 22 (COUNT_DESC)
    hw.modify(txdctl(0), |r| r.with(regs::Txdctl::COUNT_DESC, 1));
    hw.modify(txdctl(1), |r| r.with(regs::Txdctl::COUNT_DESC, 1));
    // Transmit Arbitration Control 0
    let chip = Chip::of(mac);
    let reg = (hw.read(tarc(0)) & !(0xF << 27)) | chip.tarc0_init;
    hw.write(tarc(0), reg);
    // Transmit Arbitration Control 1
    if chip.tarc1_errata {
        let mut reg = hw.read(tarc(1));
        reg &= !((1 << 29) | (1 << 30));
        reg |= (1 << 22) | (1 << 24) | (1 << 25) | (1 << 26);
        if hw.read(TCTL).is_set(Tctl::MULR) {
            reg &= !(1 << 28);
        } else {
            reg |= 1 << 28;
        }
        hw.write(tarc(1), reg);
    }
    // Device Control / Extended Device Control on 82573-class parts
    if chip.ctrl_bits_82573 {
        hw.modify(CTRL, |c| c.without(Ctrl::BIT29));
        hw.modify(CTRL_EXT, |c| (c.0 & !(1 << 23) | (1 << 22)).into());
    }
    if chip.laa_copy {
        // (the 82571 alone, like the LAA copy)
        hw.modify(PBA_ECC, |r| r | regs::PBA_ECC_CORR_EN);
    }
    // Workaround for hardware errata. Ensure that DMA Dynamic Clock gating
    // is disabled on 82571 and 82572
    if chip.no_dma_dyn_clk {
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::DMA_DYN_CLK_EN));
    }
    // Disable IPv6 extension header parsing because some malformed IPv6
    // headers can hang the Rx.
    if chip.no_ipv6_ext {
        hw.modify(RFCTL, |r| {
            r.with(Rfctl::IPV6_EX_DIS, 1)
                .with(Rfctl::NEW_IPV6_EXT_DIS, 1)
        });
    }
    // PCI-Ex Control Registers
    if chip.gcr_errata {
        hw.modify(GCR, |g| g | (1 << 22));
        // Workaround for hardware errata: unreliable PCIe completions with ASPM.
        hw.modify(GCR2, |g| g | regs::GCR2_ERRATA_BIT);
    }
}

/// `e1000_clear_vfta_82571()`: zero the VLAN filter table except the
/// manageability VLAN bit on 82573-class parts.
pub fn clear_vfta_keeping_mng<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: MacType,
    mng_vlan_id: u16,
) {
    let (vfta_offset, vfta_bit) = if Chip::of(mac).keep_mng_vlan && mng_vlan_id != 0 {
        (
            usize::from((mng_vlan_id >> 5) & 0x7F),
            1u32 << (mng_vlan_id & 0x1F),
        )
    } else {
        (0, 0)
    };
    for offset in 0..regs::VLAN_FILTER_TBL_SIZE {
        let v = if offset == vfta_offset { vfta_bit } else { 0 };
        hw.write(vfta(offset), v);
        hw.flush();
    }
}

/// `e1000_init_hw_82571()`: hardware bits, LEDs, VFTA, receive addresses,
/// MTA, link, Tx write-back policy, GCR, statistics. `laa_present`
/// reserves `RAR[14]` (`e1000e_get_laa_state_82571()`).
pub async fn init_hw<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    laa_present: bool,
    mng_vlan_id: u16,
) -> Result<(), Error> {
    initialize_hw_bits(hw, mac.mac_type);
    // Initialize identification LED (an error is not fatal)
    if let Err(e) = mac.id_led_init(hw, nvm, sem).await {
        log!(hw.hal, Debug, "error initializing identification LED: {e}");
    }
    clear_vfta_keeping_mng(hw, mac.mac_type, mng_vlan_id);
    let mut rar_count = usize::from(mac.rar_entry_count);
    if laa_present && Chip::of(mac.mac_type).laa_copy {
        rar_count -= 1;
    }
    mac.init_rx_addrs(hw.regs, rar_count);
    mac.clear_mta(hw.regs);
    let link = setup_link(hw, mac, phy, nvm, sem).await;
    // Set the transmit descriptor write-back policy
    let wb = |r: regs::Txdctl| {
        regs::Txdctl(
            (r.0 & !regs::Txdctl(0).with(regs::Txdctl::WTHRESH, 0x3F).0)
                | regs::TXDCTL_FULL_TX_DESC_WB
                | regs::Txdctl(0).with(regs::Txdctl::COUNT_DESC, 1).0,
        )
    };
    hw.modify(txdctl(0), wb);
    // ...for both queues.
    if Chip::of(mac.mac_type).l1_without_l0s {
        // e1000e_enable_tx_pkt_filtering(hw) on the 82573: manageability; a gap here.
        mac.tx_pkt_filtering = false;
        hw.modify(GCR, |g| g | regs::GCR_L1_ACT_WITHOUT_L0S_RX);
    } else {
        hw.modify(txdctl(1), wb);
    }
    // Clear all of the statistics registers (clear on read). It is important
    // that we do this after we have tried to establish link because the
    // symbol error count will increment wildly if there is no link.
    mac.clear_hw_cntrs(hw);
    link
}

/// `e1000_setup_link_82571()`: 82573-class parts have no NVM flow control
/// word and default to full; then the generic sequence with the 82571
/// physical interface.
pub async fn setup_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if Chip::of(mac.mac_type).fc_default_full && mac.fc.requested_mode.is_none() {
        mac.fc.requested_mode = Some(FcMode::Full);
    }
    mac.setup_link_generic(hw, phy, nvm, sem, async |mac, hw, phy, sem| {
        match mac.media {
            MediaType::Copper => setup_copper_link(hw, mac, phy, sem).await.map(|_| ()),
            _ => setup_fiber_serdes_link(hw, mac).await,
        }
    })
    .await
}

/// `e1000_setup_copper_link_82571()`: `CTRL.SLU`, clear forced bits, the
/// PHY-type-specific setup, then the generic copper link. Returns whether
/// link came up during setup.
pub async fn setup_copper_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<bool, Error> {
    hw.modify(CTRL, |c| {
        c.with(Ctrl::SLU, 1)
            .without(Ctrl::FRCSPD)
            .without(Ctrl::FRCDPX)
    });
    match phy.kind {
        PhyType::M88 | PhyType::Bm => phy.copper_link_setup_m88(hw, sem).await?,
        PhyType::Igp2 => {
            // e1000e_copper_link_setup_igp(): reset, settle, LPLU off, then config.
            phy.hw_reset_generic(hw, sem, CfgDone::Eemngctl, mac.port_b)
                .await?;
            hw.sleep(hw.t.after_igp_phy_reset).await;
            set_d0_lplu_igp(hw, phy, sem, false).await?;
            phy.copper_link_setup_igp(hw, sem, mac.autoneg).await?;
        }
        _ => return Err(Error::Device(Fault::UnknownPhy { id: phy.id })),
    }
    mac.setup_copper_link(hw, phy, sem).await
}

/// `e1000_setup_fiber_serdes_link_82571()`: take 82571/82572 out of SerDes
/// loopback, then the generic fiber/serdes setup.
pub async fn setup_fiber_serdes_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
) -> Result<(), Error> {
    if Chip::of(mac.mac_type).serdes_loopback_off {
        // If SerDes loopback mode is entered, there is no form of reset to
        // take the adapter out of that mode.
        hw.write(SCTL, SCTL_DISABLE_SERDES_LOOPBACK);
    }
    mac.setup_fiber_serdes_link(hw).await
}

/// `e1000_check_for_serdes_link_82571()`: the four-state SerDes link
/// machine (down, autoneg in progress, autoneg complete, forced up).
/// Returns `serdes_has_link`.
pub async fn check_serdes_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
) -> Result<bool, Error> {
    let ctrl = hw.read(CTRL);
    let status = hw.read(STATUS);
    let _ = hw.read(RXCW);
    // SYNCH bit and IV bit are sticky
    hw.sleep(hw.t.rxcw_sticky).await;
    let rxcw = hw.read(RXCW);
    if rxcw.is_set(Rxcw::SYNCH) && !rxcw.is_set(Rxcw::IV) {
        // Receiver is synchronized with no invalid bits.
        match mac.serdes_link_state {
            SerdesLinkState::AutonegComplete => {
                if status.is_set(Status::LU) {
                    mac.serdes_has_link = true;
                } else {
                    // We have lost link, retry autoneg before reporting link failure
                    mac.serdes_link_state = SerdesLinkState::AutonegProgress;
                    mac.serdes_has_link = false;
                    log!(hw.hal, Debug, "AN_UP     -> AN_PROG");
                }
            }
            SerdesLinkState::ForcedUp => {
                if rxcw.is_set(Rxcw::C) {
                    // Enable autoneg, and unforce link up
                    hw.write(TXCW, mac.txcw);
                    hw.write(CTRL, ctrl.without(Ctrl::SLU));
                    mac.serdes_link_state = SerdesLinkState::AutonegProgress;
                    mac.serdes_has_link = false;
                    log!(hw.hal, Debug, "FORCED_UP -> AN_PROG");
                } else {
                    mac.serdes_has_link = true;
                }
            }
            SerdesLinkState::AutonegProgress => {
                if rxcw.is_set(Rxcw::C) {
                    // We received /C/ ordered sets: trust the Link Up bit.
                    if status.is_set(Status::LU) {
                        mac.serdes_link_state = SerdesLinkState::AutonegComplete;
                        mac.serdes_has_link = true;
                        log!(hw.hal, Debug, "AN_PROG   -> AN_UP");
                    } else {
                        mac.serdes_link_state = SerdesLinkState::Down;
                        log!(hw.hal, Debug, "AN_PROG   -> DOWN");
                    }
                } else {
                    // The link partner did not autoneg. Force link up and
                    // full duplex, and change state to forced.
                    hw.write(TXCW, mac.txcw.without(Txcw::ANE));
                    hw.write(CTRL, ctrl.with(Ctrl::SLU, 1).with(Ctrl::FD, 1));
                    // Configure Flow Control after link up (serdes path:
                    // autoneg "failed" so the MAC is forced).
                    let saved = mac.autoneg_failed;
                    mac.autoneg_failed = true;
                    let r = mac.force_mac_fc(hw);
                    mac.autoneg_failed = saved;
                    r?;
                    mac.serdes_link_state = SerdesLinkState::ForcedUp;
                    mac.serdes_has_link = true;
                    log!(hw.hal, Debug, "AN_PROG   -> FORCED_UP");
                }
            }
            SerdesLinkState::Down => {
                // The link was down but the receiver has now gained valid sync.
                hw.write(TXCW, mac.txcw);
                hw.write(CTRL, ctrl.without(Ctrl::SLU));
                mac.serdes_link_state = SerdesLinkState::AutonegProgress;
                mac.serdes_has_link = false;
                log!(hw.hal, Debug, "DOWN      -> AN_PROG");
            }
        }
    } else if !rxcw.is_set(Rxcw::SYNCH) {
        mac.serdes_has_link = false;
        mac.serdes_link_state = SerdesLinkState::Down;
        log!(hw.hal, Debug, "ANYSTATE  -> DOWN");
    } else {
        // Check several times, if SYNCH bit and CONFIG bit both are
        // consistently 1 then simply ignore the IV bit and restart Autoneg
        let mut i = 0;
        while i < hw.retries.serdes_an {
            hw.sleep(hw.t.rxcw_sticky).await;
            let rxcw = hw.read(RXCW);
            if rxcw.is_set(Rxcw::SYNCH) && rxcw.is_set(Rxcw::C) {
                i += 1;
                continue;
            }
            if rxcw.is_set(Rxcw::IV) {
                mac.serdes_has_link = false;
                mac.serdes_link_state = SerdesLinkState::Down;
                log!(hw.hal, Debug, "ANYSTATE  -> DOWN");
                break;
            }
            i += 1;
        }
        if i == hw.retries.serdes_an && mac.serdes_link_state != SerdesLinkState::Down {
            hw.modify(TXCW, |t| t.with(Txcw::ANE, 1));
            mac.serdes_link_state = SerdesLinkState::AutonegProgress;
            mac.serdes_has_link = false;
            log!(hw.hal, Debug, "ANYSTATE  -> AN_PROG");
        }
    }
    Ok(mac.serdes_has_link)
}

/// `e1000_set_d0_lplu_state_82571()`: IGP power management register and
/// SmartSpeed (mutually exclusive with LPLU).
pub async fn set_d0_lplu_igp<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    active: bool,
) -> Result<(), Error> {
    use crate::phy::SmartSpeed;
    if active {
        phy.modify(hw, sem, pr::IGP02E1000_PHY_POWER_MGMT, |v| {
            v | pr::IGP02E1000_PM_D0_LPLU
        })
        .await?;
        // When LPLU is enabled, we should disable SmartSpeed
        phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
            v & !pr::IGP01E1000_PSCFR_SMART_SPEED
        })
        .await
    } else {
        phy.modify(hw, sem, pr::IGP02E1000_PHY_POWER_MGMT, |v| {
            v & !pr::IGP02E1000_PM_D0_LPLU
        })
        .await?;
        match phy.smart_speed {
            SmartSpeed::On => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v | pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Off => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v & !pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Default => Ok(()),
        }
    }
}

/// `e1000_set_d0_lplu_state_82574()`: `POEMB.D0A_LPLU`.
pub fn set_d0_lplu_poemb<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, active: bool) {
    hw.modify(PHY_CTRL, |p| p.with(PhyCtrl::D0A_LPLU, u32::from(active)));
}

/// `e1000_set_d3_lplu_state_82574()`: `POEMB.NOND0A_LPLU`, only when the
/// advertisement is one of the standard sets.
pub fn set_d3_lplu_state_82574<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    active: bool,
    advertised: u16,
) {
    if !active {
        hw.modify(PHY_CTRL, |p| p.without(PhyCtrl::NOND0A_LPLU));
    } else if matches!(
        advertised,
        adv::ALL_SPEED_DUPLEX | adv::ALL_NOT_GIG | adv::ALL_10_SPEED
    ) {
        hw.modify(PHY_CTRL, |p| p.with(PhyCtrl::NOND0A_LPLU, 1));
    }
}

/// `e1000e_set_d3_lplu_state()` (IGP-class, 82571/82572).
pub async fn set_d3_lplu_state<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
    active: bool,
) -> Result<(), Error> {
    use crate::phy::SmartSpeed;
    if !active {
        phy.modify(hw, sem, pr::IGP02E1000_PHY_POWER_MGMT, |v| {
            v & !pr::IGP02E1000_PM_D3_LPLU
        })
        .await?;
        match phy.smart_speed {
            SmartSpeed::On => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v | pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Off => {
                phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
                    v & !pr::IGP01E1000_PSCFR_SMART_SPEED
                })
                .await
            }
            SmartSpeed::Default => Ok(()),
        }
    } else if matches!(
        phy.autoneg_advertised,
        adv::ALL_SPEED_DUPLEX | adv::ALL_NOT_GIG | adv::ALL_10_SPEED
    ) {
        phy.modify(hw, sem, pr::IGP02E1000_PHY_POWER_MGMT, |v| {
            v | pr::IGP02E1000_PM_D3_LPLU
        })
        .await?;
        phy.modify(hw, sem, pr::IGP01E1000_PHY_PORT_CONFIG, |v| {
            v & !pr::IGP01E1000_PSCFR_SMART_SPEED
        })
        .await
    } else {
        Ok(())
    }
}

/// `e1000_check_phy_82574()`: "Read PHY Receive Error counter first, if its
/// is max - all F's then read the Base1000T status register. If both are
/// max then PHY is hung." A read failure counts as not hung.
pub async fn check_phy_hang<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> bool {
    let Ok(errors) = phy.read(hw, sem, pr::E1000_RECEIVE_ERROR_COUNTER).await else {
        return false;
    };
    if errors != pr::E1000_RECEIVE_ERROR_MAX {
        return false;
    }
    let Ok(status) = phy.read(hw, sem, pr::E1000_BASE1000T_STATUS).await else {
        return false;
    };
    status & pr::E1000_IDLE_ERROR_COUNT_MASK == pr::E1000_IDLE_ERROR_COUNT_MASK
}

/// `e1000_led_on_82574()`: with no link, turn each "on" LED on through its
/// invert bit.
pub fn led_on_inverted<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, mac: &Mac) {
    let mut ctrl = mac.ledctl_mode2;
    if !hw.read(STATUS).is_set(Status::LU) {
        for i in 0..4 {
            if (mac.ledctl_mode2 >> (i * 8)) & 0xFF == led::LEDCTL_MODE_LED_ON {
                ctrl |= led::LEDCTL_LED0_IVRT << (i * 8);
            }
        }
    }
    hw.write(LEDCTL, ctrl);
}

/// `e1000e_check_mng_mode_generic()` for 82571/82572/82573: `FWSM.MODE ==
/// E1000_MNG_IAMT_MODE`.
pub fn check_mng_mode_fwsm<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> bool {
    hw.read(FWSM).get(Fwsm::MODE) == regs::MNG_IAMT_MODE
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constants() {
        assert_eq!(TARC0_SPEED_MODE_BIT, 0x0020_0000);
        assert_eq!(SCTL_DISABLE_SERDES_LOOPBACK, 0x400);
    }
}
