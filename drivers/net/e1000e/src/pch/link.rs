//! The PCH/ICH reset, init and link sequences (Linux `ich8lan.c`):
//! LTR, copper link checks and their workarounds, MAC reset, hardware
//! init and link setup.

use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Step};
use crate::mac::{Duplex, FcMode, Mac, Speed};
use crate::nvm::Nvm;
use crate::phy::{CfgDone, Phy, PhyReg, mii, reg as pr};
use crate::quirks::{MacType, PhyType};
use crate::regs::{
    self, CRC_OFFSET, CTRL, CTRL_EXT, Ctrl, CtrlExt, FCRTV_PCH, FCTTV, FEXTNVM3, FEXTNVM4,
    FEXTNVM6, FFLT_DBG, FWSM, Fwsm, ICR, IMC, Icr, KABGTXD, LTRV, PBA, PBECCSTS, PBS, PCIEANACFG,
    RCTL, RFCTL, Rctl, Rfctl, STATUS, Status, TCTL, TIPG, Tctl, Tipg, ich, tarc, txdctl,
};
use crate::sem::{Semaphore, acquire_swflag};
use hw::{Diag, Mmio, Sleep, log};

use super::IchState;
use super::filters::{id_led_init_pchlan, rar_set};
use super::phy::{
    gate_hw_phy_config, kmrn_lock_loss_workaround, phy_hw_reset, post_phy_reset, set_d0_lplu_state,
};
use super::power::{
    k1_gig_workaround_hv, k1_workaround_lpt_lp, k1_workaround_lv, reconfigure_k1_params,
    set_eee_pchlan, write_emi_reg_locked,
};

// Link
// ----------------------------------------------------------------------

/// `e1000_platform_pm_pch_lpt()`: program `LTRV` from the Rx buffer size
/// and link speed (clamped to what the platform reported), or "no
/// requirement" when link is down.
pub fn platform_pm_pch_lpt<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    st: &IchState,
    link: bool,
) -> Result<(), Error> {
    let link_bit = u32::from(link);
    let mut reg = (link_bit << (ich::LTRV_REQ_SHIFT + ich::LTRV_NOSNOOP_SHIFT))
        | (link_bit << ich::LTRV_REQ_SHIFT)
        | ich::LTRV_SEND;
    let mut lat_enc: u16 = 0;
    if link {
        if st.max_frame_size == 0 {
            return Err(Error::Invalid(Invalid::MaxFrameSizeUnset));
        }
        let (speed, _) = mac.get_speed_and_duplex(hw);
        let rxa = hw.read(PBA).get(regs::Pba::RXA) * 512;
        let (value, scale) = ltr_encode(rxa, st.max_frame_size, speed.mbps());
        if scale > ich::LTRV_SCALE_MAX {
            return Err(Error::Device(Fault::LtrScale));
        }
        lat_enc = ((scale << ich::LTRV_SCALE_SHIFT) | value) as u16;
        if let Some((max_snoop, max_nosnoop)) = st.ltr_max {
            let max_ltr_enc = max_snoop.max(max_nosnoop);
            if ltr_decode(lat_enc) > ltr_decode(max_ltr_enc) {
                lat_enc = max_ltr_enc;
            }
        }
    }
    // Set Snoop and No-Snoop latencies the same
    reg |= u32::from(lat_enc) | (u32::from(lat_enc) << ich::LTRV_NOSNOOP_SHIFT);
    hw.write(LTRV, reg);
    Ok(())
}

/// The LTR `(value, scale)` encoding of the Rx-buffer drain time
/// (`e1000_platform_pm_pch_lpt()`): `(rxa - max_frame) * (16000 / speed)`
/// ns, scaled by 2^(5*scale) until it fits 10 bits.
#[must_use]
pub const fn ltr_encode(rxa_bytes: u32, max_frame_size: u32, speed_mbps: u32) -> (u32, u32) {
    let mut value: u64 = if rxa_bytes > max_frame_size {
        ((rxa_bytes - max_frame_size) as u64) * ((16000 / speed_mbps) as u64)
    } else {
        0
    };
    let mut scale = 0u32;
    while value > ich::LTRV_VALUE_MASK as u64 {
        scale += 1;
        value = value.div_ceil(1 << 5);
    }
    (value as u32, scale)
}

/// Decode an LTR encoding to nanoseconds (`lat_enc_d`).
#[must_use]
pub const fn ltr_decode(enc: u16) -> u32 {
    let value = (enc as u32) & ich::LTRV_VALUE_MASK;
    let scale = ((enc as u32) & ich::LTRV_SCALE_MASK) >> ich::LTRV_SCALE_SHIFT;
    value * (1u32 << (ich::LTRV_SCALE_FACTOR * scale))
}

/// `e1000_check_for_copper_link_ich8lan()`: the generic copper check with
/// the PCH K1, IPG/Rx-latency, beacon, I218 K1, LTR, EEE and half-duplex
/// preamble workarounds. Returns whether link is up.
pub async fn check_for_copper_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<bool, Error> {
    if !mac.get_link_status {
        return Ok(true);
    }
    mac.get_link_status = false;
    let outcome: Result<bool, Error> = async {
        let link = phy.has_link(hw, sem, 1, core::time::Duration::ZERO).await?;
        let mt = mac.mac_type;
        if mt == MacType::Pchlan {
            k1_gig_workaround_hv(hw, phy, sem, link, st).await?;
        }
        // When connected at 10Mbps half-duplex, some parts are excessively
        // aggressive resulting in many collisions. To avoid this, increase
        // the IPG and reduce Rx latency in the PHY.
        if mt >= MacType::Pch2lan && link {
            let (speed, duplex) = mac.get_speed_and_duplex(hw);
            let (ipgt, emi_val) = if duplex == Duplex::Half && speed == Speed::M10 {
                (0xFF, 0)
            } else if mt >= MacType::PchSpt && duplex == Duplex::Full && speed != Speed::M1000 {
                (0xC, 1)
            } else {
                (0x08, 1)
            };
            hw.modify(TIPG, |t| t.with(Tipg::IPGT, ipgt));
            sem.acquire_phy(hw).await?;
            let r = async {
                let emi_addr = if mt == MacType::Pch2lan {
                    pr::I82579_RX_CONFIG
                } else {
                    pr::I217_RX_CONFIG
                };
                write_emi_reg_locked(hw, phy, emi_addr, emi_val).await?;
                if mt >= MacType::PchLpt {
                    let mut v = phy.read_locked(hw, pr::I217_PLL_CLOCK_GATE_REG).await?;
                    v &= !pr::I217_PLL_CLOCK_GATE_MASK;
                    v |= if matches!(speed, Speed::M100 | Speed::M10) {
                        0x3E8
                    } else if matches!(mt, MacType::PchMtp | MacType::PchPtp) {
                        0x1D5
                    } else {
                        0xFA
                    };
                    phy.write_locked(hw, pr::I217_PLL_CLOCK_GATE_REG, v).await?;
                    if speed == Speed::M1000 {
                        let pm = phy.read_locked(hw, pr::HV_PM_CTRL).await?;
                        phy.write_locked(hw, pr::HV_PM_CTRL, pm | pr::HV_PM_CTRL_K1_CLK_REQ)
                            .await?;
                    }
                }
                Ok::<(), Error>(())
            }
            .await;
            sem.release_phy(hw);
            r?;
            if mt >= MacType::PchSpt {
                sem.acquire_phy(hw).await?;
                let r = async {
                    if speed == Speed::M1000 {
                        let data = phy.read_locked(hw, PhyReg::new(776, 20)).await?;
                        let ptr_gap = (data & (0x3FF << 2)) >> 2;
                        if ptr_gap < 0x18 {
                            phy.write_locked(
                                hw,
                                PhyReg::new(776, 20),
                                (data & !(0x3FF << 2)) | (0x18 << 2),
                            )
                            .await?;
                        }
                    } else {
                        phy.write_locked(hw, PhyReg::new(776, 20), 0xC023).await?;
                    }
                    Ok::<(), Error>(())
                }
                .await;
                sem.release_phy(hw);
                r?;
            }
        }
        // I217 Packet Loss issue: ensure that FEXTNVM4 Beacon Duration is
        // set correctly on power up. Set the Beacon Duration for I217 to 8 usec
        if mt >= MacType::PchLpt {
            hw.modify(FEXTNVM4, |v| {
                (v & !ich::FEXTNVM4_BEACON_DURATION_MASK) | ich::FEXTNVM4_BEACON_DURATION_8USEC
            });
        }
        // Work-around I218 hang issue
        if st.needs_k1_lpt_lp() {
            k1_workaround_lpt_lp(hw, phy, sem, link).await?;
        }
        if mt >= MacType::PchLpt {
            // Set platform power management values for Latency Tolerance Reporting (LTR)
            platform_pm_pch_lpt(hw, mac, st, link)?;
        }
        // Clear link partner's EEE ability
        st.eee_lp_ability = 0;
        if mt >= MacType::PchLpt {
            let mut fextnvm6 = hw.read(FEXTNVM6);
            if mt == MacType::PchSpt {
                // FEXTNVM6 K1-off workaround - for SPT only
                if hw.read(PCIEANACFG) & ich::FEXTNVM6_K1_OFF_ENABLE != 0 {
                    fextnvm6 |= ich::FEXTNVM6_K1_OFF_ENABLE;
                } else {
                    fextnvm6 &= !ich::FEXTNVM6_K1_OFF_ENABLE;
                }
            }
            hw.write(FEXTNVM6, fextnvm6);
        }
        if !link {
            return Ok(false);
        }
        match mt {
            MacType::Pch2lan | MacType::Pchlan => {
                if mt == MacType::Pch2lan {
                    k1_workaround_lv(hw, phy, sem).await?;
                }
                if phy.kind == PhyType::I82578 {
                    link_stall_workaround_hv(hw, phy, sem).await?;
                }
                // Workaround for PCHx parts in half-duplex: set the number of
                // preambles removed from the packet when it is passed from
                // the PHY to the MAC
                let fd = hw.read(STATUS).is_set(Status::FD);
                phy.modify(hw, sem, pr::HV_KMRN_FIFO_CTRLSTA, |v| {
                    let v = v & !pr::HV_KMRN_FIFO_CTRLSTA_PREAMBLE_MASK;
                    if fd {
                        v
                    } else {
                        v | (1 << pr::HV_KMRN_FIFO_CTRLSTA_PREAMBLE_SHIFT)
                    }
                })
                .await?;
            }
            _ => {}
        }
        // Check if there was DownShift, must be checked immediately after link-up
        phy.check_downshift(hw, sem).await?;
        // Enable/Disable EEE after link up
        if phy.kind >= PhyType::I82579 {
            set_eee_pchlan(hw, phy, sem, st).await?;
        }
        if !mac.autoneg {
            return Err(Error::Device(Fault::ForcedLink));
        }
        Mac::config_collision_dist(hw);
        if let Err(e) = mac.config_fc_after_link_up(hw, phy, sem).await {
            log!(hw.hal, Debug, "error configuring flow control: {e}");
            return Err(e);
        }
        Ok(true)
    }
    .await;
    match outcome {
        Ok(true) => Ok(true),
        other => {
            mac.get_link_status = true;
            other
        }
    }
}

/// `e1000_link_stall_workaround_hv()` (82578): flush the PHY packet
/// buffer after link up at gigabit.
pub async fn link_stall_workaround_hv<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    if phy.kind != PhyType::I82578 {
        return Ok(());
    }
    // Do not apply workaround if in PHY loopback bit 14 set
    if phy.read(hw, sem, mii::BMCR).await? & mii::BMCR_LOOPBACK != 0 {
        return Ok(());
    }
    // check if link is up and at 1Gbps
    let data = phy.read(hw, sem, pr::BM_CS_STATUS).await?
        & (pr::BM_CS_STATUS_LINK_UP | pr::BM_CS_STATUS_RESOLVED | pr::BM_CS_STATUS_SPEED_MASK);
    if data != pr::BM_CS_STATUS_LINK_UP | pr::BM_CS_STATUS_RESOLVED | pr::BM_CS_STATUS_SPEED_1000 {
        return Ok(());
    }
    hw.sleep(hw.t.link_stall).await;
    // flush the packets in the fifo buffer
    phy.write(
        hw,
        sem,
        pr::HV_MUX_DATA_CTRL,
        pr::HV_MUX_DATA_CTRL_GEN_TO_MAC | pr::HV_MUX_DATA_CTRL_FORCE_SPEED,
    )
    .await?;
    phy.write(
        hw,
        sem,
        pr::HV_MUX_DATA_CTRL,
        pr::HV_MUX_DATA_CTRL_GEN_TO_MAC,
    )
    .await
}

/// `e1000_get_link_up_info_ich8lan()`: speed/duplex, plus the Kumeran lock
/// loss workaround at gigabit on ICH8 IGP3.
pub async fn get_link_up_info<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(Speed, Duplex), Error> {
    let (speed, duplex) = mac.get_speed_and_duplex(hw);
    if mac.mac_type == MacType::Ich8lan && phy.kind == PhyType::Igp3 && speed == Speed::M1000 {
        kmrn_lock_loss_workaround(hw, mac, phy, nvm, sem, st).await?;
    }
    Ok((speed, duplex))
}

// ----------------------------------------------------------------------
// Reset / init / link setup
// ----------------------------------------------------------------------

/// `e1000_reset_hw_ich8lan()`: master disable, mask, stop Tx/Rx, ICH8
/// FIFO sizes, PCH K1 NVM word, full-chip reset with `PHY_RST` (unless
/// blocked) under the SW flag, config-done and post-PHY-reset steps, CRC
/// offset (PCH), clear interrupts, `KABGTXD`, `DPG_EN`.
pub async fn reset_hw<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    let t = hw.t;
    let mt = mac.mac_type;
    if Mac::disable_pcie_master(hw).await.is_err() {
        log!(hw.hal, Debug, "PCI-E master disable polling has failed");
    }
    hw.write(IMC, Icr::ALL);
    // Disable the Transmit and Receive units. Then delay to allow any
    // pending transactions to complete before we hit the MAC with the
    // global reset.
    hw.write(RCTL, Rctl(0));
    hw.write(TCTL, Tctl(0).with(Tctl::PSP, 1));
    hw.flush();
    hw.sleep(t.after_tx_rx_disable).await;
    // Workaround for ICH8 bit corruption issue in FIFO memory
    if mt == MacType::Ich8lan {
        hw.write(PBA, regs::Pba(regs::PBA_8K));
        hw.write(PBS, regs::PBS_16K);
    }
    if mt == MacType::Pchlan {
        // Save the NVM K1 bit setting
        let kum = nvm.read_word(hw, sem, ich::NVM_K1_CONFIG).await?;
        st.nvm_k1_enabled = kum & ich::NVM_K1_ENABLE != 0;
    }
    let mut ctrl = hw.read(CTRL);
    if !phy.check_reset_block(hw).await {
        // Full-chip reset requires MAC and PHY reset at the same time to
        // make sure the interface between MAC and the external PHY is reset.
        ctrl = ctrl.with(Ctrl::PHY_RST, 1);
        // Gate automatic PHY configuration by hardware on non-managed 82579
        if mt == MacType::Pch2lan && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
            gate_hw_phy_config(hw, mt, true);
        }
    }
    let flag = acquire_swflag(hw).await;
    log!(hw.hal, Debug, "issuing a global reset to ich8lan");
    hw.write(CTRL, ctrl.with(Ctrl::RST, 1));
    // cannot issue a flush here because it hangs the hardware
    hw.sleep(t.after_mac_reset_ich).await;
    // Set Phy Config Counter to 50msec
    if mt == MacType::Pch2lan {
        hw.modify(FEXTNVM3, |v| {
            (v & !ich::FEXTNVM3_PHY_CFG_COUNTER_MASK) | ich::FEXTNVM3_PHY_CFG_COUNTER_50MSEC
        });
    }
    // The reset cleared the flag in hardware; Linux only drops its
    // software bit. Nothing to release.
    let _ = flag;
    if ctrl.is_set(Ctrl::PHY_RST) {
        phy.get_cfg_done(hw, sem, CfgDone::Ich8lan, mac.port_b)
            .await?;
        post_phy_reset(hw, mac, phy, nvm, sem, st).await?;
    }
    // For PCH, this write will make sure that any noise will be detected as
    // a CRC error and be dropped rather than show up as a bad packet to the
    // DMA engine.
    if mt == MacType::Pchlan {
        hw.write(CRC_OFFSET, 0x6565_6565);
    }
    hw.write(IMC, Icr::ALL);
    let _ = hw.read(ICR);
    hw.modify(KABGTXD, |v| v | regs::KABGTXD_BGSQLBIAS);
    // The hardware reset value of the DPG_EN bit is 1. Clear DPG_EN to
    // prevent unexpected autonomous power gating.
    if mt >= MacType::PchPtp {
        hw.modify(CTRL_EXT, |c| c.without(CtrlExt::DPG_EN));
    }
    Ok(())
}

/// `e1000_initialize_hw_bits_ich8lan()`.
pub fn initialize_hw_bits<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, mac: MacType) {
    // Extended Device Control
    hw.modify(CTRL_EXT, |c| {
        let mut c = CtrlExt(c.0 | (1 << 22));
        // Enable PHY low-power state when MAC is at D3 w/o WoL
        if mac >= MacType::Pchlan {
            c = c.with(CtrlExt::PHYPDEN, 1);
        }
        c
    });
    // Transmit Descriptor Control 0 and 1
    hw.modify(txdctl(0), |r| r.with(regs::Txdctl::COUNT_DESC, 1));
    hw.modify(txdctl(1), |r| r.with(regs::Txdctl::COUNT_DESC, 1));
    // Transmit Arbitration Control 0
    let mut reg = hw.read(tarc(0));
    if mac == MacType::Ich8lan {
        reg |= (1 << 28) | (1 << 29);
    }
    reg |= (1 << 23) | (1 << 24) | (1 << 26) | (1 << 27);
    hw.write(tarc(0), reg);
    // Transmit Arbitration Control 1
    let mut reg = hw.read(tarc(1));
    if hw.read(TCTL).is_set(Tctl::MULR) {
        reg &= !(1 << 28);
    } else {
        reg |= 1 << 28;
    }
    reg |= (1 << 24) | (1 << 26) | (1 << 30);
    hw.write(tarc(1), reg);
    // Device Status
    if mac == MacType::Ich8lan {
        hw.modify(STATUS, |s| s.without(Status::BIT31));
    }
    // work-around descriptor data corruption issue during nfs v2 udp
    // traffic, just disable the nfs filtering capability
    hw.modify(RFCTL, |r| {
        let mut r = r.with(Rfctl::NFSW_DIS, 1).with(Rfctl::NFSR_DIS, 1);
        // Disable IPv6 extension header parsing because some malformed IPv6
        // headers can hang the Rx.
        if mac == MacType::Ich8lan {
            r = r
                .with(Rfctl::IPV6_EX_DIS, 1)
                .with(Rfctl::NEW_IPV6_EXT_DIS, 1);
        }
        r
    });
    // Enable ECC on Lynxpoint
    if mac >= MacType::PchLpt {
        hw.modify(PBECCSTS, |v| v | regs::PBECCSTS_ECC_ENABLE);
        hw.modify(CTRL, |c| Ctrl(c.0 | regs::CTRL_MEHE));
    }
}

/// `e1000_init_hw_ich8lan()`.
pub async fn init_hw<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    let mt = mac.mac_type;
    initialize_hw_bits(hw, mt);
    sem.acquire_phy(hw).await?;
    let r = reconfigure_k1_params(hw, phy, st).await;
    sem.release_phy(hw);
    if let Err(e) = r {
        log!(hw.hal, Debug, "failed to reconfigure K1 parameters: {e}");
        return Err(e);
    }
    // Initialize identification LED (an error is not fatal)
    let led = if mt >= MacType::Pchlan {
        id_led_init_pchlan(hw, mac, nvm, sem).await
    } else {
        mac.id_led_init(hw, nvm, sem).await
    };
    if let Err(e) = led {
        log!(hw.hal, Debug, "error initializing identification LED: {e}");
    }
    // Setup the receive address.
    rar_set(hw, mac, &mac.addr, 0).await?;
    for i in 1..usize::from(mac.rar_entry_count) {
        hw::ignore(hw.hal, Step::RarClear, rar_set(hw, mac, &[0; 6], i).await);
    }
    // Zero out the Multicast HASH table
    mac.clear_mta(hw);
    // The 82578 Rx buffer will stall if wakeup is enabled in host and the
    // ME. Disable wakeup by clearing the host wakeup bit. Reset the phy
    // after disabling host wakeup to reset the Rx buffer.
    if phy.kind == PhyType::I82578 {
        phy.modify(hw, sem, pr::BM_PORT_GEN_CFG, |v| {
            v & !pr::BM_WUC_HOST_WU_BIT
        })
        .await?;
        phy_hw_reset(hw, mac, phy, nvm, sem, st).await?;
    }
    // Setup link and flow control
    let link = setup_link(hw, mac, phy, nvm, sem, st).await;
    // Set the transmit descriptor write-back policy for both queues
    let policy = |r: regs::Txdctl| {
        let wthresh_mask = regs::Txdctl(0).with(regs::Txdctl::WTHRESH, 0x3F).0;
        let pthresh_mask = regs::Txdctl(0).with(regs::Txdctl::PTHRESH, 0x3F).0;
        let v = (r.0 & !wthresh_mask) | regs::TXDCTL_FULL_TX_DESC_WB;
        regs::Txdctl((v & !pthresh_mask) | regs::TXDCTL_MAX_TX_DESC_PREFETCH)
    };
    hw.modify(txdctl(0), policy);
    hw.modify(txdctl(1), policy);
    // ICH8 has opposite polarity of no_snoop bits. By default, we should
    // use snoop behavior.
    let snoop = if mt == MacType::Ich8lan {
        regs::PCIE_NO_SNOOP_ALL
    } else {
        !regs::PCIE_NO_SNOOP_ALL
    };
    Mac::set_pcie_no_snoop(hw, snoop);
    // Enable workaround for packet loss issue on TGP PCH: do not gate DMA
    // clock from the modPHY block
    if mt >= MacType::PchTgp {
        hw.modify(FFLT_DBG, |v| v | ich::FFLT_DBG_DONT_GATE_WAKE_DMA_CLK);
    }
    hw.modify(CTRL_EXT, |c| c.with(CtrlExt::RO_DIS, 1));
    // Clear all of the statistics registers (clear on read).
    clear_hw_cntrs(hw, mac, phy, sem).await;
    link
}

/// `e1000_clear_hw_cntrs_ich8lan()`: the MAC counters plus the PHY
/// collision statistics page on PCH PHYs.
pub async fn clear_hw_cntrs<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) {
    mac.clear_hw_cntrs(hw);
    if matches!(
        phy.kind,
        PhyType::I82578 | PhyType::I82579 | PhyType::I217 | PhyType::I82577
    ) {
        if sem.acquire_phy(hw).await.is_err() {
            return;
        }
        if phy.set_page_igp(hw, 778 << 5).await.is_ok() {
            for reg in [16u32, 17, 18, 19, 20, 21, 23, 24, 25, 26, 27, 28, 29, 30] {
                hw::ignore(
                    hw.hal,
                    Step::HvStatsClear,
                    phy.read_page_hv(hw, PhyReg::new(778, reg)).await,
                );
            }
        }
        sem.release_phy(hw);
    }
}

/// `e1000_setup_link_ich8lan()`: default flow control (Rx-only on PCH
/// because of a Tx flow control hang), the copper setup, `FCTTV`, PCH
/// refresh timer and PHY pause time, watermarks.
pub async fn setup_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    nvm: &Nvm,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<(), Error> {
    if phy.check_reset_block(hw).await {
        return Ok(());
    }
    // ICH parts do not have a word in the NVM to determine the default flow
    // control setting, so we explicitly set it to full.
    if mac.fc.requested_mode.is_none() {
        mac.fc.requested_mode = Some(if mac.mac_type == MacType::Pchlan {
            // Workaround h/w hang when Tx flow control enabled
            FcMode::RxPause
        } else {
            FcMode::Full
        });
    }
    mac.fc.current_mode = mac.fc.requested_mode.unwrap_or(FcMode::Full);
    log!(
        hw.hal,
        Debug,
        "after fix-ups FlowControl is now = {:?}",
        mac.fc.current_mode
    );
    // Continue to configure the copper link.
    setup_copper_link(hw, mac, phy, sem, st).await?;
    hw.write(FCTTV, u32::from(mac.fc.pause_time));
    if matches!(
        phy.kind,
        PhyType::I82578 | PhyType::I82579 | PhyType::I217 | PhyType::I82577
    ) {
        hw.write(FCRTV_PCH, u32::from(mac.fc.refresh_time));
        phy.write(
            hw,
            sem,
            PhyReg::new(pr::BM_PORT_CTRL_PAGE, 27),
            mac.fc.pause_time,
        )
        .await?;
    }
    mac.set_fc_watermarks(hw);
    let _ = nvm;
    Ok(())
}

/// `e1000_setup_copper_link_ich8lan()` / `e1000_setup_copper_link_pch_lpt()`.
pub async fn setup_copper_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    st: &mut IchState,
) -> Result<bool, Error> {
    hw.modify(CTRL, |c| {
        c.with(Ctrl::SLU, 1)
            .without(Ctrl::FRCSPD)
            .without(Ctrl::FRCDPX)
    });
    if mac.mac_type >= MacType::PchLpt {
        phy.copper_link_setup_82577(hw, sem).await?;
        return mac.setup_copper_link(hw, phy, sem).await;
    }
    // Set the mac to wait the maximum time between each iteration and
    // increase the max iterations when polling the phy; this fixes
    // erroneous timeouts at 10Mbps.
    phy.write_kmrn(hw, sem, pr::KMRN_TIMEOUTS, 0xFFFF).await?;
    let v = phy.read_kmrn(hw, sem, pr::KMRN_INBAND_PARAM).await?;
    phy.write_kmrn(hw, sem, pr::KMRN_INBAND_PARAM, v | 0x3F)
        .await?;
    match phy.kind {
        PhyType::Igp3 => {
            // e1000e_copper_link_setup_igp(): reset, settle, LPLU off, config.
            phy_hw_reset_for_setup(hw, mac, phy, sem, st).await?;
            hw.sleep(hw.t.after_igp_phy_reset).await;
            set_d0_lplu_state(hw, phy, sem, false).await?;
            phy.copper_link_setup_igp(hw, sem, mac.autoneg).await?;
        }
        PhyType::Bm | PhyType::I82578 => phy.copper_link_setup_m88(hw, sem).await?,
        PhyType::I82577 | PhyType::I82579 => phy.copper_link_setup_82577(hw, sem).await?,
        PhyType::Ife => {
            let mdix = phy.mdix;
            phy.modify(hw, sem, pr::IFE_PHY_MDIX_CONTROL, |v| {
                let v = v & !pr::IFE_PMC_AUTO_MDIX;
                match mdix {
                    1 => v & !pr::IFE_PMC_FORCE_MDIX,
                    2 => v | pr::IFE_PMC_FORCE_MDIX,
                    _ => v | pr::IFE_PMC_AUTO_MDIX,
                }
            })
            .await?;
        }
        _ => {}
    }
    mac.setup_copper_link(hw, phy, sem).await
}

/// The PHY reset inside `e1000e_copper_link_setup_igp()` on ICH: the
/// family's `phy.ops.reset` (`e1000_phy_hw_reset_ich8lan()`), which needs
/// the NVM for the post-reset LCD configuration. The NVM is not available
/// at this layer, so this runs the generic reset and the post-reset steps
/// that do not read the NVM; `Controller::reset` runs the full sequence.
async fn phy_hw_reset_for_setup<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    _st: &mut IchState,
) -> Result<(), Error> {
    if mac.mac_type == MacType::Pch2lan && !hw.read(FWSM).is_set(Fwsm::FW_VALID) {
        gate_hw_phy_config(hw, mac.mac_type, true);
    }
    phy.hw_reset_generic(hw, sem, CfgDone::Ich8lan, mac.port_b)
        .await
        .map(|_| ())
}

// ----------------------------------------------------------------------
