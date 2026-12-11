//! PCH receive addresses, the 82579 jumbo workaround, LEDs and
//! manageability (Linux `ich8lan.c`): the `SHRA` registers ME may lock,
//! the PHY wakeup copy, LED modes through the PHY.

use crate::chip::{Chip, RarWrite};
use crate::ctx::Hw;
use crate::error::{Error, Fault, Step};
use crate::mac::Mac;
use crate::nvm::Nvm;
use crate::phy::{Phy, PhyReg, reg as pr};
use crate::quirks::MacType;
use crate::regs::{
    self, FFLT_DBG, FWSM, Fwsm, GCR, LEDCTL, RCTL, Rctl, STATUS, Status, led, rah, ral, shrah,
    shrah_pch_lpt, shral, shral_pch_lpt,
};
use crate::sem::{Semaphore, acquire_swflag, release_swflag};
use hw::{Diag, Mmio, Sleep, log};

// Receive addresses, LEDs, manageability
// ----------------------------------------------------------------------

/// `e1000_rar_set_pch2lan()`: `RAR[0]` directly; the rest go to `SHRA`
/// under the SW flag and are verified (ME may lock them).
pub async fn rar_set_pch2lan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    addr: &[u8; 6],
    index: usize,
) -> Result<(), Error> {
    let (lo, hi) = crate::mac::rar_words(addr);
    if index == 0 {
        Mac::rar_set(hw.regs, addr, 0);
        return Ok(());
    }
    // RAR[1-6] are owned by manageability. Skip those and program the next
    // address into the SHRA register array.
    if index < usize::from(mac.rar_entry_count) {
        acquire_swflag(hw).await?;
        hw.write(shral(index - 1), lo);
        hw.flush();
        hw.write(shrah(index - 1), hi);
        hw.flush();
        release_swflag(hw);
        if hw.read(shral(index - 1)) == lo && hw.read(shrah(index - 1)) == hi {
            return Ok(());
        }
        log!(
            hw.hal,
            Debug,
            "SHRA[{}] might be locked by ME - FWSM={:#x}",
            index - 1,
            hw.read(FWSM).0
        );
    }
    Err(Error::Device(Fault::RarWrite))
}

/// `e1000_rar_get_count_pch_lpt()`: how many receive addresses the host may
/// program, given `FWSM.WLOCK_MAC`.
pub fn rar_get_count_pch_lpt<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
) -> u32 {
    rar_count_from_wlock(
        hw.read(FWSM).get(Fwsm::WLOCK_MAC),
        u32::from(mac.rar_entry_count),
    )
}

/// The `WLOCK_MAC` decode of `e1000_rar_get_count_pch_lpt()`.
#[must_use]
pub const fn rar_count_from_wlock(wlock_mac: u32, rar_entry_count: u32) -> u32 {
    match wlock_mac {
        0 => rar_entry_count,
        1 => 1,
        n => n + 1,
    }
}

/// `e1000_rar_set_pch_lpt()`.
pub async fn rar_set_pch_lpt<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    addr: &[u8; 6],
    index: usize,
) -> Result<(), Error> {
    let (lo, hi) = crate::mac::rar_words(addr);
    if index == 0 {
        Mac::rar_set(hw.regs, addr, 0);
        return Ok(());
    }
    if index < usize::from(mac.rar_entry_count) {
        let wlock = hw.read(FWSM).get(Fwsm::WLOCK_MAC) as usize;
        // Check if all SHRAR registers are locked
        if wlock == 1 {
            return Err(Error::Device(Fault::ShraLocked));
        }
        if wlock == 0 || index <= wlock {
            acquire_swflag(hw).await?;
            hw.write(shral_pch_lpt(index - 1), lo);
            hw.flush();
            hw.write(shrah_pch_lpt(index - 1), hi);
            hw.flush();
            release_swflag(hw);
            if hw.read(shral_pch_lpt(index - 1)) == lo && hw.read(shrah_pch_lpt(index - 1)) == hi {
                return Ok(());
            }
        }
    }
    Err(Error::Device(Fault::RarWrite))
}

/// `mac.ops.rar_set` for this family.
pub async fn rar_set<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    addr: &[u8; 6],
    index: usize,
) -> Result<(), Error> {
    match Chip::of(mac.mac_type).rar_write {
        RarWrite::Pch2 => rar_set_pch2lan(hw, mac, addr, index).await,
        RarWrite::PchLpt => rar_set_pch_lpt(hw, mac, addr, index).await,
        RarWrite::Generic => {
            Mac::rar_set(hw.regs, addr, index);
            Ok(())
        }
    }
}

/// `e1000_copy_rx_addrs_to_phy_ich8lan()`: mirror `RAL/RAH` into the PHY
/// wakeup page (`BM_RAR_L/M/H/CTRL`).
pub async fn copy_rx_addrs_to_phy<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) {
    if sem.acquire_phy(hw).await.is_err() {
        return;
    }
    if let Ok(orig) = phy.enable_wakeup_reg_access_bm(hw).await {
        for i in 0..usize::from(mac.rar_entry_count) {
            let lo = hw.read(ral(i));
            let hi = hw.read(rah(i)).0;
            let base = 16 + ((i as u32) << 2);
            hw::ignore(
                hw.hal,
                Step::WakeupCopy,
                phy.write_page_hv(hw, PhyReg::new(pr::BM_WUC_PAGE, base), lo as u16)
                    .await,
            );
            hw::ignore(
                hw.hal,
                Step::WakeupCopy,
                phy.write_page_hv(
                    hw,
                    PhyReg::new(pr::BM_WUC_PAGE, base + 1),
                    (lo >> 16) as u16,
                )
                .await,
            );
            hw::ignore(
                hw.hal,
                Step::WakeupCopy,
                phy.write_page_hv(hw, PhyReg::new(pr::BM_WUC_PAGE, base + 2), hi as u16)
                    .await,
            );
            hw::ignore(
                hw.hal,
                Step::WakeupCopy,
                phy.write_page_hv(
                    hw,
                    PhyReg::new(pr::BM_WUC_PAGE, base + 3),
                    ((hi & 0x8000_0000) >> 16) as u16,
                )
                .await,
            );
        }
        hw::ignore(
            hw.hal,
            Step::WakeupCopy,
            phy.disable_wakeup_reg_access_bm(hw, orig).await,
        );
    }
    sem.release_phy(hw);
}

/// `e1000_lv_jumbo_workaround_ich8lan()` (82579+): program the PHY and MAC
/// for jumbo frames (`enable`) or back to defaults.
pub async fn lv_jumbo_workaround<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
    enable: bool,
) -> Result<(), Error> {
    if mac.mac_type < MacType::Pch2lan {
        return Ok(());
    }
    // disable Rx path while enabling/disabling workaround
    let rx_path = phy.read(hw, sem, PhyReg::new(769, 20)).await?;
    phy.write(hw, sem, PhyReg::new(769, 20), rx_path | (1 << 14))
        .await?;
    if enable {
        // Write Rx addresses (rar_entry_count for RAL/H, and SHRAL/H) and
        // initial CRC values to the MAC
        for i in 0..usize::from(mac.rar_entry_count) {
            let hi = hw.read(rah(i));
            if !hi.is_set(regs::Rah::AV) {
                continue;
            }
            let lo = hw.read(ral(i));
            let a = crate::nvm::mac_from_rar(lo, hi.0);
            hw.regs
                .write32(0x05F50 + i * 4, !eth::crc::ether_crc_le(&a));
        }
        copy_rx_addrs_to_phy(hw, mac, phy, sem).await;
        // Enable jumbo frame workaround in the MAC
        hw.modify(FFLT_DBG, |v| (v & !(1 << 14)) | (7 << 15));
        hw.modify(RCTL, |r| r.with(Rctl::SECRC, 1));
        let d = phy.read_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET, d | 1).await?;
        let d = phy.read_kmrn(hw, sem, pr::KMRN_HD_CTRL).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_HD_CTRL, (d & !(0xF << 8)) | (0xB << 8))
            .await?;
        // Enable jumbo frame workaround in the PHY
        phy.modify(hw, sem, PhyReg::new(769, 23), |d| {
            (d & !(0x7F << 5)) | (0x37 << 5)
        })
        .await?;
        phy.modify(hw, sem, PhyReg::new(769, 16), |d| d & !(1 << 13))
            .await?;
        phy.modify(hw, sem, PhyReg::new(776, 20), |d| {
            (d & !(0x3FF << 2)) | (0x1F << 2)
        })
        .await?;
        phy.write(hw, sem, PhyReg::new(776, 23), 0xF100).await?;
        phy.modify(hw, sem, pr::HV_PM_CTRL, |d| d | (1 << 10))
            .await?;
    } else {
        // Write MAC register values back to h/w defaults
        hw.modify(FFLT_DBG, |v| v & !(0xF << 14));
        hw.modify(RCTL, |r| r.without(Rctl::SECRC));
        let d = phy.read_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_CTRL_OFFSET, d & !1)
            .await?;
        let d = phy.read_kmrn(hw, sem, pr::KMRN_HD_CTRL).await?;
        phy.write_kmrn(hw, sem, pr::KMRN_HD_CTRL, (d & !(0xF << 8)) | (0xB << 8))
            .await?;
        // Write PHY register values back to h/w defaults
        phy.modify(hw, sem, PhyReg::new(769, 23), |d| d & !(0x7F << 5))
            .await?;
        phy.modify(hw, sem, PhyReg::new(769, 16), |d| d | (1 << 13))
            .await?;
        phy.modify(hw, sem, PhyReg::new(776, 20), |d| {
            (d & !(0x3FF << 2)) | (0x8 << 2)
        })
        .await?;
        phy.write(hw, sem, PhyReg::new(776, 23), 0x7E00).await?;
        phy.modify(hw, sem, pr::HV_PM_CTRL, |d| d & !(1 << 10))
            .await?;
    }
    // re-enable Rx path after enabling/disabling workaround
    phy.write(hw, sem, PhyReg::new(769, 20), rx_path & !(1 << 14))
        .await
}

/// `e1000_id_led_init_pchlan()`: PCH LEDs use "link_up" mode with the
/// invert bit through the PHY LED configuration register.
pub async fn id_led_init_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &mut Mac,
    nvm: &Nvm,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let data = nvm.valid_led_default(hw, sem).await?;
    mac.ledctl_default = hw.read(LEDCTL);
    let (m1, m2) = id_led_modes_pchlan(mac.ledctl_default, data);
    mac.ledctl_mode1 = m1;
    mac.ledctl_mode2 = m2;
    Ok(())
}

/// `e1000_id_led_init_pchlan()` arithmetic.
#[must_use]
pub const fn id_led_modes_pchlan(ledctl_default: u32, data: u16) -> (u32, u32) {
    let ledctl_on = led::LEDCTL_MODE_LINK_UP;
    let ledctl_off = led::LEDCTL_MODE_LINK_UP | led::PHY_LED0_IVRT;
    let mut mode1 = ledctl_default;
    let mut mode2 = ledctl_default;
    let mut i = 0;
    while i < 4 {
        let temp = (data >> (i << 2)) & 0x0F;
        let shift = i * 5;
        match temp {
            led::ID_LED_ON1_DEF2 | led::ID_LED_ON1_ON2 | led::ID_LED_ON1_OFF2 => {
                mode1 = (mode1 & !(led::PHY_LED0_MASK << shift)) | (ledctl_on << shift);
            }
            led::ID_LED_OFF1_DEF2 | led::ID_LED_OFF1_ON2 | led::ID_LED_OFF1_OFF2 => {
                mode1 = (mode1 & !(led::PHY_LED0_MASK << shift)) | (ledctl_off << shift);
            }
            _ => {}
        }
        match temp {
            led::ID_LED_DEF1_ON2 | led::ID_LED_ON1_ON2 | led::ID_LED_OFF1_ON2 => {
                mode2 = (mode2 & !(led::PHY_LED0_MASK << shift)) | (ledctl_on << shift);
            }
            led::ID_LED_DEF1_OFF2 | led::ID_LED_ON1_OFF2 | led::ID_LED_OFF1_OFF2 => {
                mode2 = (mode2 & !(led::PHY_LED0_MASK << shift)) | (ledctl_off << shift);
            }
            _ => {}
        }
        i += 1;
    }
    (mode1, mode2)
}

/// `e1000_led_on_pchlan()` / `e1000_led_off_pchlan()` value: with no link,
/// flip the invert bit of every "link_up" LED so the LED shows anyway.
#[must_use]
pub const fn pch_led_value(mode: u32, link_up: bool) -> u16 {
    let mut data = mode as u16;
    if !link_up {
        let mut i = 0;
        while i < 3 {
            let shift = i * 5;
            let led = (data >> shift) & (led::PHY_LED0_MASK as u16);
            if led & (led::PHY_LED0_MODE_MASK as u16) == led::LEDCTL_MODE_LINK_UP as u16 {
                data ^= (led::PHY_LED0_IVRT as u16) << shift;
            }
            i += 1;
        }
    }
    data
}

/// `e1000_led_on_pchlan()`.
pub async fn led_on_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let v = pch_led_value(mac.ledctl_mode2, hw.read(STATUS).is_set(Status::LU));
    phy.write(hw, sem, pr::HV_LED_CONFIG, v).await
}
/// `e1000_led_off_pchlan()`.
pub async fn led_off_pchlan<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    mac: &Mac,
    phy: &mut Phy,
    sem: &mut Semaphore,
) -> Result<(), Error> {
    let v = pch_led_value(mac.ledctl_mode1, hw.read(STATUS).is_set(Status::LU));
    phy.write(hw, sem, pr::HV_LED_CONFIG, v).await
}

/// `e1000_check_mng_mode_ich8lan()` / `e1000_check_mng_mode_pchlan()`.
pub fn check_mng_mode<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, mac: MacType) -> bool {
    let fwsm = hw.read(FWSM);
    if !fwsm.is_set(Fwsm::FW_VALID) {
        return false;
    }
    if mac >= MacType::Pchlan {
        fwsm.get(Fwsm::MODE) & regs::ICH_MNG_IAMT_MODE != 0
    } else {
        fwsm.get(Fwsm::MODE) == regs::ICH_MNG_IAMT_MODE
    }
}

/// `GCR` is referenced by the no-snoop helper; keep the import honest.
#[allow(dead_code)]
const _GCR: hw::Reg<u32> = GCR;
