//! The MAC: receive address and multicast filters, VLAN filter table,
//! flow control, speed/duplex, collision distance, PCIe master disable,
//! auto-read-done, LEDs and the clear-on-read counters (Linux
//! `e1000_mac.c`, `e1000_82575.c`, `igb_main.c` `igb_reset()`).
//!
//! The link-setup sequences that drive the PHY live in [`crate::phy`]; the
//! orchestration of reset/init is in [`crate::ctrl`].

use hw::{Diag, Mmio, Sleep, wait};
use intel_eth::filters::{mta_shadow, write_mta, write_rar, write_vfta};

use crate::ctx::Hw;
use crate::error::{Invalid, Result, Wait};
use crate::quirks::{MacType, MediaType};
use crate::regs::{
    self, CTRL, Ctrl, EECD, Eecd, FCRTH, FCRTL, Fcrtl, GCR, Gcr, LEDCTL, MTA_REG_COUNT, Rah,
    STATUS, Status, TCTL, Tctl, UTA_REG_COUNT, VFTA_SIZE, mta, uta, val,
};

pub use eth::link::{Duplex, Speed};
pub use eth::pause::FcMode;
pub use intel_eth::fc::FlowControl;
pub use intel_eth::filters::{mc_hash as mc_hash_bits, rar_words, vfta_index};

/// Owned MAC state (`struct e1000_mac_info`, the parts that are state).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mac {
    /// The MAC.
    pub mac_type: MacType,
    /// The medium.
    pub media: MediaType,
    /// `mac->addr`: the current address (`RAR[0]`).
    pub addr: [u8; 6],
    /// `mac->perm_addr`: what the hardware loaded.
    pub perm_addr: [u8; 6],
    /// Flow control.
    pub fc: FlowControl,
    /// `mac->autoneg`.
    pub autoneg: bool,
    /// `mac->forced_speed_duplex` (`ADVERTISE_*` bit).
    pub forced_speed_duplex: u16,
    /// `mac->get_link_status`: a link-status change is pending a check.
    pub get_link_status: bool,
    /// `mac->serdes_has_link`.
    pub serdes_has_link: bool,
    /// `mac->autoneg_failed`.
    pub autoneg_failed: bool,
    /// `mac->mc_filter_type` (`RCTL.MO`).
    pub mc_filter_type: u32,
    /// `mac->rar_entry_count`.
    pub rar_entry_count: usize,
    /// `mac->ledctl_default`, `ledctl_mode1`, `ledctl_mode2`.
    pub ledctl: LedCtl,
    /// `mac->arc_subsystem_valid`.
    pub arc_subsystem_valid: bool,
}

/// `igb_id_led_init()`'s results.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LedCtl {
    /// `LEDCTL` as found.
    pub default: u32,
    /// Mode 1 (`led_on`).
    pub mode1: u32,
    /// Mode 2 (`led_off`).
    pub mode2: u32,
}

impl Mac {
    /// Fresh state for a MAC type.
    #[must_use]
    pub fn new(mac_type: MacType, media: MediaType) -> Self {
        Self {
            mac_type,
            media,
            addr: [0; 6],
            perm_addr: [0; 6],
            fc: FlowControl::LINUX,
            autoneg: true,
            forced_speed_duplex: 0,
            get_link_status: true,
            serdes_has_link: false,
            autoneg_failed: false,
            mc_filter_type: 0,
            rar_entry_count: mac_type.rar_entries(),
            ledctl: LedCtl::default(),
            arc_subsystem_valid: false,
        }
    }

    // --- receive address and filters ---

    /// `igb_rar_set()`: program `RAL/RAH(index)` with `addr`, `AV` set
    /// unless the address is zero, as two flushed writes
    /// ([`intel_eth::filters::write_rar`]).
    pub fn rar_set<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        addr: &[u8; 6],
        index: usize,
    ) -> Result<()> {
        self.rar_set_pool(hw, addr, index, None)
    }

    /// `igb_rar_set_index()`: `RAR[index]` with `AV` and, for `Some(pool)`,
    /// the pool bit (82575/I210 store the pool number, the rest a bitmap:
    /// `E1000_RAH_POOL_1 * queue` vs `<< queue`).
    pub fn rar_set_pool<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        addr: &[u8; 6],
        index: usize,
        pool: Option<u8>,
    ) -> Result<()> {
        if index >= self.rar_entry_count {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = rar_words(addr);
        let hi = match pool {
            Some(p) => rah_with_pool(self.mac_type, hi, p),
            None => hi,
        };
        write_rar(hw.regs, index, lo, hi);
        Ok(())
    }

    /// `igb_init_rx_addrs()`: `mac.addr` into `RAR[0]`, the rest cleared.
    pub fn init_rx_addrs<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        for i in 0..self.rar_entry_count {
            let a = if i == 0 { self.addr } else { [0; 6] };
            let (lo, hi) = rar_words(&a);
            write_rar(hw.regs, i, lo, hi);
        }
    }

    /// `igb_update_mc_addr_list()`: rebuild the whole MTA from `addrs`,
    /// highest register first.
    pub fn update_mc_addr_list<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        addrs: &[[u8; 6]],
    ) {
        let shadow = mta_shadow(addrs, self.mc_filter_type, MTA_REG_COUNT as u16);
        write_mta(hw.regs, &shadow);
    }

    /// Zero the MTA (`igb_init_hw_82575()`).
    pub fn clear_mta<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
        for i in 0..MTA_REG_COUNT {
            hw.write(mta(i), 0);
        }
    }

    /// Zero the UTA (`igb_init_hw_82575()`), 82576+.
    pub fn clear_uta<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        for i in 0..self.mac_type.uta_reg_count() {
            hw.write(uta(i), 0);
        }
    }

    /// `igb_set_uta()`: all ones or all zeros (only meaningful with VFs).
    pub fn set_uta<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, set: bool) {
        let v = if set { !0 } else { 0 };
        for i in (0..self.mac_type.uta_reg_count().min(UTA_REG_COUNT)).rev() {
            hw.write(uta(i), v);
        }
    }

    /// `igb_clear_vfta()`.
    pub fn clear_vfta<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        for offset in (0..VFTA_SIZE).rev() {
            self.write_vfta(hw, offset, 0);
        }
    }

    /// `igb_write_vfta()` / `igb_write_vfta_i350()` (which writes ten
    /// times: "if the host tries to configure the VFTA register while
    /// performing queries from the BMC or DMA, then the VFTA in some cases
    /// won't be written").
    pub fn write_vfta<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: usize,
        value: u32,
    ) {
        let times = if matches!(self.mac_type, MacType::I350 | MacType::I354) {
            10
        } else {
            1
        };
        write_vfta(hw.regs, offset, value, times);
    }

    /// `igb_vfta_set()` without VFs (`vfta_update` path): set or clear one
    /// VLAN's bit, given the current word (the caller keeps
    /// `shadow_vfta`). Returns the new word.
    pub fn vfta_set<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        shadow: u32,
        vid: u16,
        on: bool,
    ) -> u32 {
        let (reg, bit) = vfta_index(vid);
        let new = if on { shadow | bit } else { shadow & !bit };
        if new != shadow {
            self.write_vfta(hw, reg, new);
        }
        new
    }

    // --- link ---

    /// `igb_get_speed_and_duplex_copper()` plus the I354 2.5 Gb case
    /// (`igb_get_speed_and_duplex_copper()` is shared; the 2.5G decode is
    /// `igb_check_for_link_media_swap`'s sibling in `igb_get_link_up_info`).
    #[must_use]
    pub fn get_speed_and_duplex<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
    ) -> (Speed, Duplex) {
        speed_duplex_from_status(hw.read(STATUS), self.mac_type)
    }

    /// `igb_config_collision_dist()`: `TCTL.COLD = 63`.
    pub fn config_collision_dist<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
        hw.modify(TCTL, |t| t.with(Tctl::COLD, val::COLLISION_DISTANCE));
        hw.flush();
    }

    /// `igb_force_mac_fc()`: `CTRL.TFCE/RFCE` from `fc.current`.
    pub fn force_mac_fc<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        let mode = self.fc.current;
        hw.modify(CTRL, |c| {
            c.with(Ctrl::TFCE, u32::from(mode.tx_pause()))
                .with(Ctrl::RFCE, u32::from(mode.rx_pause()))
        });
    }

    /// `igb_set_fc_watermarks()`.
    pub fn set_fc_watermarks<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        let (l, h) = self.fc.watermark_regs();
        hw.write(FCRTL, Fcrtl(l));
        hw.write(FCRTH, h);
    }

    /// `igb_setup_link()`'s tail: flow control address, type and pause
    /// timer, then the watermarks.
    pub fn init_fc_regs<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        hw.write(regs::FCT, val::FLOW_CONTROL_TYPE);
        hw.write(regs::FCAH, val::FLOW_CONTROL_ADDRESS_HIGH);
        hw.write(regs::FCAL, val::FLOW_CONTROL_ADDRESS_LOW);
        hw.write(regs::FCTTV, u32::from(self.fc.pause_time));
        self.set_fc_watermarks(hw);
    }

    /// `igb_config_fc_after_link_up()`'s resolution step for copper with
    /// autoneg: given the PHY's advertisement and the partner's ability,
    /// set `fc.current` (half duplex forces `None`) and program the
    /// MAC. Returns `false` if autoneg has not completed (nothing done).
    pub fn resolve_fc_after_link_up<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        aneg_complete: bool,
        adv: u16,
        lpa: u16,
    ) -> bool {
        // copper: force the MAC to the requested mode first
        self.force_mac_fc(hw);
        if !self.autoneg {
            return true;
        }
        if !aneg_complete {
            // linux: hw_dbg("Copper PHY and Auto Neg has not completed.");
            return false;
        }
        let requested = self.fc.requested.unwrap_or(self.fc.current);
        self.fc.current = eth::pause::resolve(requested, self.fc.strict_ieee, adv, lpa);
        let (_, duplex) = self.get_speed_and_duplex(hw);
        if duplex == Duplex::Half {
            self.fc.current = FcMode::None;
        }
        self.force_mac_fc(hw);
        true
    }

    // --- reset helpers ---

    /// `igb_disable_pcie_master()`: set `CTRL.GIO_MASTER_DISABLE` and wait
    /// for `STATUS.GIO_MASTER_ENABLE` to clear. A timeout is reported but
    /// callers continue ("PCI-E Master disable polling has failed").
    pub async fn disable_pcie_master<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> Result<()> {
        hw.modify(CTRL, |c| c.with(Ctrl::GIO_MASTER_DISABLE, 1));
        wait::bit(
            hw.hal,
            Wait::MasterDisable,
            hw.regs,
            STATUS,
            Status::GIO_MASTER_ENABLE,
            false,
            hw.t.master_disable,
        )
        .await?;
        Ok(())
    }

    /// `igb_get_auto_rd_done()`: wait for `EECD.AUTO_RD` after reset.
    pub async fn get_auto_rd_done<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> Result<()> {
        wait::bit(
            hw.hal,
            Wait::AutoReadDone,
            hw.regs,
            EECD,
            Eecd::AUTO_RD,
            true,
            hw.t.auto_rd_done,
        )
        .await?;
        Ok(())
    }

    /// `igb_set_pcie_completion_timeout()`: on a capability-version-1
    /// device with no timeout set, program 10 ms; always clear
    /// `CMPL_TMOUT_RESEND`. The version-2 path writes PCIe
    /// `DEVICE_CONTROL2` through configuration space (see
    /// [`crate::ctrl::Controller::init_pci`]); this returns whether it is
    /// needed.
    pub fn set_pcie_completion_timeout<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> bool {
        let mut gcr = hw.read(GCR);
        let mut need_cfg_write = false;
        if gcr.get(Gcr::CMPL_TMOUT) == 0 {
            if gcr.is_set(Gcr::CAP_VER2) {
                need_cfg_write = true;
            } else {
                gcr = gcr.with(Gcr::CMPL_TMOUT, 1); // E1000_GCR_CMPL_TMOUT_10ms
            }
        }
        hw.write(GCR, gcr.without(Gcr::CMPL_TMOUT_RESEND));
        need_cfg_write
    }

    /// `igb_id_led_init()`: derive the LED modes from NVM word 4 (already
    /// defaulted by [`crate::nvm::led_default_for`]).
    pub fn id_led_init<H: Sleep + Diag + ?Sized, M: Mmio>(&mut self, hw: &Hw<'_, H, M>, data: u16) {
        let default = hw.read(LEDCTL);
        let (mode1, mode2) = id_led_modes(default, data);
        self.ledctl = LedCtl {
            default,
            mode1,
            mode2,
        };
    }

    /// `igb_led_on()`: copper parts use mode 2.
    pub fn led_on<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        if self.media == MediaType::Copper {
            hw.write(LEDCTL, self.ledctl.mode2);
        }
    }

    /// `igb_led_off()`: copper parts use mode 1.
    pub fn led_off<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        if self.media == MediaType::Copper {
            hw.write(LEDCTL, self.ledctl.mode1);
        }
    }

    /// `igb_cleanup_led()`.
    pub fn cleanup_led<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        hw.write(LEDCTL, self.ledctl.default);
    }

    /// `igb_clear_hw_cntrs_82575()`: read every clear-on-read counter
    /// ("It is important that we do this after we have tried to establish
    /// link because the symbol error count will increment wildly if there
    /// is no link"). `SCVPC` only on serdes/SGMII.
    pub fn clear_hw_cntrs<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sgmii_active: bool,
    ) {
        intel_eth::stats::read_clear(hw.regs, intel_eth::stats::BASE);
        intel_eth::stats::read_clear(hw.regs, intel_eth::stats::EXTRA_82575);
        if self.media == MediaType::InternalSerdes || sgmii_active {
            let _ = hw.read(hw::Reg::<u32>::new(intel_eth::stats::SCVPC));
        }
    }
}

/// `igb_rar_set_index()`'s pool bits: 82575/I210 take the pool *number*
/// in the `POOL` field (`E1000_RAH_POOL_1 * queue`), everything else a
/// one-hot bitmap (`E1000_RAH_POOL_1 << queue`).
#[inline]
#[must_use]
pub const fn rah_with_pool(mac: MacType, rah: Rah, pool: u8) -> Rah {
    let p = pool as u32 & 7;
    match mac {
        MacType::I82575 | MacType::I210 => rah.with(Rah::POOL, p),
        _ => rah.with(Rah::POOL, 1 << p),
    }
}

/// `igb_hash_mc_addr()` for `mta_reg_count` 128 (a 4096-bit vector):
/// 12 bits of the address selected by `mc_filter_type` (`RCTL.MO`).
#[inline]
#[must_use]
pub const fn mc_hash(addr: &[u8; 6], mc_filter_type: u32) -> u32 {
    mc_hash_bits(addr, mc_filter_type, MTA_REG_COUNT as u16)
}

/// `igb_get_speed_and_duplex_copper()`: `STATUS.SPEED`/`FD`. On an I354
/// 2.5 Gb SKU (`STATUS.2P5_SKU` without `2P5_SKU_OVER`) a 1000 reading is
/// really 2500.
#[inline]
#[must_use]
pub fn speed_duplex_from_status(status: Status, mac: MacType) -> (Speed, Duplex) {
    let speed = match status.get(Status::SPEED) {
        0 => Speed::M10,
        1 => Speed::M100,
        _ => {
            if mac == MacType::I354
                && status.is_set(Status::SKU_2P5)
                && !status.is_set(Status::SKU_2P5_OVER)
            {
                Speed::M2500
            } else {
                Speed::M1000
            }
        }
    };
    let duplex = if status.is_set(Status::FD) {
        Duplex::Full
    } else {
        Duplex::Half
    };
    (speed, duplex)
}

/// `igb_reset()`'s flow control thresholds for a packet buffer of `pba`
/// KiB and `max_frame_size`: "the full Rx FIFO size minus one full Tx plus
/// one full Rx frame", 16-byte granularity, low water 16 below.
#[inline]
#[must_use]
pub const fn fc_thresholds(pba_kb: u32, max_frame_size: u32) -> (u32, u32) {
    let hwm = (pba_kb << 10).saturating_sub(max_frame_size + val::MAX_JUMBO_FRAME_SIZE);
    let high = hwm & 0xFFFF_FFF0;
    (high, high.saturating_sub(16))
}

/// `igb_reset()`'s 82575 packet buffer repartition: take Tx space from
/// the Rx allocation `pba` (KiB) when two frames of `max_frame_size`
/// would not fit, but never below one jumbo frame.
#[inline]
#[must_use]
pub const fn pba_82575(pba_kb: u32, current_tx_kb: u32, max_frame_size: u32) -> u32 {
    let min_rx_space = val::MAX_JUMBO_FRAME_SIZE.div_ceil(1024);
    // The Tx FIFO also stores 16 bytes of information about the Tx but
    // don't include Ethernet FCS because hardware appends it.
    let min_tx_space = (max_frame_size + 16 - 4).div_ceil(512);
    let needed_tx_space = min_tx_space.wrapping_sub(current_tx_kb);
    let mut pba = pba_kb;
    if needed_tx_space < pba {
        pba -= needed_tx_space;
        if pba < min_rx_space {
            pba = min_rx_space;
        }
    }
    pba
}

/// `e1000_82580_rxpbs_table` lookup (`igb_rxpbs_adjust_82580()`): the Rx
/// packet buffer size in KiB for an `RXPBS` encoding.
#[inline]
#[must_use]
pub const fn rxpbs_adjust_82580(data: u32) -> u16 {
    const TABLE: [u16; 11] = [36, 72, 144, 1, 2, 4, 8, 16, 35, 70, 140];
    if (data as usize) < TABLE.len() {
        TABLE[data as usize]
    } else {
        0
    }
}

/// `igb_reset()`'s packet buffer size (KiB) per MAC: the 82580 table, the
/// 82576 `RXPBS` low 7 bits, 34 KiB elsewhere.
#[inline]
#[must_use]
pub const fn pba_for(mac: MacType, rxpbs: u32) -> u32 {
    match mac {
        MacType::I350 | MacType::I354 | MacType::I82580 => rxpbs_adjust_82580(rxpbs & 0xF) as u32,
        MacType::I82576 => rxpbs & 0x7F,
        _ => val::PBA_34K,
    }
}

/// `igb_id_led_init()`: `(ledctl_mode1, ledctl_mode2)` from the default
/// `LEDCTL` and NVM word 4.
#[inline]
#[must_use]
pub const fn id_led_modes(ledctl_default: u32, data: u16) -> (u32, u32) {
    let ledctl_mask = 0xFF;
    let on = val::LEDCTL_MODE_LED_ON;
    let off = val::LEDCTL_MODE_LED_OFF;
    let mut mode1 = ledctl_default;
    let mut mode2 = ledctl_default;
    let mut i = 0;
    while i < 4 {
        let temp = (data >> (i << 2)) & 0xF;
        let sh = i << 3;
        match temp {
            // ID_LED_ON1_DEF2, ON1_ON2, ON1_OFF2
            0x4..=0x6 => mode1 = (mode1 & !(ledctl_mask << sh)) | (on << sh),
            // ID_LED_OFF1_DEF2, OFF1_ON2, OFF1_OFF2
            0x7..=0x9 => mode1 = (mode1 & !(ledctl_mask << sh)) | (off << sh),
            _ => {}
        }
        match temp {
            // ID_LED_DEF1_ON2, ON1_ON2, OFF1_ON2
            0x2 | 0x5 | 0x8 => mode2 = (mode2 & !(ledctl_mask << sh)) | (on << sh),
            // ID_LED_DEF1_OFF2, ON1_OFF2, OFF1_OFF2
            0x3 | 0x6 | 0x9 => mode2 = (mode2 & !(ledctl_mask << sh)) | (off << sh),
            _ => {}
        }
        i += 1;
    }
    (mode1, mode2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn hashes_match_the_linux_comment() {
        let a = [0x01, 0xAA, 0x00, 0x12, 0x34, 0x56];
        assert_eq!(mc_hash(&a, 0), 0x563);
        assert_eq!(mc_hash(&a, 1), 0xAC6);
        // Linux's comment says 0x163 for case 2; its own formula gives
        // ((0x34 >> 2) | (0x56 << 6)) & 0xFFF = 0x58D, which is what the
        // hardware computes (the comment drops a bit of 0x56 << 6).
        assert_eq!(mc_hash(&a, 2), 0x58D);
        assert_eq!(mc_hash(&a, 3), 0x634);
        assert_eq!(vfta_index(4095), (127, 1 << 31));
        assert_eq!(vfta_index(33), (1, 2));
        let (lo, hi) = rar_words(&[1, 2, 3, 4, 5, 6]);
        assert_eq!((lo, hi.0), (0x0403_0201, 0x8000_0605));
        assert_eq!(rar_words(&[0; 6]).1.0, 0);
        assert_eq!(rah_with_pool(MacType::I82576, Rah(0), 3).get(Rah::POOL), 8);
        assert_eq!(rah_with_pool(MacType::I82575, Rah(0), 3).get(Rah::POOL), 3);
    }

    #[test]
    fn fc_and_pba_arithmetic() {
        // igb_reset() with the QEMU 82576: RXPBS = 0x40 -> 64 KiB; mtu 1500.
        assert_eq!(pba_for(MacType::I82576, 0x40), 64);
        let (h, l) = fc_thresholds(64, 1522);
        assert_eq!(h, (65536 - 1522 - 0x2600) & !0xF);
        assert_eq!(l, h - 16);
        assert_eq!(pba_for(MacType::I82580, 0), 36);
        assert_eq!(pba_for(MacType::I350, 2), 144);
        assert_eq!(pba_for(MacType::I210, 0x99), 0x22);
        assert_eq!(rxpbs_adjust_82580(11), 0);
        // 82575: 34 KiB Rx, Tx currently 20 KiB (PBA >> 16), 1522-byte frames.
        assert_eq!(pba_82575(34, 20, 1522), 34);
        assert_eq!(pba_82575(34, 0, 9234), 34 - 19);
        assert_eq!(
            speed_duplex_from_status(Status(0x83), MacType::I82576),
            (Speed::M1000, Duplex::Full)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x40), MacType::I82576),
            (Speed::M100, Duplex::Half)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x80 | 0x1000), MacType::I354),
            (Speed::M2500, Duplex::Half)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x80 | 0x3000), MacType::I354),
            (Speed::M1000, Duplex::Half)
        );
        // id_led_init with ID_LED_DEFAULT (0x8911): LED0 off/on, LED1 off/off...
        let (m1, m2) = id_led_modes(0x0706_0302, 0x8911);
        assert_eq!(m1 & 0xFF, 0x02); // DEF1
        assert_eq!(m2 & 0xFF, 0x02);
        assert_eq!((m1 >> 16) & 0xFF, 0xF); // OFF1 in nibble 2 (0x9)
        assert_eq!((m2 >> 16) & 0xFF, 0xF);
        assert_eq!((m1 >> 24) & 0xFF, 0xF); // OFF1_ON2 (0x8)
        assert_eq!((m2 >> 24) & 0xFF, 0xE);
    }

    proptest! {
        #[test]
        fn mc_hash_in_range(addr: [u8; 6], ty in 0u32..4) {
            prop_assert!(mc_hash(&addr, ty) < 4096);
        }
    }
}
