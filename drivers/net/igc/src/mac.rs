//! The MAC: receive address and multicast filters, flow control (the
//! thresholds, the registers and the IEEE pause resolution), speed and
//! duplex with the I225's 2.5 Gb/s bit, PCIe master disable, auto-read
//! wait, collision distance, the clear-on-read counters, manageability
//! pass-through (Linux `igc_mac.c`: `igc_disable_pcie_master()`,
//! `igc_init_rx_addrs()`, `igc_set_fc_watermarks()`, `igc_setup_link()`,
//! `igc_force_mac_fc()`, `igc_clear_hw_cntrs_base()`, `igc_rar_set()`,
//! `igc_config_collision_dist()`, `igc_config_fc_after_link_up()`,
//! `igc_get_auto_rd_done()`, `igc_get_speed_and_duplex_copper()`,
//! `igc_enable_mng_pass_thru()`, `igc_hash_mc_addr()`,
//! `igc_update_mc_addr_list()`; `igc_main.c` `igc_reset()`,
//! `igc_set_mac_filter_hw()`, `igc_clear_mac_filter_hw()`).
//!
//! The pure parts (hash, pause resolution, thresholds) are the igb ones
//! (`igb::mac`) re-derived from the igc source; they are the same
//! functions there and here.
//!
//! The pure parts shared with igb and e1000e are `intel-eth`'s (receive
//! address words, the multicast hash and table, the flow-control state and
//! watermarks); the IEEE pause resolution, link speed and duplex are
//! `eth`'s. What remains here is igc's: the 2.5 Gb/s status decode, the
//! I225 MAC filters with queue steering, the thresholds for its packet
//! buffer, and manageability pass-through.

use eth::pause;
use hw::{Diag, Mmio, Sleep, log, wait};
use intel_eth::filters::{self, rar_words};

pub use eth::link::{Duplex, Speed};
pub use eth::pause::FcMode;
pub use intel_eth::fc::FlowControl;

use crate::ctx::Hw;
use crate::error::{Error, Invalid, Wait};
use crate::phy::ForcedSpeedDuplex;
use crate::regs::{
    CTRL, Ctrl, EECD, Eecd, FCAH, FCAL, FCRTH, FCRTL, FCT, FCTTV, MTA_REG_COUNT, Manc, RAR_ENTRIES,
    Rah, STATUS, Status, TCTL, Tctl, mta, rah, ral, stats, val,
};

/// `igc_get_speed_and_duplex_copper()`: "For I225, STATUS will indicate
/// 1G speed in both 1 Gbps and 2.5 Gbps link modes. An additional bit is
/// used to differentiate between 1 Gbps and 2.5 Gbps."
#[inline]
#[must_use]
pub const fn speed_duplex_from_status(status: Status) -> (Speed, Duplex) {
    let speed = if status.is_set(Status::SPEED_1000) {
        if status.is_set(Status::SPEED_2500) {
            Speed::M2500
        } else {
            Speed::M1000
        }
    } else if status.is_set(Status::SPEED_100) {
        Speed::M100
    } else {
        Speed::M10
    };
    let duplex = if status.is_set(Status::FD) {
        Duplex::Full
    } else {
        Duplex::Half
    };
    (speed, duplex)
}

/// Which address field a MAC filter matches (`enum igc_mac_filter_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilterType {
    /// Destination address (`IGC_MAC_FILTER_TYPE_DST`).
    Dst,
    /// Source address (`IGC_MAC_FILTER_TYPE_SRC`, `RAH.ASEL = 1`).
    Src,
}

/// `igc_set_mac_filter_hw()`'s words: always `AV`, `ASEL` for a source
/// filter, `QSEL | QSEL_ENABLE` when steering to a queue.
#[inline]
#[must_use]
pub const fn mac_filter_words(addr: &[u8; 6], ty: FilterType, queue: Option<u8>) -> (u32, Rah) {
    let (lo, hi) = rar_words(addr);
    let mut h = Rah(hi.0 & 0xFFFF);
    if matches!(ty, FilterType::Src) {
        h = h.with(Rah::ASEL, 1);
    }
    if let Some(q) = queue {
        h = h.with(Rah::QSEL, q as u32 & 3).with(Rah::QSEL_ENABLE, 1);
    }
    (lo, h.with(Rah::AV, 1))
}

/// `igc_force_mac_fc()`'s `CTRL`: `TFCE`/`RFCE` from the mode.
#[inline]
#[must_use]
pub const fn fc_ctrl(ctrl: Ctrl, mode: FcMode) -> Ctrl {
    ctrl.without(Ctrl::TFCE)
        .without(Ctrl::RFCE)
        .with(Ctrl::RFCE, mode.rx_pause() as u32)
        .with(Ctrl::TFCE, mode.tx_pause() as u32)
}

/// `igc_reset()`'s thresholds for a packet buffer of `pba_kb` KiB: "the
/// full Rx FIFO size minus one full Tx plus one full Rx frame"
/// (`(pba << 10) - (max_frame_size + MAX_JUMBO_FRAME_SIZE)`), 16-byte
/// granularity, low water 16 below. Returns `(high, low)`.
#[inline]
#[must_use]
pub const fn fc_thresholds(pba_kb: u32, max_frame_size: u32) -> (u32, u32) {
    let hwm = (pba_kb << 10).saturating_sub(max_frame_size + val::MAX_JUMBO_FRAME_SIZE);
    let high = hwm & 0xFFFF_FFF0;
    (high, high.saturating_sub(16))
}

/// `igc_enable_mng_pass_thru()` over its inputs. `asf_firmware_present`
/// and `arc_subsystem_valid` are never set by Linux's igc, so with
/// Linux's defaults this is always false.
#[inline]
#[must_use]
pub const fn mng_pass_thru(
    asf_firmware_present: bool,
    arc_subsystem_valid: bool,
    manc: Manc,
    fwsm: u32,
    factps: u32,
) -> bool {
    if !asf_firmware_present || !manc.is_set(Manc::RCV_TCO_EN) {
        return false;
    }
    if arc_subsystem_valid {
        factps & val::FACTPS_MNGCG == 0 && fwsm & val::FWSM_MODE_MASK == val::FWSM_MODE_PT
    } else {
        manc.is_set(Manc::SMBUS_EN) && !manc.is_set(Manc::ASF_EN)
    }
}

/// The MAC's software state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mac {
    /// The station address in use (`mac.addr`).
    pub addr: [u8; 6],
    /// The address the NVM gave (`mac.perm_addr`).
    pub perm_addr: [u8; 6],
    /// `RCTL.MO` (`mc_filter_type`, 0).
    pub mc_filter_type: u32,
    /// Flow control.
    pub fc: FlowControl,
    /// Autonegotiate (`mac.autoneg_enabled`).
    pub autoneg: bool,
    /// Forced speed/duplex when not autonegotiating.
    pub forced_speed_duplex: ForcedSpeedDuplex,
    /// Look at the PHY on the next link check (`get_link_status`).
    pub get_link_status: bool,
    /// `mac.asf_firmware_present` (never set by Linux's igc).
    pub asf_firmware_present: bool,
    /// `mac.arc_subsystem_valid` (never set by Linux's igc).
    pub arc_subsystem_valid: bool,
}

impl Default for Mac {
    fn default() -> Self {
        Self::new()
    }
}

impl Mac {
    /// `igc_probe()`'s link defaults: autoneg on, flow control from
    /// `Default`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            addr: [0; 6],
            perm_addr: [0; 6],
            mc_filter_type: 0,
            fc: FlowControl::LINUX,
            autoneg: true,
            forced_speed_duplex: ForcedSpeedDuplex::Full100,
            get_link_status: false,
            asf_firmware_present: false,
            arc_subsystem_valid: false,
        }
    }

    /// `igc_rar_set()`: `RAL`, flush, `RAH`, flush ("Some bridges will
    /// combine consecutive 32-bit writes into a single burst write, which
    /// will malfunction on some parts").
    pub fn rar_set<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        addr: &[u8; 6],
        index: usize,
    ) -> Result<(), Error> {
        if index >= RAR_ENTRIES {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = rar_words(addr);
        let hi = Rah(hi.0);
        hw.write(ral(index), lo);
        hw.flush();
        hw.write(rah(index), hi);
        hw.flush();
        Ok(())
    }

    /// `igc_set_mac_filter_hw()` (no flushes, unlike `rar_set`).
    pub fn set_mac_filter<M: Mmio>(
        regs: &M,
        index: usize,
        ty: FilterType,
        addr: &[u8; 6],
        queue: Option<u8>,
    ) -> Result<(), Error> {
        if index >= RAR_ENTRIES {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = mac_filter_words(addr, ty, queue);
        regs.write(ral(index), lo);
        regs.write(rah(index), hi);
        Ok(())
    }

    /// `igc_clear_mac_filter_hw()`.
    pub fn clear_mac_filter<M: Mmio>(regs: &M, index: usize) -> Result<(), Error> {
        if index >= RAR_ENTRIES {
            return Err(Invalid::RarIndex(index).into());
        }
        regs.write(ral(index), 0);
        regs.write(rah(index), Rah(0));
        Ok(())
    }

    /// `igc_init_rx_addrs()`: our address in `RAR[0]`, zeros in the rest.
    pub fn init_rx_addrs<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        let _ = Self::rar_set(hw, &self.addr, 0);
        for i in 1..RAR_ENTRIES {
            let _ = Self::rar_set(hw, &[0; 6], i);
        }
    }

    /// `igc_update_mc_addr_list()`: rebuild the shadow from `addrs` and
    /// write the whole table, highest register first.
    pub fn update_mc_addr_list<M: Mmio>(&self, regs: &M, addrs: &[[u8; 6]]) {
        let shadow = filters::mta_shadow(addrs, self.mc_filter_type, MTA_REG_COUNT as u16);
        filters::write_mta(regs, &shadow);
    }

    /// `igc_init_hw_base()`: "Zero out the Multicast HASH table".
    pub fn clear_mta<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
        for i in 0..MTA_REG_COUNT {
            hw.write(mta(i), 0);
        }
    }

    /// `STATUS` speed and duplex.
    pub fn get_speed_and_duplex<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> (Speed, Duplex) {
        speed_duplex_from_status(hw.read(STATUS))
    }

    /// `igc_config_collision_dist()`.
    pub fn config_collision_dist<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
        hw.modify(TCTL, |t| t.with(Tctl::COLD, val::COLLISION_DISTANCE));
        hw.flush();
    }

    /// `igc_force_mac_fc()`.
    pub fn force_mac_fc<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        hw.write(CTRL, fc_ctrl(hw.read(CTRL), self.fc.current));
    }

    /// `igc_setup_link()`'s tail: the pause address, type and timer, and
    /// `igc_set_fc_watermarks()`.
    pub fn init_fc_regs<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>) {
        hw.write(FCT, val::FLOW_CONTROL_TYPE);
        hw.write(FCAH, val::FLOW_CONTROL_ADDRESS_HIGH);
        hw.write(FCAL, val::FLOW_CONTROL_ADDRESS_LOW);
        hw.write(FCTTV, u32::from(self.fc.pause_time));
        let (l, h) = self.fc.watermark_regs();
        hw.write(FCRTL, l);
        hw.write(FCRTH, h);
    }

    /// `igc_disable_pcie_master()`: set `GIO_MASTER_DISABLE` and wait for
    /// `GIO_MASTER_ENABLE` to clear.
    pub async fn disable_pcie_master<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        hw.modify(CTRL, |c| c.with(Ctrl::GIO_MASTER_DISABLE, 1));
        let t = hw.t;
        wait::bit(
            hw.hal,
            Wait::MasterDisable,
            hw.regs,
            STATUS,
            Status::GIO_MASTER_ENABLE,
            false,
            t.master_disable,
        )
        .await?;
        Ok(())
    }

    /// `igc_get_auto_rd_done()`.
    pub async fn get_auto_rd_done<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        let t = hw.t;
        wait::bit(
            hw.hal,
            Wait::AutoReadDone,
            hw.regs,
            EECD,
            Eecd::AUTO_RD,
            true,
            t.auto_rd,
        )
        .await?;
        Ok(())
    }

    /// `igc_clear_hw_cntrs_base()`: read every counter once.
    pub fn clear_hw_cntrs<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
        for off in stats::CLEAR_ORDER.iter().chain(stats::CLEAR_TAIL.iter()) {
            let _ = hw.regs.read32(*off);
        }
    }

    /// `igc_config_fc_after_link_up()`'s decision once the PHY registers
    /// are read: forced links resolve to `None` at half duplex and keep
    /// the mode otherwise; autonegotiated ones resolve the pause bits and
    /// drop to `None` at half duplex. `None` (no decision) when autoneg
    /// has not completed: Linux returns without forcing anything.
    pub fn resolve_after_link_up(
        &mut self,
        an_complete: bool,
        adv: u16,
        lpa: u16,
        duplex: Duplex,
    ) -> Option<FcMode> {
        if !self.autoneg {
            if self.forced_speed_duplex.is_half() {
                self.fc.current = FcMode::None;
            }
            return Some(self.fc.current);
        }
        if !an_complete {
            return None;
        }
        let requested = self.fc.requested.unwrap_or(FcMode::Full);
        let mut m = pause::resolve(requested, self.fc.strict_ieee, adv, lpa);
        if duplex == Duplex::Half {
            m = FcMode::None;
        }
        self.fc.current = m;
        Some(m)
    }

    /// Log the resolution as Linux does.
    pub fn log_fc<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, m: FcMode) {
        log!(hw.hal, Debug, "Flow Control = {m:?}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speed_duplex_and_fc() {
        let s = |b: u32| speed_duplex_from_status(Status(b));
        assert_eq!(s(0x0040_0083), (Speed::M2500, Duplex::Full));
        assert_eq!(s(0x83), (Speed::M1000, Duplex::Full));
        assert_eq!(s(0x42), (Speed::M100, Duplex::Half));
        assert_eq!(
            s(0x0040_0003),
            (Speed::M10, Duplex::Full),
            "2500 bit alone means nothing"
        );
        assert_eq!(fc_ctrl(Ctrl(0), FcMode::Full).0, 0x1800_0000);
        assert_eq!(fc_ctrl(Ctrl(u32::MAX), FcMode::None).0, !0x1800_0000);
        // igc_reset(): PBA 34K, 1522-byte frames.
        assert_eq!(fc_thresholds(val::PBA_34K, 1522), (23552, 23536));
    }

    #[test]
    fn filters_and_pass_through() {
        let a = [0x52, 0x54, 0x00, 0x12, 0x34, 0x56];
        let (_, h) = mac_filter_words(&a, FilterType::Src, Some(2));
        assert_eq!(h.0, 0x8000_5634 | (1 << 16) | (2 << 18) | (1 << 28));
        assert!(
            mac_filter_words(&[0; 6], FilterType::Dst, None)
                .1
                .is_set(Rah::AV)
        );
        let manc = Manc(0).with(Manc::RCV_TCO_EN, 1).with(Manc::SMBUS_EN, 1);
        assert!(!mng_pass_thru(false, false, manc, 0, 0), "Linux defaults");
        assert!(mng_pass_thru(true, false, manc, 0, 0));
        assert!(mng_pass_thru(true, true, manc, val::FWSM_MODE_PT, 0));
        assert!(!mng_pass_thru(
            true,
            true,
            manc,
            val::FWSM_MODE_PT,
            val::FACTPS_MNGCG
        ));
        let mut m = Mac::new();
        m.fc.requested = Some(FcMode::Full);
        assert_eq!(m.resolve_after_link_up(false, 0, 0, Duplex::Full), None);
        assert_eq!(
            m.resolve_after_link_up(true, 0xC00, 0xC00, Duplex::Half),
            Some(FcMode::None)
        );
        m.autoneg = false;
        m.fc.current = FcMode::Full;
        m.forced_speed_duplex = ForcedSpeedDuplex::Half100;
        assert_eq!(
            m.resolve_after_link_up(false, 0, 0, Duplex::Half),
            Some(FcMode::None)
        );
    }
}
