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
//! (`pure_igb::mac`) re-derived from the igc source; they are the same
//! functions there and here.

use pure_hw::{Hal, Mmio, log};

use crate::error::{Error, Invalid, Wait};
use crate::hw::Hw;
use crate::phy::{ForcedSpeedDuplex, mii};
use crate::regs::{
    CTRL, Ctrl, EECD, Eecd, FCAH, FCAL, FCRTH, FCRTL, FCT, FCTTV, MTA_REG_COUNT, Manc, RAR_ENTRIES,
    Rah, STATUS, Status, TCTL, Tctl, mta, rah, ral, stats, val,
};

/// Flow control mode (`enum igc_fc_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FcMode {
    /// Neither direction.
    None,
    /// Receive pause frames only.
    RxPause,
    /// Transmit pause frames only.
    TxPause,
    /// Both.
    Full,
    /// Unresolved; `igc_setup_link()` turns it into `Full` (igb reads the
    /// NVM here; igc does not).
    #[default]
    Default,
}

impl FcMode {
    /// Does this mode send pause frames (`CTRL.TFCE`, the watermarks)?
    #[must_use]
    pub const fn tx_pause(self) -> bool {
        matches!(self, Self::TxPause | Self::Full)
    }
    /// Does this mode honour pause frames (`CTRL.RFCE`)?
    #[must_use]
    pub const fn rx_pause(self) -> bool {
        matches!(self, Self::RxPause | Self::Full)
    }
}

/// `struct igc_fc_info`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlowControl {
    /// `FCRTH`, bytes (16-byte granularity).
    pub high_water: u32,
    /// `FCRTL`, bytes.
    pub low_water: u32,
    /// `FCTTV`.
    pub pause_time: u16,
    /// Set `FCRTL.XONE`.
    pub send_xon: bool,
    /// Resolve strictly per IEEE.
    pub strict_ieee: bool,
    /// What is in effect.
    pub current_mode: FcMode,
    /// What was asked for.
    pub requested_mode: FcMode,
}

impl Default for FlowControl {
    fn default() -> Self {
        Self {
            high_water: 0,
            low_water: 0,
            pause_time: 0xFFFF,
            send_xon: true,
            strict_ieee: false,
            current_mode: FcMode::Default,
            requested_mode: FcMode::Default,
        }
    }
}

/// Link speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Speed {
    /// 10 Mb/s.
    S10,
    /// 100 Mb/s.
    S100,
    /// 1000 Mb/s.
    S1000,
    /// 2500 Mb/s.
    S2500,
}

impl Speed {
    /// Megabits per second (`SPEED_*`).
    #[must_use]
    pub const fn mbps(self) -> u32 {
        match self {
            Self::S10 => 10,
            Self::S100 => 100,
            Self::S1000 => 1000,
            Self::S2500 => 2500,
        }
    }
}

/// Duplex.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Duplex {
    /// `HALF_DUPLEX`.
    Half,
    /// `FULL_DUPLEX`.
    Full,
}

/// `igc_get_speed_and_duplex_copper()`: "For I225, STATUS will indicate
/// 1G speed in both 1 Gbps and 2.5 Gbps link modes. An additional bit is
/// used to differentiate between 1 Gbps and 2.5 Gbps."
#[inline]
#[must_use]
pub const fn speed_duplex_from_status(status: Status) -> (Speed, Duplex) {
    let speed = if status.is_set(Status::SPEED_1000) {
        if status.is_set(Status::SPEED_2500) {
            Speed::S2500
        } else {
            Speed::S1000
        }
    } else if status.is_set(Status::SPEED_100) {
        Speed::S100
    } else {
        Speed::S10
    };
    let duplex = if status.is_set(Status::FD) {
        Duplex::Full
    } else {
        Duplex::Half
    };
    (speed, duplex)
}

/// `igc_rar_set()`'s words: `RAL` and `RAH` with `AV` unless the address
/// is zero ("If MAC address zero, no need to set the AV bit").
#[inline]
#[must_use]
pub const fn rar_words(addr: &[u8; 6]) -> (u32, Rah) {
    let lo =
        addr[0] as u32 | (addr[1] as u32) << 8 | (addr[2] as u32) << 16 | (addr[3] as u32) << 24;
    let hi = addr[4] as u32 | (addr[5] as u32) << 8;
    let av = if lo != 0 || hi != 0 { 1 } else { 0 };
    (lo, Rah(hi).with(Rah::AV, av))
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

/// `igc_hash_mc_addr()` for 128 `MTA` registers (a 4096-bit vector): 12
/// bits of the address chosen by `mc_filter_type` (`RCTL.MO`). Linux's
/// worked example: `01:AA:00:12:34:56` hashes to `0x563`, `0xAC6` and
/// `0x634` for types 0, 1 and 3 (the comment's `0x163` for type 2 is a
/// slip: the formula gives `0x58D`).
#[inline]
#[must_use]
pub const fn mc_hash(addr: &[u8; 6], mc_filter_type: u32) -> u32 {
    let hash_mask: u32 = (MTA_REG_COUNT as u32 * 32) - 1;
    // "bit_shift is the number of left-shifts where 0xFF would still fall
    // within the hash mask": 4 for 0xFFF.
    let mut bit_shift: u32 = 0;
    while hash_mask >> bit_shift != 0xFF && bit_shift < 8 {
        bit_shift += 1;
    }
    bit_shift += match mc_filter_type & 3 {
        1 => 1,
        2 => 2,
        3 => 4,
        _ => 0,
    };
    hash_mask & (((addr[4] as u32) >> (8 - bit_shift)) | ((addr[5] as u32) << bit_shift))
}

/// The `MTA` register and bit a hash selects (`hash_reg`, `hash_bit`).
#[inline]
#[must_use]
pub const fn mta_slot(hash: u32) -> (usize, u32) {
    (
        ((hash >> 5) as usize) & (MTA_REG_COUNT - 1),
        1 << (hash & 0x1F),
    )
}

/// `NWAY_AR_PAUSE` / `NWAY_LPAR_PAUSE`.
pub const NWAY_PAUSE: u16 = mii::AR_PAUSE;
/// `NWAY_AR_ASM_DIR` / `NWAY_LPAR_ASM_DIR`.
pub const NWAY_ASM_DIR: u16 = mii::AR_ASM_DIR;

/// The IEEE 802.3 pause resolution of `igc_config_fc_after_link_up()`:
/// our advertisement `adv` (register 4) against the partner's `lpa`
/// (register 5), with Linux's two deviations (a `RxPause` request that
/// had to advertise full is trimmed back; a partner advertising nothing
/// still gets Rx pause unless `strict_ieee` or we asked for none/tx).
#[inline]
#[must_use]
pub const fn resolve_fc(requested: FcMode, strict_ieee: bool, adv: u16, lpa: u16) -> FcMode {
    let adv_pause = adv & NWAY_PAUSE != 0;
    let adv_asm = adv & NWAY_ASM_DIR != 0;
    let lp_pause = lpa & NWAY_PAUSE != 0;
    let lp_asm = lpa & NWAY_ASM_DIR != 0;
    if adv_pause && lp_pause {
        if matches!(requested, FcMode::Full) {
            FcMode::Full
        } else {
            FcMode::RxPause
        }
    } else if !adv_pause && adv_asm && lp_pause && lp_asm {
        FcMode::TxPause
    } else if adv_pause && adv_asm && !lp_pause && lp_asm {
        FcMode::RxPause
    } else if matches!(requested, FcMode::None | FcMode::TxPause) || strict_ieee {
        FcMode::None
    } else {
        FcMode::RxPause
    }
}

/// `igc_force_mac_fc()`'s `CTRL`: `TFCE`/`RFCE` from the mode;
/// `Default` is `-IGC_ERR_CONFIG`.
#[inline]
pub const fn fc_ctrl(ctrl: Ctrl, mode: FcMode) -> Result<Ctrl, Error> {
    let c = ctrl.without(Ctrl::TFCE).without(Ctrl::RFCE);
    match mode {
        FcMode::None => Ok(c),
        FcMode::RxPause => Ok(c.with(Ctrl::RFCE, 1)),
        FcMode::TxPause => Ok(c.with(Ctrl::TFCE, 1)),
        FcMode::Full => Ok(c.with(Ctrl::RFCE, 1).with(Ctrl::TFCE, 1)),
        FcMode::Default => Err(Error::Config("Flow control param set incorrectly")),
    }
}

/// `igc_set_fc_watermarks()`: `(FCRTL, FCRTH)`, zero unless we send pause
/// frames.
#[inline]
#[must_use]
pub const fn fc_watermark_regs(fc: &FlowControl) -> (u32, u32) {
    if fc.current_mode.tx_pause() {
        let mut l = fc.low_water;
        if fc.send_xon {
            l |= val::FCRTL_XONE;
        }
        (l, fc.high_water)
    } else {
        (0, 0)
    }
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
            fc: FlowControl {
                high_water: 0,
                low_water: 0,
                pause_time: 0xFFFF,
                send_xon: true,
                strict_ieee: false,
                current_mode: FcMode::Default,
                requested_mode: FcMode::Default,
            },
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
    pub fn rar_set<H: Hal>(hw: &Hw<'_, H>, addr: &[u8; 6], index: usize) -> Result<(), Error> {
        if index >= RAR_ENTRIES {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = rar_words(addr);
        hw.write(ral(index), lo);
        hw.flush();
        hw.write(rah(index), hi);
        hw.flush();
        Ok(())
    }

    /// `igc_set_mac_filter_hw()` (no flushes, unlike `rar_set`).
    pub fn set_mac_filter<H: Hal>(
        hw: &Hw<'_, H>,
        index: usize,
        ty: FilterType,
        addr: &[u8; 6],
        queue: Option<u8>,
    ) -> Result<(), Error> {
        if index >= RAR_ENTRIES {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = mac_filter_words(addr, ty, queue);
        hw.write(ral(index), lo);
        hw.write(rah(index), hi);
        Ok(())
    }

    /// `igc_clear_mac_filter_hw()`.
    pub fn clear_mac_filter<H: Hal>(hw: &Hw<'_, H>, index: usize) -> Result<(), Error> {
        if index >= RAR_ENTRIES {
            return Err(Invalid::RarIndex(index).into());
        }
        hw.write(ral(index), 0);
        hw.write(rah(index), Rah(0));
        Ok(())
    }

    /// `igc_init_rx_addrs()`: our address in `RAR[0]`, zeros in the rest.
    pub fn init_rx_addrs<H: Hal>(&self, hw: &Hw<'_, H>) {
        let _ = Self::rar_set(hw, &self.addr, 0);
        for i in 1..RAR_ENTRIES {
            let _ = Self::rar_set(hw, &[0; 6], i);
        }
    }

    /// `igc_update_mc_addr_list()`: rebuild the shadow from `addrs` and
    /// write the whole table, highest register first.
    pub fn update_mc_addr_list<H: Hal>(&self, hw: &Hw<'_, H>, addrs: &[[u8; 6]]) {
        let mut shadow = [0u32; MTA_REG_COUNT];
        for a in addrs {
            let (r, b) = mta_slot(mc_hash(a, self.mc_filter_type));
            shadow[r] |= b;
        }
        for i in (0..MTA_REG_COUNT).rev() {
            hw.write(mta(i), shadow[i]);
        }
        hw.flush();
    }

    /// `igc_init_hw_base()`: "Zero out the Multicast HASH table".
    pub fn clear_mta<H: Hal>(hw: &Hw<'_, H>) {
        for i in 0..MTA_REG_COUNT {
            hw.write(mta(i), 0);
        }
    }

    /// `STATUS` speed and duplex.
    pub fn get_speed_and_duplex<H: Hal>(hw: &Hw<'_, H>) -> (Speed, Duplex) {
        speed_duplex_from_status(hw.read(STATUS))
    }

    /// `igc_config_collision_dist()`.
    pub fn config_collision_dist<H: Hal>(hw: &Hw<'_, H>) {
        hw.modify(TCTL, |t| t.with(Tctl::COLD, val::COLLISION_DISTANCE));
        hw.flush();
    }

    /// `igc_force_mac_fc()`.
    pub fn force_mac_fc<H: Hal>(&self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let c = fc_ctrl(hw.read(CTRL), self.fc.current_mode)?;
        hw.write(CTRL, c);
        Ok(())
    }

    /// `igc_setup_link()`'s tail: the pause address, type and timer, and
    /// `igc_set_fc_watermarks()`.
    pub fn init_fc_regs<H: Hal>(&self, hw: &Hw<'_, H>) {
        hw.write(FCT, val::FLOW_CONTROL_TYPE);
        hw.write(FCAH, val::FLOW_CONTROL_ADDRESS_HIGH);
        hw.write(FCAL, val::FLOW_CONTROL_ADDRESS_LOW);
        hw.write(FCTTV, u32::from(self.fc.pause_time));
        let (l, h) = fc_watermark_regs(&self.fc);
        hw.write(FCRTL, l);
        hw.write(FCRTH, h);
    }

    /// `igc_disable_pcie_master()`: set `GIO_MASTER_DISABLE` and wait for
    /// `GIO_MASTER_ENABLE` to clear.
    pub async fn disable_pcie_master<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        hw.modify(CTRL, |c| c.with(Ctrl::GIO_MASTER_DISABLE, 1));
        let t = hw.t;
        hw.wait_bit(
            Wait::MasterDisable,
            STATUS,
            Status::GIO_MASTER_ENABLE,
            false,
            t.master_disable,
            t.master_disable_poll,
        )
        .await
        .map(|_| ())
    }

    /// `igc_get_auto_rd_done()`.
    pub async fn get_auto_rd_done<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        hw.wait_bit(
            Wait::AutoReadDone,
            EECD,
            Eecd::AUTO_RD,
            true,
            t.auto_rd_done,
            t.auto_rd_poll,
        )
        .await
        .map(|_| ())
    }

    /// `igc_clear_hw_cntrs_base()`: read every counter once.
    pub fn clear_hw_cntrs<H: Hal>(hw: &Hw<'_, H>) {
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
                self.fc.current_mode = FcMode::None;
            }
            return Some(self.fc.current_mode);
        }
        if !an_complete {
            return None;
        }
        let mut m = resolve_fc(self.fc.requested_mode, self.fc.strict_ieee, adv, lpa);
        if duplex == Duplex::Half {
            m = FcMode::None;
        }
        self.fc.current_mode = m;
        Some(m)
    }

    /// Log the resolution as Linux does.
    pub fn log_fc<H: Hal>(hw: &Hw<'_, H>, m: FcMode) {
        log!(hw.hal, Debug, "igc: Flow Control = {m:?}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mc_hash_matches_linux_worked_example() {
        let a = [0x01, 0xAA, 0x00, 0x12, 0x34, 0x56];
        assert_eq!(mc_hash(&a, 0), 0x563);
        assert_eq!(mc_hash(&a, 1), 0xAC6);
        // Linux's comment says 0x163 for type 2; its own formula gives 0x58D.
        assert_eq!(mc_hash(&a, 2), 0x58D);
        assert_eq!(mc_hash(&a, 3), 0x634);
        assert_eq!(mta_slot(0x563), (0x2B, 1 << 3));
    }

    #[test]
    fn speed_duplex_and_fc() {
        let s = |b: u32| speed_duplex_from_status(Status(b));
        assert_eq!(s(0x0040_0083), (Speed::S2500, Duplex::Full));
        assert_eq!(s(0x83), (Speed::S1000, Duplex::Full));
        assert_eq!(s(0x42), (Speed::S100, Duplex::Half));
        assert_eq!(
            s(0x0040_0003),
            (Speed::S10, Duplex::Full),
            "2500 bit alone means nothing"
        );
        assert_eq!(resolve_fc(FcMode::Full, false, 0xC00, 0x400), FcMode::Full);
        assert_eq!(
            resolve_fc(FcMode::RxPause, false, 0xC00, 0x400),
            FcMode::RxPause
        );
        assert_eq!(
            resolve_fc(FcMode::TxPause, false, 0x800, 0xC00),
            FcMode::TxPause
        );
        assert_eq!(
            resolve_fc(FcMode::Full, false, 0xC00, 0x800),
            FcMode::RxPause
        );
        assert_eq!(resolve_fc(FcMode::Full, false, 0xC00, 0), FcMode::RxPause);
        assert_eq!(resolve_fc(FcMode::Full, true, 0xC00, 0), FcMode::None);
        assert_eq!(fc_ctrl(Ctrl(0), FcMode::Full).unwrap().0, 0x1800_0000);
        assert!(fc_ctrl(Ctrl(0), FcMode::Default).is_err());
        // igc_reset(): PBA 34K, 1522-byte frames.
        assert_eq!(fc_thresholds(val::PBA_34K, 1522), (23552, 23536));
        let fc = FlowControl {
            high_water: 23552,
            low_water: 23536,
            current_mode: FcMode::Full,
            ..FlowControl::default()
        };
        assert_eq!(fc_watermark_regs(&fc), (0x5BF0 | 0x8000_0000, 23552));
        let rx_only = FlowControl {
            current_mode: FcMode::RxPause,
            ..fc
        };
        assert_eq!(fc_watermark_regs(&rx_only), (0, 0));
    }

    #[test]
    fn filters_and_pass_through() {
        let a = [0x52, 0x54, 0x00, 0x12, 0x34, 0x56];
        let (lo, hi) = rar_words(&a);
        assert_eq!((lo, hi.0), (0x1200_5452, 0x8000_5634));
        assert_eq!(rar_words(&[0; 6]).1.0, 0);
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
        m.fc.requested_mode = FcMode::Full;
        assert_eq!(m.resolve_after_link_up(false, 0, 0, Duplex::Full), None);
        assert_eq!(
            m.resolve_after_link_up(true, 0xC00, 0xC00, Duplex::Half),
            Some(FcMode::None)
        );
        m.autoneg = false;
        m.fc.current_mode = FcMode::Full;
        m.forced_speed_duplex = ForcedSpeedDuplex::Half100;
        assert_eq!(
            m.resolve_after_link_up(false, 0, 0, Duplex::Half),
            Some(FcMode::None)
        );
    }
}
