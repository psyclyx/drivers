//! The MAC: receive address and multicast filters, VLAN filter table,
//! flow control, speed/duplex, collision distance, PCIe master disable,
//! auto-read-done, LEDs and the clear-on-read counters (Linux
//! `e1000_mac.c`, `e1000_82575.c`, `igb_main.c` `igb_reset()`).
//!
//! The link-setup sequences that drive the PHY live in [`crate::phy`]; the
//! orchestration of reset/init is in [`crate::ctrl`].

use pure_hw::Hal;

use crate::error::{Error, Invalid};
use crate::hw::Hw;
use crate::quirks::{MacType, MediaType};
use crate::regs::{
    self, CTRL, Ctrl, EECD, Eecd, FCRTH, FCRTL, Fcrtl, GCR, Gcr, LEDCTL, MTA_REG_COUNT, Rah,
    STATUS, Status, TCTL, Tctl, UTA_REG_COUNT, VFTA_SIZE, mta, rah, ral, uta, val, vfta,
};

/// Flow control mode (`enum e1000_fc_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FcMode {
    /// Neither direction.
    None,
    /// Receive pause frames only (`e1000_fc_rx_pause`).
    RxPause,
    /// Transmit pause frames only (`e1000_fc_tx_pause`).
    TxPause,
    /// Both (`e1000_fc_full`).
    Full,
    /// Take the mode from the NVM (`e1000_fc_default`).
    #[default]
    Default,
}

impl FcMode {
    /// Does this mode send pause frames (`CTRL.TFCE`)?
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

/// `struct e1000_fc_info`.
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
    /// Resolve strictly per IEEE (no "Rx pause when partner advertises nothing").
    pub strict_ieee: bool,
    /// What is in effect after autoneg.
    pub current_mode: FcMode,
    /// What the caller or the NVM asked for.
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// 10 Mb/s.
    S10,
    /// 100 Mb/s.
    S100,
    /// 1000 Mb/s.
    S1000,
    /// 2500 Mb/s (I354 2.5G backplane SKU).
    S2500,
}

impl Speed {
    /// In megabits per second (`SPEED_*`).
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

/// Link duplex.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Duplex {
    /// `HALF_DUPLEX`.
    Half,
    /// `FULL_DUPLEX`.
    Full,
}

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
            fc: FlowControl::default(),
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
    /// unless the address is zero. Two flushed 32-bit writes ("Some
    /// bridges will combine consecutive 32-bit writes into a single burst
    /// write, which will malfunction on some parts").
    pub fn rar_set<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        addr: &[u8; 6],
        index: usize,
    ) -> Result<(), Error> {
        if index >= self.rar_entry_count {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = rar_words(addr);
        hw.write(ral(index), lo);
        hw.flush();
        hw.write(rah(index), hi);
        hw.flush();
        Ok(())
    }

    /// `igb_rar_set_index()` for the PF's default filter: `RAR[index]`
    /// with `AV` and the pool bit for `pool` (82575/I210 store the pool
    /// number, the rest a bitmap: `E1000_RAH_POOL_1 * queue` vs `<< queue`).
    pub fn rar_set_pool<H: Hal>(
        &self,
        hw: &Hw<'_, H>,
        addr: &[u8; 6],
        index: usize,
        pool: u8,
    ) -> Result<(), Error> {
        if index >= self.rar_entry_count {
            return Err(Invalid::RarIndex(index).into());
        }
        let (lo, hi) = rar_words(addr);
        let hi = rah_with_pool(self.mac_type, hi, pool);
        hw.write(ral(index), lo);
        hw.flush();
        hw.write(rah(index), hi);
        hw.flush();
        Ok(())
    }

    /// `igb_init_rx_addrs()`: `mac.addr` into `RAR[0]`, the rest cleared.
    pub fn init_rx_addrs<H: Hal>(&self, hw: &Hw<'_, H>) {
        let _ = self.rar_set(hw, &self.addr, 0);
        for i in 1..self.rar_entry_count {
            let _ = self.rar_set(hw, &[0; 6], i);
        }
    }

    /// `igb_update_mc_addr_list()`: rebuild the whole MTA from `addrs`.
    pub fn update_mc_addr_list<H: Hal>(&self, hw: &Hw<'_, H>, addrs: &[[u8; 6]]) {
        let mut shadow = [0u32; MTA_REG_COUNT];
        for a in addrs {
            let hash = mc_hash(a, self.mc_filter_type);
            let reg = ((hash >> 5) & (MTA_REG_COUNT as u32 - 1)) as usize;
            let bit = hash & 0x1F;
            shadow[reg] |= 1 << bit;
        }
        // replace the entire MTA table, highest register first
        for i in (0..MTA_REG_COUNT).rev() {
            hw.write(mta(i), shadow[i]);
        }
        hw.flush();
    }

    /// Zero the MTA (`igb_init_hw_82575()`).
    pub fn clear_mta<H: Hal>(hw: &Hw<'_, H>) {
        for i in 0..MTA_REG_COUNT {
            hw.write(mta(i), 0);
        }
    }

    /// Zero the UTA (`igb_init_hw_82575()`), 82576+.
    pub fn clear_uta<H: Hal>(&self, hw: &Hw<'_, H>) {
        for i in 0..self.mac_type.uta_reg_count() {
            hw.write(uta(i), 0);
        }
    }

    /// `igb_set_uta()`: all ones or all zeros (only meaningful with VFs).
    pub fn set_uta<H: Hal>(&self, hw: &Hw<'_, H>, set: bool) {
        let v = if set { !0 } else { 0 };
        for i in (0..self.mac_type.uta_reg_count().min(UTA_REG_COUNT)).rev() {
            hw.write(uta(i), v);
        }
    }

    /// `igb_clear_vfta()`.
    pub fn clear_vfta<H: Hal>(&self, hw: &Hw<'_, H>) {
        for offset in (0..VFTA_SIZE).rev() {
            self.write_vfta(hw, offset, 0);
        }
    }

    /// `igb_write_vfta()` / `igb_write_vfta_i350()` (which writes ten
    /// times: "if the host tries to configure the VFTA register while
    /// performing queries from the BMC or DMA, then the VFTA in some cases
    /// won't be written").
    pub fn write_vfta<H: Hal>(&self, hw: &Hw<'_, H>, offset: usize, value: u32) {
        let times = if matches!(self.mac_type, MacType::I350 | MacType::I354) {
            10
        } else {
            1
        };
        for _ in 0..times {
            hw.write(vfta(offset), value);
        }
        hw.flush();
    }

    /// `igb_vfta_set()` without VFs (`vfta_update` path): set or clear one
    /// VLAN's bit, given the current word (the caller keeps
    /// `shadow_vfta`). Returns the new word.
    pub fn vfta_set<H: Hal>(&self, hw: &Hw<'_, H>, shadow: u32, vid: u16, on: bool) -> u32 {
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
    pub fn get_speed_and_duplex<H: Hal>(&self, hw: &Hw<'_, H>) -> (Speed, Duplex) {
        speed_duplex_from_status(hw.read(STATUS), self.mac_type)
    }

    /// `igb_config_collision_dist()`: `TCTL.COLD = 63`.
    pub fn config_collision_dist<H: Hal>(hw: &Hw<'_, H>) {
        hw.modify(TCTL, |t| t.with(Tctl::COLD, val::COLLISION_DISTANCE));
        hw.flush();
    }

    /// `igb_force_mac_fc()`: `CTRL.TFCE/RFCE` from `fc.current_mode`.
    pub fn force_mac_fc<H: Hal>(&self, hw: &Hw<'_, H>) -> Result<(), Error> {
        let mode = self.fc.current_mode;
        if mode == FcMode::Default {
            // linux: hw_dbg("Flow control param set incorrectly"); -E1000_ERR_CONFIG
            return Err(Error::Config("flow control mode not resolved"));
        }
        hw.modify(CTRL, |c| {
            c.with(Ctrl::TFCE, u32::from(mode.tx_pause()))
                .with(Ctrl::RFCE, u32::from(mode.rx_pause()))
        });
        Ok(())
    }

    /// `igb_set_fc_watermarks()`.
    pub fn set_fc_watermarks<H: Hal>(&self, hw: &Hw<'_, H>) {
        let (l, h) = fc_watermark_regs(&self.fc);
        hw.write(FCRTL, Fcrtl(l));
        hw.write(FCRTH, h);
    }

    /// `igb_setup_link()`'s tail: flow control address, type and pause
    /// timer, then the watermarks.
    pub fn init_fc_regs<H: Hal>(&self, hw: &Hw<'_, H>) {
        hw.write(regs::FCT, val::FLOW_CONTROL_TYPE);
        hw.write(regs::FCAH, val::FLOW_CONTROL_ADDRESS_HIGH);
        hw.write(regs::FCAL, val::FLOW_CONTROL_ADDRESS_LOW);
        hw.write(regs::FCTTV, u32::from(self.fc.pause_time));
        self.set_fc_watermarks(hw);
    }

    /// `igb_config_fc_after_link_up()`'s resolution step for copper with
    /// autoneg: given the PHY's advertisement and the partner's ability,
    /// set `fc.current_mode` (half duplex forces `None`) and program the
    /// MAC. Returns `false` if autoneg has not completed (nothing done).
    pub fn resolve_fc_after_link_up<H: Hal>(
        &mut self,
        hw: &Hw<'_, H>,
        aneg_complete: bool,
        adv: u16,
        lpa: u16,
    ) -> Result<bool, Error> {
        // copper: force the MAC to the requested mode first
        self.force_mac_fc(hw)?;
        if !self.autoneg {
            return Ok(true);
        }
        if !aneg_complete {
            // linux: hw_dbg("Copper PHY and Auto Neg has not completed.");
            return Ok(false);
        }
        self.fc.current_mode = resolve_fc(self.fc.requested_mode, self.fc.strict_ieee, adv, lpa);
        let (_, duplex) = self.get_speed_and_duplex(hw);
        if duplex == Duplex::Half {
            self.fc.current_mode = FcMode::None;
        }
        self.force_mac_fc(hw)?;
        Ok(true)
    }

    // --- reset helpers ---

    /// `igb_disable_pcie_master()`: set `CTRL.GIO_MASTER_DISABLE` and wait
    /// for `STATUS.GIO_MASTER_ENABLE` to clear. A timeout is reported but
    /// callers continue ("PCI-E Master disable polling has failed").
    pub async fn disable_pcie_master<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        hw.modify(CTRL, |c| c.with(Ctrl::GIO_MASTER_DISABLE, 1));
        hw.wait_bit(
            crate::error::Wait::MasterDisable,
            STATUS,
            Status::GIO_MASTER_ENABLE,
            false,
            t.master_disable,
            t.master_disable_poll,
        )
        .await
        .map(|_| ())
    }

    /// `igb_get_auto_rd_done()`: wait for `EECD.AUTO_RD` after reset.
    pub async fn get_auto_rd_done<H: Hal>(hw: &Hw<'_, H>) -> Result<(), Error> {
        let t = hw.t;
        hw.wait_bit(
            crate::error::Wait::AutoReadDone,
            EECD,
            Eecd::AUTO_RD,
            true,
            t.auto_rd_done,
            t.auto_rd_poll,
        )
        .await
        .map(|_| ())
    }

    /// `igb_set_pcie_completion_timeout()`: on a capability-version-1
    /// device with no timeout set, program 10 ms; always clear
    /// `CMPL_TMOUT_RESEND`. The version-2 path writes PCIe
    /// `DEVICE_CONTROL2` through configuration space (see
    /// [`crate::ctrl::Controller::init_pci`]); this returns whether it is
    /// needed.
    pub fn set_pcie_completion_timeout<H: Hal>(hw: &Hw<'_, H>) -> bool {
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
    pub fn id_led_init<H: Hal>(&mut self, hw: &Hw<'_, H>, data: u16) {
        let default = hw.read(LEDCTL);
        let (mode1, mode2) = id_led_modes(default, data);
        self.ledctl = LedCtl {
            default,
            mode1,
            mode2,
        };
    }

    /// `igb_led_on()`: copper parts use mode 2.
    pub fn led_on<H: Hal>(&self, hw: &Hw<'_, H>) {
        if self.media == MediaType::Copper {
            hw.write(LEDCTL, self.ledctl.mode2);
        }
    }

    /// `igb_led_off()`: copper parts use mode 1.
    pub fn led_off<H: Hal>(&self, hw: &Hw<'_, H>) {
        if self.media == MediaType::Copper {
            hw.write(LEDCTL, self.ledctl.mode1);
        }
    }

    /// `igb_cleanup_led()`.
    pub fn cleanup_led<H: Hal>(&self, hw: &Hw<'_, H>) {
        hw.write(LEDCTL, self.ledctl.default);
    }

    /// `igb_clear_hw_cntrs_82575()`: read every clear-on-read counter
    /// ("It is important that we do this after we have tried to establish
    /// link because the symbol error count will increment wildly if there
    /// is no link"). `SCVPC` only on serdes/SGMII.
    pub fn clear_hw_cntrs<H: Hal>(&self, hw: &Hw<'_, H>, sgmii_active: bool) {
        use regs::stats::{
            ALGNERRC, BPRC, BPTC, CEXTERR, COLC, CRCERRS, DC, ECOL, FCRUC, GORCH, GORCL, GOTCH,
            GOTCL, GPRC, GPTC, HGORCH, HGORCL, HGOTCH, HGOTCL, HGPTC, IAC, ICRXATC, ICRXDMTC,
            ICRXOC, ICTXATC, ICTXPTC, ICTXQMTC, LATECOL, LENERRS, MCC, MGTPDC, MGTPRC, MGTPTC, MPC,
            MPRC, MPTC, PRC64, PRC127, PRC255, PRC511, PRC1023, PRC1522, PTC64, PTC127, PTC255,
            PTC511, PTC1023, PTC1522, RFC, RJC, RLEC, RNBC, ROC, RPTHC, RUC, RXERRC, SCC, SCVPC,
            SEC, SYMERRS, TNCRS, TORH, TORL, TOTH, TOTL, TPR, TPT, TSCTC, TSCTFC, XOFFRXC, XOFFTXC,
            XONRXC, XONTXC,
        };
        const BASE: &[usize] = &[
            CRCERRS, SYMERRS, MPC, SCC, ECOL, MCC, LATECOL, COLC, DC, SEC, RLEC, XONRXC, XONTXC,
            XOFFRXC, XOFFTXC, FCRUC, GPRC, BPRC, MPRC, GPTC, GORCL, GORCH, GOTCL, GOTCH, RNBC, RUC,
            RFC, ROC, RJC, TORL, TORH, TOTL, TOTH, TPR, TPT, MPTC, BPTC,
        ];
        const EXTRA: &[usize] = &[
            PRC64, PRC127, PRC255, PRC511, PRC1023, PRC1522, PTC64, PTC127, PTC255, PTC511,
            PTC1023, PTC1522, ALGNERRC, RXERRC, TNCRS, CEXTERR, TSCTC, TSCTFC, MGTPRC, MGTPDC,
            MGTPTC, IAC, ICRXOC, RPTHC, ICRXATC, ICTXPTC, ICTXATC, HGPTC, ICTXQMTC, ICRXDMTC,
            HGORCL, HGORCH, HGOTCL, HGOTCH, LENERRS,
        ];
        for &o in BASE.iter().chain(EXTRA) {
            let _ = hw.read(pure_hw::Reg::<u32>::new(o));
        }
        if self.media == MediaType::InternalSerdes || sgmii_active {
            let _ = hw.read(pure_hw::Reg::<u32>::new(SCVPC));
        }
    }
}

/// `igb_rar_set()`'s words: `RAL` and `RAH` with `AV` unless zero.
#[inline]
#[must_use]
pub const fn rar_words(addr: &[u8; 6]) -> (u32, Rah) {
    let lo =
        addr[0] as u32 | (addr[1] as u32) << 8 | (addr[2] as u32) << 16 | (addr[3] as u32) << 24;
    let hi = addr[4] as u32 | (addr[5] as u32) << 8;
    let av = if lo != 0 || hi != 0 { 1 } else { 0 };
    (lo, Rah(hi).with(Rah::AV, av))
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
    let hash_mask: u32 = (MTA_REG_COUNT as u32 * 32) - 1;
    // For a mc_filter_type of 0, bit_shift is the number of left-shifts
    // where 0xFF would still fall within the hash mask (4 for 0xFFF).
    let mut bit_shift: u32 = 1;
    while hash_mask >> bit_shift != 0xFF && bit_shift < 4 {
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

/// `igb_vfta_set()`'s index math: `(vid / 32, BIT(vid % 32))`.
#[inline]
#[must_use]
pub const fn vfta_index(vid: u16) -> (usize, u32) {
    ((vid as usize >> 5) & (VFTA_SIZE - 1), 1 << (vid & 0x1F))
}

/// `igb_get_speed_and_duplex_copper()`: `STATUS.SPEED`/`FD`. On an I354
/// 2.5 Gb SKU (`STATUS.2P5_SKU` without `2P5_SKU_OVER`) a 1000 reading is
/// really 2500.
#[inline]
#[must_use]
pub fn speed_duplex_from_status(status: Status, mac: MacType) -> (Speed, Duplex) {
    let speed = match status.get(Status::SPEED) {
        0 => Speed::S10,
        1 => Speed::S100,
        _ => {
            if mac == MacType::I354
                && status.is_set(Status::SKU_2P5)
                && !status.is_set(Status::SKU_2P5_OVER)
            {
                Speed::S2500
            } else {
                Speed::S1000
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

/// `NWAY_AR_PAUSE` / `NWAY_LPAR_PAUSE`.
pub const NWAY_PAUSE: u16 = 0x0400;
/// `NWAY_AR_ASM_DIR` / `NWAY_LPAR_ASM_DIR`.
pub const NWAY_ASM_DIR: u16 = 0x0800;

/// The IEEE 802.3 pause resolution table of `igb_config_fc_after_link_up()`:
/// local advertisement `adv` (register 4) against partner ability `lpa`
/// (register 5), with Linux's two deviations (an `Rx pause` request that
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

/// `igb_set_fc_watermarks()`: `(FCRTL, FCRTH)` register values.
#[inline]
#[must_use]
pub const fn fc_watermark_regs(fc: &FlowControl) -> (u32, u32) {
    if fc.current_mode.tx_pause() {
        let mut l = fc.low_water;
        if fc.send_xon {
            l |= 0x8000_0000; // E1000_FCRTL_XONE
        }
        (l, fc.high_water)
    } else {
        (0, 0)
    }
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
        assert_eq!(
            resolve_fc(FcMode::Full, false, 0x0400, 0x0400),
            FcMode::Full
        );
        assert_eq!(
            resolve_fc(FcMode::RxPause, false, 0x0C00, 0x0400),
            FcMode::RxPause
        );
        assert_eq!(
            resolve_fc(FcMode::TxPause, false, 0x0800, 0x0C00),
            FcMode::TxPause
        );
        assert_eq!(
            resolve_fc(FcMode::Full, false, 0x0C00, 0x0800),
            FcMode::RxPause
        );
        assert_eq!(resolve_fc(FcMode::Full, false, 0x0C00, 0), FcMode::RxPause);
        assert_eq!(resolve_fc(FcMode::Full, true, 0x0C00, 0), FcMode::None);
        assert_eq!(resolve_fc(FcMode::None, false, 0, 0x0C00), FcMode::None);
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
        let fc = FlowControl {
            high_water: 0x1000,
            low_water: 0x0FF0,
            current_mode: FcMode::Full,
            ..FlowControl::default()
        };
        assert_eq!(fc_watermark_regs(&fc), (0x8000_0FF0, 0x1000));
        assert_eq!(
            fc_watermark_regs(&FlowControl {
                current_mode: FcMode::RxPause,
                ..fc
            }),
            (0, 0)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x83), MacType::I82576),
            (Speed::S1000, Duplex::Full)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x40), MacType::I82576),
            (Speed::S100, Duplex::Half)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x80 | 0x1000), MacType::I354),
            (Speed::S2500, Duplex::Half)
        );
        assert_eq!(
            speed_duplex_from_status(Status(0x80 | 0x3000), MacType::I354),
            (Speed::S1000, Duplex::Half)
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

        #[test]
        fn resolve_fc_is_full_only_with_both_pause(req in 0u8..4, strict: bool, adv: u16, lpa: u16) {
            let req = [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][req as usize];
            let r = resolve_fc(req, strict, adv, lpa);
            if r == FcMode::Full {
                prop_assert!(adv & 0x400 != 0 && lpa & 0x400 != 0 && req == FcMode::Full);
            }
            prop_assert_ne!(r, FcMode::Default);
        }
    }
}
