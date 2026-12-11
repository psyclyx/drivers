//! # pure-igb-model
//!
//! A software Intel 82576 (`8086:10c9`) implementing [`pure_sim::Device`],
//! derived from the 82576EB datasheet (and, where the datasheet is silent
//! on timing, from what QEMU's `igb` does), for exercising `pure-igb`
//! against something that behaves like silicon:
//!
//! * a register file with the right side effects: `CTRL.RST` (full MAC
//!   reset to power-on defaults, `EECD.AUTO_RD` after a delay, `RAR[0]`
//!   reloaded from the NVM; the PHY is not reset, §4.3.1), `CTRL.PHY_RST`,
//!   `CTRL.GIO_MASTER_DISABLE` → `STATUS.GIO_MASTER_ENABLE`,
//!   `EECD.REQ` → `GNT`, `EERD` reads from an NVM image with a valid
//!   checksum, `MDIC` with an IGP3 PHY (page select through register 31),
//!   `SWSM` read-to-set `SMBI` and latching `SWESMBI`, `SW_FW_SYNC` with
//!   firmware-owned bits, `EEMNGCTL` configuration-done bits, `ICR`
//!   read-to-clear with `INT_ASSERTED` and `IAM` auto-mask,
//!   `ICS`/`IMS`/`IMC`, the extended (`EICR`/`EIMS`/`EIAC`/`EIAM`) causes
//!   routed through `IVAR`/`IVAR_MISC` when `GPIE.MSIX_MODE`, clear-on-read
//!   statistics;
//! * a Tx consumer per queue (16 queues) following `TDH`/`TDT` through
//!   advanced context and data descriptors, gathering frames, inserting the
//!   VLAN tag on `VLE`, computing the IPv4 and TCP/UDP checksums on
//!   `IXSM`/`TXSM`, and writing `DD` back on `RS`;
//! * an Rx producer per queue fed by [`IgbModel::inject_frame`]: RAR (24
//!   entries) / MTA / `UPE` / `MPE` / `BAM` / VLAN filtering, VLAN stripping
//!   on `CTRL.VME`, buffer sizing from `SRRCTL.BSIZEPKT`, multi-descriptor
//!   frames, advanced write-backs with packet type and checksum status,
//!   `MPC`/`RNBC` when the ring is empty;
//! * link control: [`IgbModel::set_link`], autonegotiation completing after
//!   a delay (QEMU's 500 ms), `LSC`; MAC loopback (`RCTL.LBM` or
//!   [`ModelConfig::loopback`]);
//! * fault injection ([`Fault`]) and [`IgbModel::vanish`].
//!
//! The model decodes and encodes descriptors with `pure_igb::wire`, which
//! is pure data code shared with the driver; everything about *behaviour*
//! is written here independently so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use pure_hw::{BusAddr, Instant, PciId};
use pure_igb::mac::{mc_hash, rar_words};
use pure_igb::nvm::{checksum_word, mac_from_rar};
use pure_igb::phy::{id as phy_id, mii};
use pure_igb::regs::{
    self, Ctrl, Eecd, Eemngctl, Eerd, Gcr, Gpie, Icr, Mdic, Rah, Rctl, Rxcsum, Rxdctl, Srrctl,
    Status, Swsm, Tctl, Txdctl, stats,
};
use pure_igb::wire::DESC_SIZE;
use pure_igb::wire::rx::{RxStatErr, RxWriteback, pkt_type};
use pure_igb::wire::tx::{
    L4Type, POPTS_IXSM, POPTS_TXSM, STAT_DD, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind,
};
use pure_sim::pci::ConfigBytes;
use pure_sim::regfile::DwordRegs;
use pure_sim::{Bus, Device, Width};

/// BAR0 is 128 KiB on the 82576.
pub const BAR0_SIZE: usize = 0x20000;
/// `PCI_VENDOR_ID_INTEL`.
pub const VENDOR_INTEL: u16 = 0x8086;
/// The 82576 copper device id (what QEMU's `igb` presents).
pub const DEVICE_82576: u16 = 0x10C9;
/// Receive address registers on the 82576 (`RAR[0..24]`).
pub const RAR_ENTRIES: usize = 24;
/// Transmit and receive queues.
pub const QUEUES: usize = regs::MAX_QUEUES;
/// `RXPBS` power-on value: 64 KiB of receive packet buffer.
pub const RXPBS_DEFAULT: u32 = 0x40;
/// The default MAC address in the NVM image.
pub const DEFAULT_MAC: [u8; 6] = [0x52, 0x54, 0x00, 0x12, 0x34, 0x56];
/// Largest frame accepted without `RCTL.LPE`: 1518 plus a VLAN tag.
pub const MAX_NON_JUMBO: usize = 1522;

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// MAC address stored in the NVM (and so loaded into `RAR[0]`).
    pub mac: [u8; 6],
    /// PHY id (`PHY_ID1 << 16 | PHY_ID2`). QEMU's igb has an IGP3.
    pub phy_id: u32,
    /// PCI function number (`STATUS.FUNC`).
    pub func: u8,
    /// Is a cable plugged in at start?
    pub link_up: bool,
    /// Autonegotiation duration after `BMCR.RESTART_AUTO_NEG` (QEMU: 500 ms).
    pub autoneg_latency: Duration,
    /// Time from `CTRL.RST` to `EECD.AUTO_RD`.
    pub reset_latency: Duration,
    /// Time from an `MDIC` write to `READY`.
    pub mdic_latency: Duration,
    /// Time from `EERD.START` to `DONE`.
    pub eerd_latency: Duration,
    /// `EECD.SIZE_EX`: the NVM holds `1 << (SIZE_EX + 6)` words.
    pub nvm_size_ex: u32,
    /// Every transmitted frame is also received (as `RCTL.LBM = 01`).
    pub loopback: bool,
    /// Append an FCS to received frames when `RCTL.SECRC` is clear.
    pub deliver_fcs: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mac: DEFAULT_MAC,
            phy_id: phy_id::IGP03E1000_E,
            func: 0,
            link_up: true,
            autoneg_latency: Duration::from_millis(500),
            reset_latency: Duration::from_millis(1),
            mdic_latency: Duration::ZERO,
            eerd_latency: Duration::ZERO,
            nvm_size_ex: 2,
            loopback: false,
            deliver_fcs: true,
        }
    }
}

/// Something the device does wrong, once or until [`IgbModel::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next `MDIC` transaction never sets `READY`.
    MdicNeverReady,
    /// The next `MDIC` transaction completes with `ERROR`.
    MdicError,
    /// The next `EERD.START` never sets `DONE`.
    EerdNeverDone,
    /// `EECD.AUTO_RD` never sets after the next reset.
    AutoRdNeverDone,
    /// Corrupt the NVM checksum word (sticky).
    BadChecksum,
    /// Firmware owns every `SW_FW_SYNC` resource (sticky).
    FirmwareHoldsSwFwSync,
    /// `SWSM.SMBI` reads set forever: another agent holds it (sticky).
    SwsmStuck,
    /// `STATUS.GIO_MASTER_ENABLE` never clears (sticky).
    MasterNeverDisables,
    /// `EEMNGCTL` configuration-done bits never set (sticky).
    CfgDoneNeverSet,
    /// The PHY answers with an id nobody knows (sticky).
    UnknownPhyId,
    /// Autonegotiation never completes (sticky).
    LinkNeverUp,
    /// The Tx engine stops: no descriptor is consumed or written back
    /// (sticky; a Tx hang).
    TxWritebackWithheld,
    /// The next received frame carries these `status_error` error bits
    /// (`RxStatErr::CE` and friends).
    RxErrors(u32),
}

/// An IGP3-class PHY: 16-bit registers behind `MDIC`, pages selected by
/// writing `(page << 5) | reg` to register 31.
#[derive(Debug, Clone)]
struct PhyModel {
    regs: BTreeMap<(u16, u16), u16>,
    page: u16,
    id: u32,
    /// A link partner is present (cable plugged in).
    partner: bool,
    aneg_done: bool,
    aneg_done_at: Option<Instant>,
    /// `BMSR.LSTATUS` latches low until read (IEEE 802.3 22.2.4.2.13).
    lstatus_latched_low: bool,
}

const BMSR_BASE: u16 = 0x7949; // 100/10 FD/HD, ext status, autoneg able, ext caps
const IGP_PSSR_LINK_UP: u16 = 0x0400;
const IGP_PSSR_FULL_DUPLEX: u16 = 0x0200;

impl PhyModel {
    fn new(id: u32, partner: bool) -> Self {
        let mut p = Self {
            regs: BTreeMap::new(),
            page: 0,
            id,
            partner,
            aneg_done: false,
            aneg_done_at: None,
            lstatus_latched_low: true,
        };
        p.reset();
        p
    }

    /// Power-on / `BMCR.RESET` defaults (IGP3 register descriptions in the
    /// 82576 datasheet §8.25).
    fn reset(&mut self) {
        self.regs.clear();
        self.page = 0;
        let r = &mut self.regs;
        r.insert(
            (0, 0),
            mii::CR_AUTO_NEG_EN | mii::CR_FULL_DUPLEX | mii::CR_SPEED_1000,
        );
        r.insert((0, 4), 0x01E1); // ANAR: 10/100 HD/FD, selector 802.3
        r.insert((0, 9), mii::CR_1000T_FD_CAPS | mii::CR_1000T_HD_CAPS);
        r.insert((0, 15), 0x3000); // EXT_STATUS: 1000T FD/HD
        r.insert((0, 0x10), 0x0080); // port config: SmartSpeed
        r.insert((0, 0x12), mii::IGP_PSCR_AUTO_MDIX);
        r.insert((0, 0x13), 0);
        r.insert((0, 0x19), 0);
        self.aneg_done = false;
        self.aneg_done_at = None;
        self.lstatus_latched_low = true;
    }

    fn get(&self, k: (u16, u16)) -> u16 {
        *self.regs.get(&k).unwrap_or(&0)
    }

    fn key(&self, reg: u16) -> (u16, u16) {
        if reg < 16 { (0, reg) } else { (self.page, reg) }
    }

    fn bmcr(&self) -> u16 {
        self.get((0, 0))
    }

    fn powered_down(&self) -> bool {
        self.bmcr() & mii::CR_POWER_DOWN != 0
    }

    fn autoneg_enabled(&self) -> bool {
        self.bmcr() & mii::CR_AUTO_NEG_EN != 0
    }

    fn link_up(&self) -> bool {
        if !self.partner || self.powered_down() {
            return false;
        }
        !self.autoneg_enabled() || self.aneg_done
    }

    /// The speed (10/100/1000) and duplex the link resolves to: with
    /// autoneg the best mode both sides advertise (the partner advertises
    /// everything), otherwise what `BMCR` forces.
    fn resolved(&self) -> (u32, bool) {
        if self.autoneg_enabled() {
            let anar = self.get((0, 4));
            let gig = self.get((0, 9));
            if gig & mii::CR_1000T_FD_CAPS != 0 {
                (1000, true)
            } else if gig & mii::CR_1000T_HD_CAPS != 0 {
                (1000, false)
            } else if anar & mii::NWAY_AR_100TX_FD_CAPS != 0 {
                (100, true)
            } else if anar & mii::NWAY_AR_100TX_HD_CAPS != 0 {
                (100, false)
            } else if anar & mii::NWAY_AR_10T_FD_CAPS != 0 {
                (10, true)
            } else {
                (10, false)
            }
        } else {
            let b = self.bmcr();
            let speed = if b & mii::CR_SPEED_1000 != 0 {
                1000
            } else if b & mii::CR_SPEED_100 != 0 {
                100
            } else {
                10
            };
            (speed, b & mii::CR_FULL_DUPLEX != 0)
        }
    }

    fn read(&mut self, reg: u16) -> u16 {
        if reg == 31 {
            return self.page << 5;
        }
        let k = self.key(reg);
        let done = self.aneg_done && self.partner;
        match k {
            (0, 1) => {
                let mut v = BMSR_BASE;
                if self.link_up() && !self.lstatus_latched_low {
                    v |= mii::SR_LINK_STATUS;
                }
                self.lstatus_latched_low = false;
                if done {
                    v |= mii::SR_AUTONEG_COMPLETE;
                }
                v
            }
            (0, 2) => (self.id >> 16) as u16,
            (0, 3) => self.id as u16,
            // LPA: 10/100 HD/FD, pause and asymmetric pause, ack.
            (0, 5) => {
                if done {
                    0x4DE1
                } else {
                    0
                }
            }
            (0, 6) => {
                if done {
                    0x0003
                } else {
                    0x0000
                }
            }
            // 1000T status: local/remote receiver OK, partner 1000 FD/HD.
            (0, 10) => {
                if done {
                    mii::SR_1000T_LOCAL_RX_STATUS | mii::SR_1000T_REMOTE_RX_STATUS | 0x0C00
                } else {
                    0
                }
            }
            // IGP port status: speed, duplex, link.
            (0, 0x11) => {
                if self.link_up() {
                    let (speed, fd) = self.resolved();
                    let s = match speed {
                        1000 => mii::IGP_PSSR_SPEED_1000MBPS,
                        100 => 0x8000,
                        _ => 0x4000,
                    };
                    s | IGP_PSSR_LINK_UP | if fd { IGP_PSSR_FULL_DUPLEX } else { 0 }
                } else {
                    0
                }
            }
            _ => self.get(k),
        }
    }

    /// Returns whether autonegotiation must (re)start.
    fn write(&mut self, reg: u16, v: u16) -> bool {
        if reg == 31 {
            self.page = v >> 5;
            return false;
        }
        let k = self.key(reg);
        match k {
            (0, 0) => {
                if v & mii::CR_RESET != 0 {
                    self.reset();
                    return true;
                }
                let was_down = self.powered_down();
                self.regs.insert(k, v & !mii::CR_RESTART_AUTO_NEG);
                if self.powered_down() {
                    self.aneg_done = false;
                    self.aneg_done_at = None;
                    self.lstatus_latched_low = true;
                    return false;
                }
                if v & mii::CR_RESTART_AUTO_NEG != 0 || was_down {
                    self.aneg_done = false;
                    self.aneg_done_at = None;
                    self.lstatus_latched_low = true;
                    return true;
                }
                false
            }
            // read-only
            (0, 1 | 2 | 3 | 5 | 6 | 10 | 15 | 0x11) => false,
            _ => {
                self.regs.insert(k, v);
                false
            }
        }
    }
}

/// One queue's Tx context slots (82576: two per queue, chosen by `IDX`).
#[derive(Debug, Clone, Copy, Default)]
struct TxContexts([TxContext; 2]);

/// The 82576 model.
#[derive(Debug)]
pub struct IgbModel {
    cfg: ModelConfig,
    regs: Vec<u32>,
    nvm: Vec<u16>,
    phy: PhyModel,
    now: Instant,
    auto_rd_at: Option<Instant>,
    mdic_ready_at: Option<Instant>,
    eerd_done_at: Option<Instant>,
    once: Vec<Fault>,
    sticky: Vec<Fault>,
    vanished: bool,
    link_was_up: bool,
    contexts: [TxContexts; QUEUES],
    partial: [Vec<u8>; QUEUES],
    transmitted: VecDeque<Vec<u8>>,
    stats: BTreeMap<usize, u64>,
    pending_rx: VecDeque<(usize, Vec<u8>)>,
    /// Frames offered to [`inject_frame`](Self::inject_frame) that the
    /// filters or the ring rejected.
    pub rx_dropped: u64,
    /// Frames written to Rx descriptors.
    pub rx_delivered: u64,
    /// Tx descriptors written back with `DD`.
    pub tx_completions: u64,
    /// Frames sent with `TSE` (recorded whole, not segmented).
    pub tso_frames: u64,
    /// Tx descriptors the model could not interpret (legacy format, a
    /// `TDT`/`TDH` outside the ring).
    pub bad_descriptors: u64,
}

impl IgbModel {
    /// A model with `cfg`, as after power-on (auto-read long complete).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let nvm = nvm_image(cfg.mac, 1usize << (cfg.nvm_size_ex + 6).min(15));
        let phy = PhyModel::new(cfg.phy_id, cfg.link_up);
        let mut m = Self {
            regs: vec![0u32; BAR0_SIZE / 4],
            nvm,
            phy,
            now: Instant::ZERO,
            auto_rd_at: None,
            mdic_ready_at: None,
            eerd_done_at: None,
            once: Vec::new(),
            sticky: Vec::new(),
            vanished: false,
            link_was_up: false,
            contexts: [TxContexts::default(); QUEUES],
            partial: std::array::from_fn(|_| Vec::new()),
            transmitted: VecDeque::new(),
            stats: BTreeMap::new(),
            pending_rx: VecDeque::new(),
            rx_dropped: 0,
            rx_delivered: 0,
            tx_completions: 0,
            tso_frames: 0,
            bad_descriptors: 0,
            cfg,
        };
        m.mac_reset();
        let e = m.get(regs::EECD.offset) | Eecd(0).with(Eecd::AUTO_RD, 1).0;
        m.set(regs::EECD.offset, e);
        // The PHY starts negotiating at power-on.
        m.start_autoneg();
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    // --- register file helpers ---

    fn get(&self, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn set(&mut self, off: usize, v: u32) {
        self.regs[off / 4] = v;
    }
    fn stat_add(&mut self, off: usize, by: u64) {
        *self.stats.entry(off).or_insert(0) += by;
    }
    fn sticky(&self, f: Fault) -> bool {
        self.sticky.contains(&f)
    }
    fn take_once(&mut self, f: Fault) -> bool {
        if let Some(i) = self.once.iter().position(|x| *x == f) {
            self.once.remove(i);
            true
        } else {
            false
        }
    }

    /// A register's current value without read side effects (statistics
    /// as accumulated, `ICR` as pending).
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        if let Some(v) = self.stat_peek(off) {
            return v;
        }
        match off {
            o if o == regs::STATUS.offset => self.status().0,
            _ => self.get(off),
        }
    }
    /// Set a register directly (to build a scenario), without side effects.
    pub fn set_reg(&mut self, off: usize, v: u32) {
        self.set(off, v);
    }

    fn stat_peek(&self, off: usize) -> Option<u32> {
        match off {
            stats::GORCL => Some(*self.stats.get(&stats::GORCL).unwrap_or(&0) as u32),
            stats::GORCH => Some((*self.stats.get(&stats::GORCL).unwrap_or(&0) >> 32) as u32),
            stats::GOTCL => Some(*self.stats.get(&stats::GOTCL).unwrap_or(&0) as u32),
            stats::GOTCH => Some((*self.stats.get(&stats::GOTCL).unwrap_or(&0) >> 32) as u32),
            o if stats::RANGE.contains(&o) => Some(*self.stats.get(&o).unwrap_or(&0) as u32),
            _ => None,
        }
    }

    /// Everything `CTRL.RST` resets (82576 datasheet §4.3.1 "Software
    /// Reset": the MAC, not the PHY, not the PCI configuration).
    fn mac_reset(&mut self) {
        self.regs.fill(0);
        self.set(
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::FD, 1).with(Ctrl::ASDE, 1).0,
        );
        self.set(
            regs::STATUS.offset,
            Status(0).with(Status::FUNC, u32::from(self.cfg.func & 3)).0,
        );
        self.set(
            regs::EECD.offset,
            Eecd(0)
                .with(Eecd::PRES, 1)
                .with(Eecd::SIZE_EX, self.cfg.nvm_size_ex)
                .0,
        );
        self.set(
            regs::TCTL.offset,
            Tctl(0)
                .with(Tctl::PSP, 1)
                .with(Tctl::CT, 0xF)
                .with(Tctl::COLD, 0x3F)
                .0,
        );
        self.set(regs::TIPG.offset, 0x0060_2008);
        self.set(regs::VET.offset, regs::val::ETHERNET_IEEE_VLAN_TYPE);
        self.set(regs::RXPBS.offset, RXPBS_DEFAULT);
        self.set(regs::PBA.offset, RXPBS_DEFAULT);
        self.set(
            regs::RXCSUM.offset,
            Rxcsum(0).with(Rxcsum::IPOFL, 1).with(Rxcsum::TUOFL, 1).0,
        );
        self.set(regs::GCR.offset, Gcr(0).with(Gcr::CAP_VER2, 1).0);
        // Queue 0 comes out of reset enabled on the 82575/82576 (Linux
        // igb_setup_tctl(): "disable queue 0 which is enabled by default").
        self.set(
            regs::txdctl(0).offset,
            Txdctl(0).with(Txdctl::QUEUE_ENABLE, 1).0,
        );
        for q in 0..QUEUES {
            self.set(
                regs::rxdctl(q).offset,
                Rxdctl(0)
                    .with(Rxdctl::QUEUE_ENABLE, u32::from(q == 0))
                    .with(Rxdctl::WTHRESH, 1)
                    .0,
            );
            self.set(
                regs::srrctl(q).offset,
                Srrctl(0)
                    .with(Srrctl::BSIZEPKT, 2)
                    .with(Srrctl::BSIZEHDR, 2)
                    .0,
            );
        }
        let (lo, hi) = rar_words(&self.nvm_mac());
        self.set(regs::ral(0).offset, lo);
        self.set(regs::rah(0).offset, hi.0);
        self.stats.clear();
        self.contexts = [TxContexts::default(); QUEUES];
        for p in &mut self.partial {
            p.clear();
        }
        self.link_was_up = false;
    }

    fn nvm_mac(&self) -> [u8; 6] {
        let w = &self.nvm;
        [
            w[0] as u8,
            (w[0] >> 8) as u8,
            w[1] as u8,
            (w[1] >> 8) as u8,
            w[2] as u8,
            (w[2] >> 8) as u8,
        ]
    }

    fn start_autoneg(&mut self) {
        self.phy.aneg_done = false;
        self.phy.aneg_done_at = if self.phy.partner
            && self.phy.autoneg_enabled()
            && !self.phy.powered_down()
            && !self.sticky(Fault::LinkNeverUp)
        {
            Some(self.now + self.cfg.autoneg_latency)
        } else {
            None
        };
    }

    // --- public control ---

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::BadChecksum => {
                self.nvm[0x3F] ^= 0x1234;
                self.sticky.push(f);
            }
            Fault::UnknownPhyId => {
                self.phy.id = 0x1234_5670;
                self.sticky.push(f);
            }
            Fault::LinkNeverUp => {
                self.phy.aneg_done_at = None;
                self.sticky.push(f);
            }
            Fault::FirmwareHoldsSwFwSync
            | Fault::SwsmStuck
            | Fault::MasterNeverDisables
            | Fault::CfgDoneNeverSet
            | Fault::TxWritebackWithheld => self.sticky.push(f),
            Fault::MdicNeverReady
            | Fault::MdicError
            | Fault::EerdNeverDone
            | Fault::AutoRdNeverDone
            | Fault::RxErrors(_) => self.once.push(f),
        }
    }

    /// Clear every fault (a vanished device stays gone).
    pub fn clear_faults(&mut self) {
        self.once.clear();
        self.sticky.clear();
        let img = nvm_image(self.cfg.mac, self.nvm.len());
        self.nvm[0x3F] = img[0x3F];
        self.phy.id = self.cfg.phy_id;
    }

    /// The device leaves the bus: every register reads all ones and writes
    /// are dropped, from now on.
    pub fn vanish(&mut self) {
        self.vanished = true;
    }

    /// Plug or unplug the cable. Raises `LSC` when `STATUS.LU` changes.
    pub fn set_link(&mut self, up: bool) {
        self.phy.partner = up;
        if up {
            if self.phy.autoneg_enabled() {
                self.start_autoneg();
            }
        } else {
            self.phy.aneg_done = false;
            self.phy.aneg_done_at = None;
            self.phy.lstatus_latched_low = true;
        }
        self.update_link_status();
    }

    /// Is the MAC reporting link (`STATUS.LU`)?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.status().is_set(Status::LU)
    }

    /// Frames transmitted so far, oldest first.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<Vec<u8>> {
        &self.transmitted
    }
    /// Pop the oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<Vec<u8>> {
        self.transmitted.pop_front()
    }
    /// Take every transmitted frame.
    pub fn take_tx_frames(&mut self) -> Vec<Vec<u8>> {
        self.transmitted.drain(..).collect()
    }

    /// The NVM image (tests corrupt or extend it).
    pub fn nvm_mut(&mut self) -> &mut Vec<u16> {
        &mut self.nvm
    }

    /// A PHY register (`page`, `reg`) as stored (no read side effects for
    /// stored registers; status registers are computed).
    #[must_use]
    pub fn phy_reg(&self, page: u16, reg: u16) -> u16 {
        let mut p = self.phy.clone();
        p.page = page;
        p.read(reg)
    }
    /// Set a stored PHY register.
    pub fn set_phy_reg(&mut self, page: u16, reg: u16, v: u16) {
        self.phy
            .regs
            .insert(if reg < 16 { (0, reg) } else { (page, reg) }, v);
    }

    /// Deliver MSI-X vector `vector` as the hardware does on sending its
    /// message: clear the `EIAC` bits of `EICR` and, with `GPIE.EIAME`,
    /// mask the `EIAM` bits in `EIMS` (82576 datasheet §7.3.1.1).
    pub fn deliver_vector(&mut self, vector: u16) {
        let bit = 1u32 << (vector & 31);
        let eiac = self.get(regs::EIAC.offset);
        let eicr = self.get(regs::EICR.offset);
        self.set(regs::EICR.offset, eicr & !(bit & eiac));
        if Gpie(self.get(regs::GPIE.offset)).is_set(Gpie::EIAME) {
            let eiam = self.get(regs::EIAM.offset);
            let eims = self.get(regs::EIMS.offset);
            self.set(regs::EIMS.offset, eims & !(bit & eiam));
        }
    }

    /// Queue `frame` for reception on queue 0; delivered when descriptors
    /// are available (on the next `RDT` write or tick).
    pub fn queue_frame(&mut self, frame: &[u8]) {
        self.pending_rx.push_back((0, frame.to_vec()));
    }

    /// Receive `frame` on queue 0 now. Returns whether it was delivered.
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        self.inject_frame_on(bus, 0, frame)
    }

    /// Receive `frame` on queue `q` now: filter, strip the VLAN tag, find
    /// descriptors, DMA the bytes, write back, raise `RXT0` (and the
    /// queue's extended cause). Returns whether it was delivered.
    pub fn inject_frame_on(&mut self, bus: &mut Bus, q: usize, frame: &[u8]) -> bool {
        let rctl = Rctl(self.get(regs::RCTL.offset));
        if q >= QUEUES || !rctl.is_set(Rctl::EN) || !self.accepts(frame, rctl) {
            self.rx_dropped += 1;
            return false;
        }
        if frame.len() > MAX_NON_JUMBO && !rctl.is_set(Rctl::LPE) {
            self.rx_dropped += 1;
            self.stat_add(stats::ROC, 1);
            return false;
        }
        let rxdctl = Rxdctl(self.get(regs::rxdctl(q).offset));
        let count = (self.get(regs::rdlen(q).offset) as usize) / DESC_SIZE;
        if !rxdctl.is_set(Rxdctl::QUEUE_ENABLE) || count == 0 {
            self.rx_dropped += 1;
            self.stat_add(stats::MPC, 1);
            return false;
        }
        // VLAN: strip with CTRL.VME, filter with RCTL.VFE.
        let vet = self.get(regs::VET.offset) as u16;
        let tagged = frame.len() >= 18 && u16::from_be_bytes([frame[12], frame[13]]) == vet;
        let mut data = frame.to_vec();
        let mut vlan = None;
        if tagged {
            let tci = u16::from_be_bytes([frame[14], frame[15]]);
            if rctl.is_set(Rctl::VFE) {
                let vid = usize::from(tci & 0xFFF);
                if self.get(regs::vfta(vid >> 5).offset) & (1 << (vid & 31)) == 0 {
                    self.rx_dropped += 1;
                    return false;
                }
            }
            if Ctrl(self.get(regs::CTRL.offset)).is_set(Ctrl::VME) {
                data.drain(12..16);
                vlan = Some(tci);
            }
        }
        let (ptype, csum) = self.rx_checksum(&data);
        if !rctl.is_set(Rctl::SECRC) && self.cfg.deliver_fcs {
            data.extend_from_slice(&ether_crc(&data).to_le_bytes());
        }
        let srrctl = Srrctl(self.get(regs::srrctl(q).offset));
        let bufsize = match srrctl.get(Srrctl::BSIZEPKT) {
            0 => 2048,
            k => (k as usize) << 10,
        };
        let needed = data.len().div_ceil(bufsize).max(1);
        let rdh = self.get(regs::rdh(q).offset) as usize;
        let rdt = self.get(regs::rdt(q).offset) as usize;
        if rdh >= count || rdt >= count {
            self.rx_dropped += 1;
            return false;
        }
        let avail = (rdt + count - rdh) % count;
        if avail < needed {
            self.rx_dropped += 1;
            self.stat_add(stats::RNBC, 1);
            self.stat_add(stats::MPC, 1);
            return false;
        }
        let errors = match self
            .once
            .iter()
            .position(|f| matches!(f, Fault::RxErrors(_)))
        {
            Some(i) => match self.once.remove(i) {
                Fault::RxErrors(e) => e,
                _ => 0,
            },
            None => 0,
        };
        let base = (u64::from(self.get(regs::rdbah(q).offset)) << 32)
            | u64::from(self.get(regs::rdbal(q).offset));
        let mut idx = rdh;
        let mut off = 0;
        loop {
            let chunk = (data.len() - off).min(bufsize);
            let desc = BusAddr(base + (idx * DESC_SIZE) as u64);
            let buf = BusAddr(bus.read_u64_le(desc));
            bus.write(buf, &data[off..off + chunk]);
            off += chunk;
            let last = off >= data.len();
            let mut se = RxStatErr(0).with(RxStatErr::DD, 1);
            if last {
                se = RxStatErr(se.0 | csum | errors).with(RxStatErr::EOP, 1);
                if vlan.is_some() {
                    se = se.with(RxStatErr::VP, 1);
                }
            }
            let wb = RxWriteback {
                pkt_info: ptype << 4,
                hdr_info: 0,
                rss: 0,
                status_error: se,
                length: chunk as u16,
                vlan: if last { vlan.unwrap_or(0) } else { 0 },
            };
            bus.write(desc, &wb.encode());
            idx = (idx + 1) % count;
            if last {
                break;
            }
        }
        self.set(regs::rdh(q).offset, idx as u32);
        self.rx_delivered += 1;
        self.stat_add(stats::GPRC, 1);
        self.stat_add(stats::TPR, 1);
        self.stat_add(stats::GORCL, frame.len() as u64 + 4);
        if frame[..6] == [0xff; 6] {
            self.stat_add(stats::BPRC, 1);
        } else if frame[0] & 1 != 0 {
            self.stat_add(stats::MPRC, 1);
        }
        self.raise_queue(Icr(0).with(Icr::RXT0, 1), q, false);
        true
    }

    /// Packet type and the checksum status bits for an untagged frame
    /// (82576 datasheet §7.1.11 "Receive Checksum Offloading").
    fn rx_checksum(&self, data: &[u8]) -> (u16, u32) {
        let rxcsum = Rxcsum(self.get(regs::RXCSUM.offset));
        if data.len() < 34 || u16::from_be_bytes([data[12], data[13]]) != 0x0800 {
            return (0, 0);
        }
        let ip = &data[14..];
        let ihl = usize::from(ip[0] & 0xF) * 4;
        if ip[0] >> 4 != 4 || ihl < 20 || ip.len() < ihl {
            return (0, 0);
        }
        let mut ptype = pkt_type::IPV4;
        let mut st = 0u32;
        if rxcsum.is_set(Rxcsum::IPOFL) {
            st |= RxStatErr(0).with(RxStatErr::IPCS, 1).0;
            if ones_sum(&ip[..ihl], 0) != 0xFFFF {
                st |= RxStatErr(0).with(RxStatErr::IPE, 1).0;
            }
        }
        let total = usize::from(u16::from_be_bytes([ip[2], ip[3]])).min(ip.len());
        let frag = u16::from_be_bytes([ip[6], ip[7]]) & 0x3FFF != 0;
        if frag || total < ihl {
            return (ptype, st);
        }
        let l4 = &ip[ihl..total];
        let proto = ip[9];
        let (bit, ok) = match proto {
            6 if l4.len() >= 20 => {
                ptype |= pkt_type::TCP;
                (RxStatErr::TCPCS, l4_sum(ip, l4) == 0xFFFF)
            }
            17 if l4.len() >= 8 => {
                ptype |= pkt_type::UDP;
                let zero = l4[6] == 0 && l4[7] == 0;
                (RxStatErr::UDPCS, zero || l4_sum(ip, l4) == 0xFFFF)
            }
            _ => return (ptype, st),
        };
        if rxcsum.is_set(Rxcsum::TUOFL) {
            st |= RxStatErr(0).with(bit, 1).0;
            if !ok {
                st |= RxStatErr(0).with(RxStatErr::TCPE, 1).0;
            }
        }
        (ptype, st)
    }

    /// `RCTL`/RAR/MTA filtering (82576 datasheet §7.1.1 "Packet Filtering").
    fn accepts(&self, frame: &[u8], rctl: Rctl) -> bool {
        if frame.len() < 14 {
            return false;
        }
        let dst: [u8; 6] = frame[..6].try_into().unwrap();
        if dst == [0xff; 6] {
            return rctl.is_set(Rctl::BAM) || rctl.is_set(Rctl::MPE);
        }
        if dst[0] & 1 != 0 {
            if rctl.is_set(Rctl::MPE) {
                return true;
            }
            let hash = mc_hash(&dst, rctl.get(Rctl::MO));
            let word = self.get(regs::mta((hash >> 5) as usize & 0x7F).offset);
            return word & (1 << (hash & 0x1F)) != 0;
        }
        if rctl.is_set(Rctl::UPE) {
            return true;
        }
        (0..RAR_ENTRIES).any(|i| {
            let hi = Rah(self.get(regs::rah(i).offset));
            hi.is_set(Rah::AV) && mac_from_rar(self.get(regs::ral(i).offset), hi.0) == dst
        })
    }

    fn msix_mode(&self) -> bool {
        Gpie(self.get(regs::GPIE.offset)).is_set(Gpie::MSIX_MODE)
    }

    /// The MSI-X vector `IVAR` routes queue `q`'s Rx (or Tx) cause to
    /// (82576 datasheet §8.8.15: `IVAR[q & 7]`, Rx byte at bit 0 for
    /// queues 0..7 and bit 16 for 8..15, Tx one byte above).
    fn queue_vector(&self, q: usize, tx: bool) -> Option<u32> {
        let word = self.get(regs::ivar(q & 7).offset);
        let shift = if q & 8 != 0 { 16 } else { 0 } + if tx { 8 } else { 0 };
        let b = (word >> shift) & 0xFF;
        (b & 0x80 != 0).then_some(b & 0x1F)
    }

    /// `IVAR_MISC` bits 15:8: the vector for other causes.
    fn other_vector(&self) -> Option<u32> {
        let b = (self.get(regs::IVAR_MISC.offset) >> 8) & 0xFF;
        (b & 0x80 != 0).then_some(b & 0x1F)
    }

    /// A queue event: the legacy cause in `ICR`, and in MSI-X mode the
    /// queue's vector bit in `EICR`.
    fn raise_queue(&mut self, cause: Icr, q: usize, tx: bool) {
        let icr = self.get(regs::ICR.offset);
        self.set(regs::ICR.offset, icr | cause.0);
        if self.msix_mode()
            && let Some(v) = self.queue_vector(q, tx)
        {
            let e = self.get(regs::EICR.offset);
            self.set(regs::EICR.offset, e | (1 << v));
        }
    }

    /// An "other" cause (`LSC`, `DOUTSYNC`...) in `ICR`; in MSI-X mode it
    /// sets the other vector's `EICR` bit when enabled in `IMS`.
    fn raise_other(&mut self, causes: Icr) {
        let icr = self.get(regs::ICR.offset) | causes.0;
        self.set(regs::ICR.offset, icr);
        if self.msix_mode()
            && causes.0 & self.get(regs::IMS.offset) != 0
            && let Some(v) = self.other_vector()
        {
            let e = self.get(regs::EICR.offset);
            self.set(regs::EICR.offset, e | (1 << v));
        }
    }

    /// `STATUS` as the hardware reports it now.
    fn status(&self) -> Status {
        let ctrl = Ctrl(self.get(regs::CTRL.offset));
        let up = self.phy.link_up() && ctrl.is_set(Ctrl::SLU);
        let master =
            !ctrl.is_set(Ctrl::GIO_MASTER_DISABLE) || self.sticky(Fault::MasterNeverDisables);
        let (speed, fd) = self.phy.resolved();
        let mut s = Status(self.get(regs::STATUS.offset))
            .without(Status::LU)
            .without(Status::FD)
            .with(Status::SPEED, 0)
            .with(Status::GIO_MASTER_ENABLE, u32::from(master));
        if up {
            s = s.with(Status::LU, 1).with(Status::FD, u32::from(fd)).with(
                Status::SPEED,
                match speed {
                    1000 => Status::SPEED_1000,
                    100 => Status::SPEED_100,
                    _ => 0,
                },
            );
        }
        s
    }

    fn update_link_status(&mut self) {
        let up = self.status().is_set(Status::LU);
        if up != self.link_was_up {
            self.link_was_up = up;
            self.raise_other(Icr(0).with(Icr::LSC, 1));
        }
    }

    /// Walk queue `q`'s Tx ring from `TDH` to `TDT` (82576 datasheet §7.2).
    fn process_tx(&mut self, bus: &mut Bus, q: usize) {
        if !Tctl(self.get(regs::TCTL.offset)).is_set(Tctl::EN)
            || !Txdctl(self.get(regs::txdctl(q).offset)).is_set(Txdctl::QUEUE_ENABLE)
            || self.sticky(Fault::TxWritebackWithheld)
        {
            return;
        }
        let count = (self.get(regs::tdlen(q).offset) as usize) / DESC_SIZE;
        if count == 0 {
            return;
        }
        let base = (u64::from(self.get(regs::tdbah(q).offset)) << 32)
            | u64::from(self.get(regs::tdbal(q).offset));
        let tdt = self.get(regs::tdt(q).offset) as usize;
        let mut tdh = self.get(regs::tdh(q).offset) as usize;
        if tdt >= count || tdh >= count {
            self.bad_descriptors += 1;
            return;
        }
        let mut any = false;
        let mut first: Option<TxData> = None;
        let mut vle = false;
        while tdh != tdt {
            let desc = BusAddr(base + (tdh * DESC_SIZE) as u64);
            let mut d = [0u8; DESC_SIZE];
            bus.read(desc, &mut d);
            let cmd = TxCmd(d[11]);
            match tx_desc_kind(&d) {
                TxDescKind::Context => {
                    let c = TxContext::decode(&d);
                    self.contexts[q].0[usize::from(c.idx & 1)] = c;
                }
                TxDescKind::Data => {
                    let x = TxData::decode(&d);
                    if self.partial[q].is_empty() && first.is_none() {
                        first = Some(x);
                        vle = x.cmd.is_set(TxCmd::VLE);
                    }
                    let mut buf = vec![0u8; usize::from(x.len)];
                    bus.read(BusAddr(x.addr), &mut buf);
                    self.partial[q].extend_from_slice(&buf);
                    if x.cmd.is_set(TxCmd::EOP) {
                        let f = first.take().unwrap_or(x);
                        let frame = std::mem::take(&mut self.partial[q]);
                        self.emit(bus, q, frame, &f, vle);
                    }
                }
                TxDescKind::Legacy | TxDescKind::Unknown => self.bad_descriptors += 1,
            }
            if cmd.is_set(TxCmd::RS) {
                // Advanced write-back: the upper dword becomes the status.
                bus.write(desc.offset(12), &STAT_DD.to_le_bytes());
                self.tx_completions += 1;
                any = true;
            }
            tdh = (tdh + 1) % count;
        }
        self.set(regs::tdh(q).offset, tdh as u32);
        if any {
            self.raise_queue(Icr(0).with(Icr::TXDW, 1), q, true);
        }
    }

    /// A complete frame leaves: offloads, VLAN insertion, statistics,
    /// loopback.
    fn emit(&mut self, bus: &mut Bus, q: usize, mut frame: Vec<u8>, first: &TxData, vle: bool) {
        let ctx = self.contexts[q].0[usize::from(first.idx & 1)];
        if first.cmd.is_set(TxCmd::TSE) {
            self.tso_frames += 1;
        } else {
            let mac = usize::from(ctx.maclen);
            let ipl = usize::from(ctx.iplen);
            if first.popts & POPTS_IXSM != 0 && frame.len() >= mac + ipl.max(20) {
                frame[mac + 10] = 0;
                frame[mac + 11] = 0;
                let s = !ones_sum(&frame[mac..mac + ipl.max(20)], 0);
                frame[mac + 10..mac + 12].copy_from_slice(&s.to_be_bytes());
            }
            if first.popts & POPTS_TXSM != 0 {
                let start = mac + ipl;
                let field = match ctx.l4 {
                    L4Type::Tcp => Some(16),
                    L4Type::Udp => Some(6),
                    _ => None,
                };
                if let Some(f) = field
                    && frame.len() >= start + f + 2
                {
                    // The stack seeds the field with the pseudo-header sum.
                    let mut s = !ones_sum(&frame[start..], 0);
                    if s == 0 && ctx.l4 == L4Type::Udp {
                        s = 0xFFFF;
                    }
                    frame[start + f..start + f + 2].copy_from_slice(&s.to_be_bytes());
                }
            }
        }
        if vle && frame.len() >= 12 {
            let vet = self.get(regs::VET.offset) as u16;
            let mut tag = vet.to_be_bytes().to_vec();
            tag.extend_from_slice(&ctx.vlan.to_be_bytes());
            frame.splice(12..12, tag);
        }
        self.stat_add(stats::GPTC, 1);
        self.stat_add(stats::TPT, 1);
        self.stat_add(stats::GOTCL, frame.len() as u64 + 4);
        let loopback = self.cfg.loopback || Rctl(self.get(regs::RCTL.offset)).get(Rctl::LBM) == 1;
        if loopback {
            self.inject_frame_on(bus, 0, &frame);
        }
        self.transmitted.push_back(frame);
    }

    fn mdic_write(&mut self, v: u32) {
        let m = Mdic(v);
        let reg = m.get(Mdic::REG) as u16;
        let mut out = m.without(Mdic::READY).without(Mdic::ERROR);
        if self.take_once(Fault::MdicNeverReady) {
            self.set(regs::MDIC.offset, out.0);
            self.mdic_ready_at = None;
            return;
        }
        if self.take_once(Fault::MdicError) || m.get(Mdic::PHY) != 1 {
            out = out.with(Mdic::ERROR, 1);
        } else {
            match m.get(Mdic::OP) {
                Mdic::OP_READ => {
                    out = out.with(Mdic::DATA, u32::from(self.phy.read(reg)));
                }
                Mdic::OP_WRITE => {
                    if self.phy.write(reg, m.get(Mdic::DATA) as u16) {
                        self.start_autoneg();
                    }
                    self.update_link_status();
                }
                _ => out = out.with(Mdic::ERROR, 1),
            }
        }
        if self.cfg.mdic_latency.is_zero() {
            self.set(regs::MDIC.offset, out.with(Mdic::READY, 1).0);
            self.mdic_ready_at = None;
        } else {
            self.set(regs::MDIC.offset, out.0);
            self.mdic_ready_at = Some(self.now + self.cfg.mdic_latency);
        }
    }

    fn eerd_write(&mut self, v: u32) {
        let e = Eerd(v);
        if !e.is_set(Eerd::START) {
            self.set(regs::EERD.offset, v);
            return;
        }
        let addr = e.get(Eerd::ADDR) as usize;
        let data = *self.nvm.get(addr).unwrap_or(&0xFFFF);
        let out = Eerd(0)
            .with(Eerd::ADDR, addr as u32)
            .with(Eerd::DATA, u32::from(data));
        if self.take_once(Fault::EerdNeverDone) {
            self.set(regs::EERD.offset, out.0);
            self.eerd_done_at = None;
        } else if self.cfg.eerd_latency.is_zero() {
            self.set(regs::EERD.offset, out.with(Eerd::DONE, 1).0);
        } else {
            self.set(regs::EERD.offset, out.0);
            self.eerd_done_at = Some(self.now + self.cfg.eerd_latency);
        }
    }

    fn tx_queue_of(off: usize) -> Option<usize> {
        (0..QUEUES).find(|&q| regs::tdt(q).offset == off)
    }
    fn txdctl_queue_of(off: usize) -> Option<usize> {
        (0..QUEUES).find(|&q| regs::txdctl(q).offset == off)
    }
    fn rx_queue_of(off: usize) -> Option<usize> {
        (0..QUEUES).find(|&q| regs::rdt(q).offset == off)
    }

    fn write_reg(&mut self, bus: &mut Bus, off: usize, v: u32) {
        match off {
            o if o == regs::CTRL.offset => {
                let c = Ctrl(v);
                if c.is_set(Ctrl::RST) || c.is_set(Ctrl::DEV_RST) {
                    self.mac_reset();
                    self.auto_rd_at = if self.take_once(Fault::AutoRdNeverDone) {
                        None
                    } else {
                        Some(self.now + self.cfg.reset_latency)
                    };
                    self.update_link_status();
                    return;
                }
                if c.is_set(Ctrl::PHY_RST) {
                    let partner = self.phy.partner;
                    self.phy.reset();
                    self.phy.partner = partner;
                    self.start_autoneg();
                }
                self.set(off, c.without(Ctrl::PHY_RST).0);
                self.update_link_status();
            }
            o if o == regs::STATUS.offset => {
                // DEV_RST_SET is write-1-to-clear; the rest is read only.
                let s = Status(self.get(off)).without(Status::DEV_RST_SET);
                self.set(off, s.0);
            }
            o if o == regs::EECD.offset => {
                let cur = Eecd(self.get(off));
                let e = Eecd(v);
                let next = Eecd(cur.0)
                    .with(Eecd::REQ, e.get(Eecd::REQ))
                    .with(Eecd::GNT, e.get(Eecd::REQ))
                    .with(Eecd::SK, e.get(Eecd::SK))
                    .with(Eecd::CS, e.get(Eecd::CS))
                    .with(Eecd::DI, e.get(Eecd::DI));
                self.set(off, next.0);
            }
            o if o == regs::EERD.offset => self.eerd_write(v),
            o if o == regs::MDIC.offset => self.mdic_write(v),
            o if o == regs::SWSM.offset => {
                let s = Swsm(v);
                let cur = Swsm(self.get(off));
                // SMBI: cleared by writing 0, set by hardware on read.
                let smbi = if s.is_set(Swsm::SMBI) {
                    cur.get(Swsm::SMBI)
                } else {
                    0
                };
                self.set(off, s.with(Swsm::SMBI, smbi).0);
            }
            o if o == regs::SW_FW_SYNC.offset => self.set(off, v & 0xFFFF),
            o if o == regs::ICR.offset => {
                let cur = self.get(off);
                self.set(off, cur & !v);
            }
            o if o == regs::ICS.offset => self.raise_other(Icr(v)),
            o if o == regs::IMS.offset => {
                let cur = self.get(off);
                self.set(off, cur | v);
                // Pending causes now enabled reach the other vector.
                let pending = self.get(regs::ICR.offset) & v;
                if pending != 0 {
                    self.raise_other(Icr(pending));
                }
            }
            o if o == regs::IMC.offset => {
                let cur = self.get(regs::IMS.offset);
                self.set(regs::IMS.offset, cur & !v);
            }
            o if o == regs::EICS.offset => {
                let cur = self.get(regs::EICR.offset);
                self.set(regs::EICR.offset, cur | v);
            }
            o if o == regs::EIMS.offset => {
                let cur = self.get(off);
                self.set(off, cur | v);
            }
            o if o == regs::EIMC.offset => {
                let cur = self.get(regs::EIMS.offset);
                self.set(regs::EIMS.offset, cur & !v);
            }
            o if o == regs::EICR.offset => {
                let cur = self.get(off);
                self.set(off, cur & !v);
            }
            o if o == regs::TCTL.offset => {
                self.set(off, v);
                for q in 0..QUEUES {
                    self.process_tx(bus, q);
                }
            }
            o if o == regs::RCTL.offset => {
                self.set(off, v);
                self.deliver_pending(bus);
            }
            o if stats::RANGE.contains(&o) || o == stats::SCVPC => {}
            o => {
                if let Some(q) = Self::tx_queue_of(o) {
                    self.set(off, v);
                    self.process_tx(bus, q);
                } else if let Some(q) = Self::txdctl_queue_of(o) {
                    self.set(off, v);
                    self.process_tx(bus, q);
                } else if Self::rx_queue_of(o).is_some() {
                    self.set(off, v);
                    self.deliver_pending(bus);
                } else {
                    self.set(off, v);
                }
            }
        }
    }

    fn read_reg(&mut self, off: usize) -> u32 {
        match off {
            o if o == regs::STATUS.offset => self.status().0,
            o if o == regs::ICR.offset => {
                let icr = self.get(off);
                let ims = self.get(regs::IMS.offset);
                let asserted = icr & ims != 0;
                let v = if asserted {
                    Icr(icr).with(Icr::INT_ASSERTED, 1).0
                } else {
                    icr
                };
                // Read-to-clear when the interrupt was ours, with
                // GPIE.NSICR, or with every cause masked (§8.8.1).
                let nsicr = Gpie(self.get(regs::GPIE.offset)).is_set(Gpie::NSICR);
                if asserted || nsicr || ims == 0 {
                    self.set(off, 0);
                }
                if asserted {
                    let iam = self.get(regs::IAM.offset);
                    self.set(regs::IMS.offset, ims & !iam);
                }
                v
            }
            o if o == regs::EICR.offset => {
                let v = self.get(off);
                self.set(off, 0);
                v
            }
            o if o == regs::SWSM.offset => {
                let s = Swsm(self.get(off));
                if self.sticky(Fault::SwsmStuck) {
                    return s.with(Swsm::SMBI, 1).0;
                }
                if !s.is_set(Swsm::SMBI) {
                    self.set(off, s.with(Swsm::SMBI, 1).0);
                }
                s.0
            }
            o if o == regs::SW_FW_SYNC.offset => {
                let fw = if self.sticky(Fault::FirmwareHoldsSwFwSync) {
                    0x0FFF_0000
                } else {
                    0
                };
                self.get(off) | fw
            }
            o if o == regs::EEMNGCTL.offset => {
                if self.sticky(Fault::CfgDoneNeverSet) {
                    0
                } else {
                    Eemngctl(0)
                        .with(Eemngctl::CFG_DONE_PORT_0, 1)
                        .with(Eemngctl::CFG_DONE_PORT_1, 1)
                        .with(Eemngctl::CFG_DONE_PORT_2, 1)
                        .with(Eemngctl::CFG_DONE_PORT_3, 1)
                        .0
                }
            }
            stats::GORCL | stats::GOTCL => *self.stats.get(&off).unwrap_or(&0) as u32,
            stats::GORCH | stats::GOTCH => {
                let lo = off - 4;
                (self.stats.remove(&lo).unwrap_or(0) >> 32) as u32
            }
            o if stats::RANGE.contains(&o) => self.stats.remove(&o).unwrap_or(0) as u32,
            _ => self.get(off),
        }
    }

    fn deliver_pending(&mut self, bus: &mut Bus) {
        while let Some((q, f)) = self.pending_rx.pop_front() {
            if !self.inject_frame_on(bus, q, &f) {
                self.rx_dropped -= 1;
                self.pending_rx.push_front((q, f));
                break;
            }
        }
    }

    fn advance(&mut self, now: Instant) {
        self.now = now.max(self.now);
        if let Some(t) = self.auto_rd_at
            && self.now >= t
        {
            self.auto_rd_at = None;
            let e = Eecd(self.get(regs::EECD.offset)).with(Eecd::AUTO_RD, 1);
            self.set(regs::EECD.offset, e.0);
        }
        if let Some(t) = self.mdic_ready_at
            && self.now >= t
        {
            self.mdic_ready_at = None;
            let m = Mdic(self.get(regs::MDIC.offset)).with(Mdic::READY, 1);
            self.set(regs::MDIC.offset, m.0);
        }
        if let Some(t) = self.eerd_done_at
            && self.now >= t
        {
            self.eerd_done_at = None;
            let e = Eerd(self.get(regs::EERD.offset)).with(Eerd::DONE, 1);
            self.set(regs::EERD.offset, e.0);
        }
        if let Some(t) = self.phy.aneg_done_at
            && self.now >= t
        {
            self.phy.aneg_done_at = None;
            self.phy.aneg_done = true;
        }
        self.update_link_status();
    }

    fn next_wake(&self) -> Option<Instant> {
        [
            self.auto_rd_at,
            self.mdic_ready_at,
            self.eerd_done_at,
            self.phy.aneg_done_at,
        ]
        .into_iter()
        .flatten()
        .min()
    }
}

impl DwordRegs for IgbModel {
    fn read_dword(&mut self, _bus: &mut Bus, offset: usize) -> u32 {
        self.read_reg(offset)
    }
    fn write_dword(&mut self, bus: &mut Bus, offset: usize, value: u32) {
        self.write_reg(bus, offset, value);
    }
}

impl Device for IgbModel {
    fn mmio_read(&mut self, bus: &mut Bus, offset: usize, width: Width) -> u64 {
        if self.vanished || offset + width.bytes() > BAR0_SIZE {
            return width.mask();
        }
        self.read_dwords(bus, offset, width)
    }

    fn mmio_write(&mut self, bus: &mut Bus, offset: usize, width: Width, value: u64) {
        if self.vanished || offset + width.bytes() > BAR0_SIZE {
            return;
        }
        self.write_dwords(bus, offset, width, value);
    }

    fn tick(&mut self, bus: &mut Bus, now: Instant) -> Option<Instant> {
        self.advance(now);
        for q in 0..QUEUES {
            self.process_tx(bus, q);
        }
        self.deliver_pending(bus);
        self.next_wake()
    }

    /// The legacy/MSI line: `ICR & IMS`; in MSI-X mode, any enabled
    /// extended cause.
    fn irq_asserted(&self) -> bool {
        if self.vanished {
            return false;
        }
        if self.msix_mode() {
            self.get(regs::EICR.offset) & self.get(regs::EIMS.offset) != 0
        } else {
            self.get(regs::ICR.offset) & self.get(regs::IMS.offset) != 0
        }
    }

    /// In MSI-X mode each bit of `EICR & EIMS` is a vector; otherwise the
    /// line is vector 0.
    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.msix_mode() {
            return if self.irq_asserted() {
                vec![0]
            } else {
                Vec::new()
            };
        }
        if self.vanished {
            return Vec::new();
        }
        let bits = self.get(regs::EICR.offset) & self.get(regs::EIMS.offset);
        (0..32u16).filter(|v| bits & (1 << v) != 0).collect()
    }
}

/// An NVM image of `words` words for `mac` with a valid checksum over
/// words `0..=0x3F` (82576 datasheet §6.1): MAC in words 0..3, LED
/// configuration in word 4, init control 2 (word 0x0F) asking for full
/// flow control, no alternate MAC address (word 0x37), the rest blank.
#[must_use]
pub fn nvm_image(mac: [u8; 6], words: usize) -> Vec<u16> {
    let mut w = vec![0xFFFFu16; words.max(0x40)];
    for x in &mut w[..0x40] {
        *x = 0;
    }
    w[0] = u16::from_le_bytes([mac[0], mac[1]]);
    w[1] = u16::from_le_bytes([mac[2], mac[3]]);
    w[2] = u16::from_le_bytes([mac[4], mac[5]]);
    w[0x04] = 0x8911; // ID LED settings (ID_LED_DEFAULT)
    w[0x0A] = 0x0C03; // init control 1
    w[0x0B] = 0x0000; // subsystem id
    w[0x0C] = VENDOR_INTEL;
    w[0x0D] = DEVICE_82576;
    w[0x0E] = VENDOR_INTEL;
    w[0x0F] = 0x3000; // init control 2: PAUSE | ASM_DIR
    w[0x24] = 0x0000; // init control 3 port A: internal MDIO
    w[0x37] = 0xFFFF; // alternate MAC address pointer: none
    w[0x3F] = checksum_word(&w[..0x3F]);
    w
}

/// Configuration space of the model's PCI function: `8086:10c9` class
/// Ethernet, with PCI power management, MSI, MSI-X (10 vectors, table and
/// PBA in BAR3) and a version-2 PCI Express capability.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let _ = cfg;
    let mut c = ConfigBytes::new()
        .with_id(PciId::new(VENDOR_INTEL, DEVICE_82576))
        .with_revision(1)
        .with_class(0x02_0000)
        .with_subsystem(PciId::new(VENDOR_INTEL, 0xA03C));
    c.add_capability(0x01, 8, &[0x03, 0x00]); // PM
    c.add_capability(0x05, 24, &[0x80, 0x01]); // MSI, 64-bit, per-vector mask
    let mut msix = Vec::new();
    msix.extend_from_slice(&9u16.to_le_bytes()); // table size 10
    msix.extend_from_slice(&3u32.to_le_bytes()); // table: BAR3 + 0
    msix.extend_from_slice(&(0x2000u32 | 3).to_le_bytes()); // PBA: BAR3 + 0x2000
    c.add_capability(0x11, 12, &msix);
    c.add_capability(0x10, 0x3C, &0x0002u16.to_le_bytes()); // PCIe v2 endpoint
    c
}

/// The ones' complement sum (RFC 1071) of `data` added to `seed`.
fn ones_sum(data: &[u8], seed: u32) -> u16 {
    let mut s = seed;
    let (pairs, rest) = data.as_chunks::<2>();
    for c in pairs {
        s += u32::from(u16::from_be_bytes(*c));
    }
    if let [b] = rest {
        s += u32::from(*b) << 8;
    }
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    s as u16
}

/// TCP/UDP checksum over the IPv4 pseudo-header and `l4`, not inverted
/// (0xFFFF when the segment's checksum is right).
fn l4_sum(ip: &[u8], l4: &[u8]) -> u16 {
    let mut pseudo = [0u8; 12];
    pseudo[..8].copy_from_slice(&ip[12..20]);
    pseudo[9] = ip[9];
    pseudo[10..12].copy_from_slice(&(l4.len() as u16).to_be_bytes());
    let p = ones_sum(&pseudo, 0);
    ones_sum(l4, u32::from(p))
}

/// The Ethernet FCS (CRC-32, reflected, as transmitted little-endian).
#[must_use]
pub fn ether_crc(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_igb::nvm::checksum_of;

    fn bus() -> Bus {
        Bus::new(BusAddr(0x10_0000))
    }

    fn rd(m: &mut IgbModel, b: &mut Bus, off: usize) -> u32 {
        m.mmio_read(b, off, Width::W32) as u32
    }
    fn wr(m: &mut IgbModel, b: &mut Bus, off: usize, v: u32) {
        m.mmio_write(b, off, Width::W32, u64::from(v));
    }

    fn mdic(m: &mut IgbModel, b: &mut Bus, op: u32, reg: u32, data: u16) -> Mdic {
        let v = Mdic(0)
            .with(Mdic::DATA, u32::from(data))
            .with(Mdic::REG, reg)
            .with(Mdic::PHY, 1)
            .with(Mdic::OP, op);
        wr(m, b, regs::MDIC.offset, v.0);
        Mdic(rd(m, b, regs::MDIC.offset))
    }

    #[test]
    fn nvm_checksum_and_eerd() {
        let img = nvm_image(DEFAULT_MAC, 256);
        assert_eq!(checksum_of(&img[..0x40]), 0xBABA);
        assert_eq!(img.len(), 256);
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        wr(
            &mut m,
            &mut b,
            regs::EERD.offset,
            Eerd(0).with(Eerd::START, 1).with(Eerd::ADDR, 1).0,
        );
        let e = Eerd(rd(&mut m, &mut b, regs::EERD.offset));
        assert!(e.is_set(Eerd::DONE));
        assert_eq!(e.get(Eerd::DATA), 0x1200);
        let eecd = Eecd(rd(&mut m, &mut b, regs::EECD.offset));
        assert!(eecd.is_set(Eecd::PRES) && eecd.is_set(Eecd::AUTO_RD));
        assert_eq!(pure_igb::nvm::word_size_from_eecd(eecd), 256);
        m.inject(Fault::BadChecksum);
        assert_ne!(checksum_of(&m.nvm[..0x40]), 0xBABA);
        m.clear_faults();
        assert_eq!(checksum_of(&m.nvm[..0x40]), 0xBABA);
    }

    #[test]
    fn mdic_phy_id_paging_and_errors() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        let r = mdic(&mut m, &mut b, Mdic::OP_READ, 2, 0);
        assert!(r.is_set(Mdic::READY) && !r.is_set(Mdic::ERROR));
        assert_eq!(r.get(Mdic::DATA), 0x02A8);
        assert_eq!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 3, 0).get(Mdic::DATA),
            0x0390
        );
        // IGP paging: select 0x12 through register 31, read port ctrl.
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 31, 0x12);
        assert_eq!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 0x12, 0).get(Mdic::DATA),
            u32::from(mii::IGP_PSCR_AUTO_MDIX)
        );
        // Wrong PHY address.
        wr(
            &mut m,
            &mut b,
            regs::MDIC.offset,
            Mdic(0).with(Mdic::PHY, 2).with(Mdic::OP, Mdic::OP_READ).0,
        );
        assert!(Mdic(rd(&mut m, &mut b, regs::MDIC.offset)).is_set(Mdic::ERROR));
        m.inject(Fault::MdicNeverReady);
        assert!(!mdic(&mut m, &mut b, Mdic::OP_READ, 2, 0).is_set(Mdic::READY));
        m.inject(Fault::UnknownPhyId);
        assert_eq!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 2, 0).get(Mdic::DATA),
            0x1234
        );
    }

    #[test]
    fn reset_defaults_link_and_lsc() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        wr(
            &mut m,
            &mut b,
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::RST, 1).0,
        );
        assert!(!Eecd(rd(&mut m, &mut b, regs::EECD.offset)).is_set(Eecd::AUTO_RD));
        assert_eq!(
            m.tick(&mut b, Instant::ZERO + Duration::from_millis(2)),
            Some(Instant::ZERO + Duration::from_millis(500))
        );
        assert!(Eecd(rd(&mut m, &mut b, regs::EECD.offset)).is_set(Eecd::AUTO_RD));
        assert_eq!(
            mac_from_rar(
                rd(&mut m, &mut b, regs::ral(0).offset),
                rd(&mut m, &mut b, regs::rah(0).offset)
            ),
            DEFAULT_MAC
        );
        assert!(Txdctl(rd(&mut m, &mut b, regs::txdctl(0).offset)).is_set(Txdctl::QUEUE_ENABLE));
        // GIO master disable drains at once.
        wr(
            &mut m,
            &mut b,
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::GIO_MASTER_DISABLE, 1).0,
        );
        assert!(!Status(rd(&mut m, &mut b, regs::STATUS.offset)).is_set(Status::GIO_MASTER_ENABLE));
        // SLU + autoneg done -> LU, LSC.
        wr(&mut m, &mut b, regs::IMS.offset, Icr(0).with(Icr::LSC, 1).0);
        wr(
            &mut m,
            &mut b,
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::SLU, 1).0,
        );
        assert!(!m.link_up());
        m.tick(&mut b, Instant::ZERO + Duration::from_millis(600));
        let s = Status(rd(&mut m, &mut b, regs::STATUS.offset));
        assert!(s.is_set(Status::LU) && s.is_set(Status::FD));
        assert_eq!(s.get(Status::SPEED), Status::SPEED_1000);
        assert!(m.irq_asserted());
        let icr = Icr(rd(&mut m, &mut b, regs::ICR.offset));
        assert!(icr.is_set(Icr::LSC) && icr.is_set(Icr::INT_ASSERTED));
        assert_eq!(rd(&mut m, &mut b, regs::ICR.offset), 0, "read to clear");
        // BMSR latches low across a drop.
        m.set_link(false);
        assert!(!m.link_up());
        m.set_link(true);
        m.tick(&mut b, Instant::ZERO + Duration::from_millis(1200));
        assert_eq!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 1, 0).get(Mdic::DATA)
                & u32::from(mii::SR_LINK_STATUS),
            0
        );
        assert_ne!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 1, 0).get(Mdic::DATA)
                & u32::from(mii::SR_LINK_STATUS),
            0
        );
    }

    #[test]
    fn semaphores() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        assert!(!Swsm(rd(&mut m, &mut b, regs::SWSM.offset)).is_set(Swsm::SMBI));
        assert!(Swsm(rd(&mut m, &mut b, regs::SWSM.offset)).is_set(Swsm::SMBI));
        wr(
            &mut m,
            &mut b,
            regs::SWSM.offset,
            Swsm(0).with(Swsm::SWESMBI, 1).0,
        );
        let s = Swsm(rd(&mut m, &mut b, regs::SWSM.offset));
        assert!(s.is_set(Swsm::SWESMBI) && !s.is_set(Swsm::SMBI));
        m.inject(Fault::FirmwareHoldsSwFwSync);
        assert_ne!(rd(&mut m, &mut b, regs::SW_FW_SYNC.offset) & 0x0002_0000, 0);
    }

    fn ring(b: &mut Bus, m: &mut IgbModel, tx: bool, n: usize) -> BusAddr {
        let base = b.alloc(n * DESC_SIZE, 128);
        let (bal, len) = if tx {
            (regs::tdbal(0).offset, regs::tdlen(0).offset)
        } else {
            (regs::rdbal(0).offset, regs::rdlen(0).offset)
        };
        wr(m, b, bal, base.0 as u32);
        wr(m, b, len, (n * DESC_SIZE) as u32);
        base
    }

    #[test]
    fn tx_gathers_inserts_vlan_and_writes_dd() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        let base = ring(&mut b, &mut m, true, 8);
        let buf = b.alloc(64, 64);
        let payload: Vec<u8> = (0..60u8).collect();
        b.write(buf, &payload);
        let ctx = TxContext {
            vlan: 0x0123,
            ..TxContext::default()
        };
        b.write(base, &ctx.encode());
        let cmd = TxCmd(0).with(TxCmd::DEXT, 1).with(TxCmd::IFCS, 1);
        let d0 = TxData {
            addr: buf.0,
            len: 20,
            cmd: cmd.with(TxCmd::VLE, 1),
            paylen: 60,
            ..TxData::default()
        };
        let d1 = TxData {
            addr: buf.0 + 20,
            len: 40,
            cmd: cmd.with(TxCmd::EOP, 1).with(TxCmd::RS, 1),
            ..TxData::default()
        };
        b.write(base.offset(16), &d0.encode());
        b.write(base.offset(32), &d1.encode());
        wr(
            &mut m,
            &mut b,
            regs::IMS.offset,
            Icr(0).with(Icr::TXDW, 1).0,
        );
        wr(
            &mut m,
            &mut b,
            regs::TCTL.offset,
            Tctl(0).with(Tctl::EN, 1).0,
        );
        wr(&mut m, &mut b, regs::tdt(0).offset, 3);
        assert_eq!(rd(&mut m, &mut b, regs::tdh(0).offset), 3);
        let f = m.take_transmitted().unwrap();
        assert_eq!(f.len(), 64);
        assert_eq!(&f[12..16], &[0x81, 0x00, 0x01, 0x23]);
        assert_eq!(&f[..12], &payload[..12]);
        assert_eq!(&f[16..], &payload[12..]);
        assert_eq!(b.read_u32_le(base.offset(32 + 12)) & STAT_DD, STAT_DD);
        assert_eq!(b.read_u32_le(base.offset(16 + 12)) & STAT_DD, 0);
        assert!(m.irq_asserted());
        assert_eq!(rd(&mut m, &mut b, stats::GPTC), 1);
        assert_eq!(rd(&mut m, &mut b, stats::GPTC), 0);
        // A Tx hang: nothing moves.
        m.inject(Fault::TxWritebackWithheld);
        b.write(base.offset(48), &d1.encode());
        wr(&mut m, &mut b, regs::tdt(0).offset, 4);
        assert_eq!(rd(&mut m, &mut b, regs::tdh(0).offset), 3);
    }

    #[test]
    fn rx_filters_strips_vlan_splits_and_counts() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        let base = ring(&mut b, &mut m, false, 8);
        let bufs = b.alloc(8 * 1024, 1024);
        for i in 0..8u64 {
            b.write_u64_le(base.offset(i * 16), bufs.0 + i * 1024);
        }
        wr(
            &mut m,
            &mut b,
            regs::srrctl(0).offset,
            Srrctl(0).with(Srrctl::BSIZEPKT, 1).0,
        );
        wr(
            &mut m,
            &mut b,
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::VME, 1).0,
        );
        wr(
            &mut m,
            &mut b,
            regs::RCTL.offset,
            Rctl(0).with(Rctl::EN, 1).with(Rctl::SECRC, 1).0,
        );
        wr(&mut m, &mut b, regs::rdt(0).offset, 7);
        let mut frame = vec![0u8; 1500];
        frame[..6].copy_from_slice(&DEFAULT_MAC);
        frame[12..14].copy_from_slice(&[0x81, 0x00]);
        frame[14..16].copy_from_slice(&[0x00, 0x05]);
        frame[16..18].copy_from_slice(&[0x88, 0xB5]);
        assert!(m.inject_frame(&mut b, &frame));
        assert_eq!(rd(&mut m, &mut b, regs::rdh(0).offset), 2);
        let wb0 = {
            let mut d = [0u8; 16];
            b.read(base, &mut d);
            RxWriteback::decode(&d)
        };
        assert_eq!(wb0.length, 1024);
        assert!(wb0.status_error.is_set(RxStatErr::DD) && !wb0.status_error.is_set(RxStatErr::EOP));
        let mut d = [0u8; 16];
        b.read(base.offset(16), &mut d);
        let wb1 = RxWriteback::decode(&d);
        assert_eq!(wb1.length, 1500 - 4 - 1024);
        assert!(wb1.status_error.is_set(RxStatErr::EOP) && wb1.status_error.is_set(RxStatErr::VP));
        assert_eq!(wb1.vlan, 5);
        // Not ours, no BAM: dropped.
        let mut other = frame.clone();
        other[..6].copy_from_slice(&[2, 0, 0, 0, 0, 1]);
        assert!(!m.inject_frame(&mut b, &other));
        other[..6].copy_from_slice(&[0xff; 6]);
        assert!(!m.inject_frame(&mut b, &other));
        assert_eq!(rd(&mut m, &mut b, stats::GPRC), 1);
        // Ring exhaustion counts a missed packet.
        for _ in 0..2 {
            m.inject_frame(&mut b, &frame);
        }
        assert!(!m.inject_frame(&mut b, &frame));
        assert!(rd(&mut m, &mut b, stats::MPC) >= 1);
    }

    #[test]
    fn rx_checksum_status() {
        let m = IgbModel::new(ModelConfig::default());
        let mut f = vec![0u8; 14 + 20 + 8 + 4];
        f[12..14].copy_from_slice(&[0x08, 0x00]);
        let ip = &mut f[14..34];
        ip[0] = 0x45;
        ip[2..4].copy_from_slice(&32u16.to_be_bytes());
        ip[8] = 64;
        ip[9] = 17;
        ip[12..16].copy_from_slice(&[10, 0, 2, 15]);
        ip[16..20].copy_from_slice(&[10, 0, 2, 2]);
        let s = !ones_sum(ip, 0);
        ip[10..12].copy_from_slice(&s.to_be_bytes());
        f[34 + 4..34 + 6].copy_from_slice(&12u16.to_be_bytes());
        let (pt, st) = m.rx_checksum(&f);
        assert_eq!(pt, pkt_type::IPV4 | pkt_type::UDP);
        let se = RxStatErr(st);
        assert!(se.is_set(RxStatErr::IPCS) && se.is_set(RxStatErr::UDPCS));
        assert!(!se.is_set(RxStatErr::IPE) && !se.is_set(RxStatErr::TCPE));
        f[20] ^= 1;
        assert!(RxStatErr(m.rx_checksum(&f).1).is_set(RxStatErr::IPE));
    }

    #[test]
    fn msix_routing() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        wr(
            &mut m,
            &mut b,
            regs::GPIE.offset,
            Gpie(0)
                .with(Gpie::MSIX_MODE, 1)
                .with(Gpie::EIAME, 1)
                .with(Gpie::NSICR, 1)
                .0,
        );
        wr(&mut m, &mut b, regs::IVAR_MISC.offset, 0x80 << 8);
        wr(&mut m, &mut b, regs::ivar(0).offset, 0x81 | (0x81 << 8));
        wr(&mut m, &mut b, regs::EIMS.offset, 0b11);
        wr(&mut m, &mut b, regs::EIAC.offset, 0b10);
        wr(&mut m, &mut b, regs::EIAM.offset, 0b10);
        wr(&mut m, &mut b, regs::IMS.offset, Icr(0).with(Icr::LSC, 1).0);
        wr(&mut m, &mut b, regs::ICS.offset, Icr(0).with(Icr::LSC, 1).0);
        assert_eq!(m.asserted_vectors(), vec![0]);
        m.raise_queue(Icr(0).with(Icr::RXT0, 1), 0, false);
        assert_eq!(m.asserted_vectors(), vec![0, 1]);
        m.deliver_vector(1);
        assert_eq!(m.asserted_vectors(), vec![0]);
        assert_eq!(rd(&mut m, &mut b, regs::EIMS.offset), 0b01);
        assert_eq!(rd(&mut m, &mut b, regs::EICR.offset), 0b01);
        assert_eq!(m.asserted_vectors(), Vec::<u16>::new());
    }

    #[test]
    fn vanish_reads_all_ones() {
        let mut m = IgbModel::new(ModelConfig::default());
        let mut b = bus();
        m.vanish();
        assert_eq!(rd(&mut m, &mut b, regs::STATUS.offset), u32::MAX);
    }

    #[test]
    fn pci_config_space() {
        use pure_hw::PciConfig;
        let c = pci_config(&ModelConfig::default());
        assert_eq!(PciId::read_from(&c), PciId::new(0x8086, 0x10C9));
        assert!(c.find_capability(0x11).is_some());
        assert!(c.find_capability(0x10).is_some());
    }

    #[test]
    fn crc_known_value() {
        assert_eq!(ether_crc(b"123456789"), 0xCBF4_3926);
    }
}
