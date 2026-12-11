//! # pure-igc-model
//!
//! A software Intel I225/I226 implementing [`pure_sim::Device`], written
//! from the I225 datasheet's register descriptions and what Linux's igc
//! expects of the silicon, for exercising `pure-igc`. QEMU has no igc
//! device, so this model is the only thing the driver runs against.
//!
//! * a register file with the side effects that matter: `CTRL.RST` (MAC
//!   reset to power-on defaults, `EECD.AUTO_RD` after a delay, `RAR[0]`
//!   from the NVM; the PHY is not reset), `CTRL.PHY_RST` with the
//!   `PHPM.RST_COMP` handshake, `GIO_MASTER_DISABLE`, the flash interface
//!   (`EERD`/`EEWR` on a shadow RAM with a valid checksum,
//!   `EECD.FLUPD`/`FLUDONE` committing it to "flash"), `SWSM` read-to-set
//!   `SMBI` and latching `SWESMBI`, `SW_FW_SYNC` with firmware-owned bits,
//!   `ICR` (at `0x1500`) read-to-clear with `INT_ASSERTED`, `IAM`, the
//!   extended causes routed through the row-major `IVAR` in MSI-X mode,
//!   clear-on-read statistics and `RQDPC`;
//! * a GPY211-like PHY behind `MDIC` (address 0): Clause-22 registers, the
//!   Clause-45 window (`MMDAC`/`MMDAAD`) onto MMD 7 (2.5G advertisement
//!   7.32, EEE 7.60-7.63), autonegotiation against a configurable link
//!   partner resolving 2500/1000/100/10 and pause, forced speed, power
//!   down, the gPHY firmware version;
//! * EEE negotiation (`EEER.EEE_NEG`) from `IPCNFG` and the partner;
//! * four Tx consumers (context and data descriptors, VLAN insertion,
//!   IPv4/TCP/UDP checksum insertion, `DD` on `RS`) and four Rx producers
//!   fed by [`IgcModel::inject_frame`]: RAR (16)/MTA/`UPE`/`MPE`/`BAM`
//!   filtering, VLAN stripping on `CTRL.VME`, Toeplitz RSS over IPv4 with
//!   `RETA` queue selection, checksum status, multi-buffer frames, optional
//!   inline timestamps (`TSIP`), write-backs with a non-zero length;
//! * fault injection ([`Fault`]) and [`IgcModel::vanish`].
//!
//! Descriptors are decoded and encoded with `pure_igc::wire` (pure data
//! code); everything about behaviour is written here independently.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::cell::RefCell;
use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use pure_hw::{BusAddr, Instant, PciConfig};
use pure_igc::regs::{
    self, Ctrl, Eecd, Eeer, Eerd, Gpie, Icr, Ipcnfg, Manc, Mdic, Phpm, Rah, Rctl, Rxcsum, Rxdctl,
    Srrctl, Status, Swsm, Tctl, Txdctl, stats,
};
use pure_igc::wire::DESC_SIZE;
use pure_igc::wire::rx::{RxStatErr, RxTimestamps, RxWriteback, Systim, pkt_type};
use pure_igc::wire::tx::{
    L4Type, POPTS_IXSM, POPTS_TXSM, STAT_DD, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind,
};
use pure_sim::regfile::DwordRegs;
use pure_sim::{Bus, Device, Width};

/// BAR0: 128 KiB.
pub const BAR0_SIZE: usize = 0x20000;
/// `PCI_VENDOR_ID_INTEL`.
pub const VENDOR_INTEL: u16 = 0x8086;
/// The default MAC address in the NVM image.
pub const DEFAULT_MAC: [u8; 6] = [0x00, 0x1B, 0x21, 0xAA, 0xBB, 0xCC];
/// The PHY id the model answers (`I225_I_PHY_ID`, a GPY211).
pub const PHY_ID: u32 = 0x67C9_DC00;
/// The gPHY firmware version in PHY register 0x1E.
pub const GPHY_VERSION: u16 = 0x8A2F;
/// Largest frame accepted without `RCTL.LPE`: 1518 plus a VLAN tag.
pub const MAX_NON_JUMBO: usize = 1522;
/// Queues per direction.
pub const QUEUES: usize = regs::MAX_QUEUES;
/// Where the model's L1 PM Substates extended capability sits.
pub const L1SS_OFFSET: u16 = 0x1C0;

/// Link speeds a partner can offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Mbps {
    /// 10 Mb/s.
    M10,
    /// 100 Mb/s.
    M100,
    /// 1000 Mb/s.
    M1000,
    /// 2500 Mb/s.
    M2500,
}

/// What the link partner advertises.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partner {
    /// The fastest speed it offers (it offers everything below too).
    pub max: Mbps,
    /// Full duplex (half duplex only at 10/100 otherwise).
    pub full_duplex: bool,
    /// `PAUSE`.
    pub pause: bool,
    /// `ASM_DIR`.
    pub asm_dir: bool,
    /// Advertises EEE at every speed it offers.
    pub eee: bool,
}

impl Default for Partner {
    fn default() -> Self {
        Self {
            max: Mbps::M2500,
            full_duplex: true,
            pause: true,
            asm_dir: true,
            eee: true,
        }
    }
}

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id (configuration space).
    pub device_id: u16,
    /// MAC address in the NVM.
    pub mac: [u8; 6],
    /// PCI function (`STATUS.FUNC`).
    pub func: u8,
    /// Cable plugged in at start.
    pub link_up: bool,
    /// The link partner.
    pub partner: Partner,
    /// Autonegotiation time after a restart.
    pub autoneg_latency: Duration,
    /// `CTRL.RST` to `EECD.AUTO_RD`.
    pub reset_latency: Duration,
    /// `CTRL.PHY_RST` release to `PHPM.RST_COMP`.
    pub phy_reset_latency: Duration,
    /// `MDIC` write to `READY`.
    pub mdic_latency: Duration,
    /// `EERD`/`EEWR` start to `DONE`.
    pub eerd_latency: Duration,
    /// `EECD.FLUPD` to `FLUDONE`.
    pub flash_latency: Duration,
    /// `EECD.SIZE_EX`: the shadow RAM holds `1 << (SIZE_EX + 6)` words.
    pub nvm_size_ex: u32,
    /// Flash attached (`EECD.FLASH_DETECTED`).
    pub flash: bool,
    /// Every transmitted frame is also received.
    pub loopback: bool,
    /// Prepend an inline timestamp to every received frame (`TSIP`).
    pub rx_timestamps: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device_id: pure_igc::quirks::dev_id::I225_LM,
            mac: DEFAULT_MAC,
            func: 0,
            link_up: true,
            partner: Partner::default(),
            autoneg_latency: Duration::from_millis(500),
            reset_latency: Duration::from_millis(1),
            phy_reset_latency: Duration::from_micros(50),
            mdic_latency: Duration::ZERO,
            eerd_latency: Duration::ZERO,
            flash_latency: Duration::from_millis(5),
            nvm_size_ex: 6,
            flash: true,
            loopback: false,
            rx_timestamps: false,
        }
    }
}

/// Something the device does wrong, once or until cleared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next `MDIC` transaction never sets `READY`.
    MdicNeverReady,
    /// The next `MDIC` transaction completes with `ERROR`.
    MdicError,
    /// The next `EERD.START` never sets `DONE`.
    EerdNeverDone,
    /// The next `EEWR.START` never sets `DONE`.
    EewrNeverDone,
    /// `EECD.AUTO_RD` never sets after the next reset.
    AutoRdNeverDone,
    /// Corrupt the shadow-RAM checksum word (sticky).
    BadChecksum,
    /// Firmware owns every `SW_FW_SYNC` resource (sticky).
    FirmwareHoldsSwFwSync,
    /// `SWSM.SMBI` reads set forever (sticky).
    SwsmStuck,
    /// A stale owner left `SWSM.SMBI` set; a software write clears it
    /// (the case `clear_semaphore_once` exists for).
    SwsmStale,
    /// `STATUS.GIO_MASTER_ENABLE` never clears (sticky).
    MasterNeverDisables,
    /// `PHPM.RST_COMP` never sets after a PHY reset (sticky).
    PhyResetNeverCompletes,
    /// Firmware blocks PHY resets (`MANC.BLK_PHY_RST_ON_IDE`, sticky).
    PhyResetBlocked,
    /// Autonegotiation never completes (sticky).
    LinkNeverUp,
    /// The Tx engine stops writing back (sticky).
    TxWritebackWithheld,
    /// The next flash update never sets `FLUDONE`.
    FlashUpdateNeverDone,
    /// The next received frame carries these `status_error` bits.
    RxErrors(u32),
}

// ---------------------------------------------------------------------------
// PHY
// ---------------------------------------------------------------------------

const BMSR_BASE: u16 = 0x7949; // 10/100 FD/HD, extended status, AN able, extended caps
const PHY_REGS_C22: usize = 32;

/// The GPY211-like PHY: Clause-22 registers, MMD 7 behind the
/// `MMDAC`/`MMDAAD` window.
#[derive(Debug, Clone)]
struct PhyModel {
    c22: [u16; PHY_REGS_C22],
    mmd: BTreeMap<(u16, u16), u16>,
    mmd_dev: u16,
    mmd_func_data: bool,
    mmd_addr: BTreeMap<u16, u16>,
    partner: Partner,
    cable: bool,
    aneg_done: bool,
    aneg_done_at: Option<Instant>,
    lstatus_latched_low: bool,
    resets: u32,
}

impl PhyModel {
    fn new(partner: Partner, cable: bool) -> Self {
        let mut p = Self {
            c22: [0; PHY_REGS_C22],
            mmd: BTreeMap::new(),
            mmd_dev: 0,
            mmd_func_data: false,
            mmd_addr: BTreeMap::new(),
            partner,
            cable,
            aneg_done: false,
            aneg_done_at: None,
            lstatus_latched_low: true,
            resets: 0,
        };
        p.reset();
        p
    }

    /// Power-on / reset defaults.
    fn reset(&mut self) {
        self.c22 = [0; PHY_REGS_C22];
        self.c22[0] = 0x1140; // AN enable, full duplex, 1000 (SSM)
        self.c22[1] = BMSR_BASE;
        self.c22[2] = (PHY_ID >> 16) as u16;
        self.c22[3] = (PHY_ID as u16) | 0x3; // revision 3
        self.c22[4] = 0x01E1; // 10/100 HD/FD, selector 1
        self.c22[9] = 0x0200; // 1000 FD
        self.c22[0x0F] = 0x2000; // extended status: 1000T FD
        self.c22[0x1E] = GPHY_VERSION;
        self.mmd.clear();
        self.mmd.insert((7, 0x20), 0x0080); // 2.5G advertised
        self.mmd.insert((7, 0x3C), 0x0006); // EEE 100/1000
        self.mmd.insert((7, 0x3E), 0x0001); // EEE 2.5G
        self.mmd_dev = 0;
        self.mmd_func_data = false;
        self.mmd_addr.clear();
        self.aneg_done = false;
        self.aneg_done_at = None;
        self.lstatus_latched_low = true;
        self.resets += 1;
    }

    fn powered_down(&self) -> bool {
        self.c22[0] & 0x0800 != 0
    }
    fn autoneg_enabled(&self) -> bool {
        self.c22[0] & 0x1000 != 0
    }

    /// Speed and duplex resolved with the partner, if any link is
    /// possible.
    fn resolved(&self) -> Option<(Mbps, bool)> {
        if !self.cable || self.powered_down() {
            return None;
        }
        let p = self.partner;
        if !self.autoneg_enabled() {
            let c = self.c22[0];
            let speed = if c & 0x2000 != 0 {
                Mbps::M100
            } else {
                Mbps::M10
            };
            if speed > p.max {
                return None;
            }
            return Some((speed, c & 0x0100 != 0));
        }
        let adv = self.c22[4];
        let c1000 = self.c22[9];
        let mg = *self.mmd.get(&(7, 0x20)).unwrap_or(&0);
        let fd = p.full_duplex;
        if mg & 0x0080 != 0 && p.max >= Mbps::M2500 && fd {
            return Some((Mbps::M2500, true));
        }
        if c1000 & 0x0200 != 0 && p.max >= Mbps::M1000 && fd {
            return Some((Mbps::M1000, true));
        }
        if p.max >= Mbps::M100 {
            if fd && adv & 0x0100 != 0 {
                return Some((Mbps::M100, true));
            }
            if adv & 0x0080 != 0 {
                return Some((Mbps::M100, false));
            }
        }
        if fd && adv & 0x0040 != 0 {
            return Some((Mbps::M10, true));
        }
        if adv & 0x0020 != 0 {
            return Some((Mbps::M10, false));
        }
        None
    }

    fn link_up(&self) -> bool {
        self.resolved().is_some() && (!self.autoneg_enabled() || self.aneg_done)
    }

    /// Register 5 as the partner's base page.
    fn lpa(&self) -> u16 {
        if !self.aneg_done {
            return 0;
        }
        let p = self.partner;
        let mut v = 0x0001;
        if p.max >= Mbps::M100 {
            v |= 0x0080;
            if p.full_duplex {
                v |= 0x0100;
            }
        }
        v |= 0x0020;
        if p.full_duplex {
            v |= 0x0040;
        }
        if p.pause {
            v |= 0x0400;
        }
        if p.asm_dir {
            v |= 0x0800;
        }
        v | 0x4000 // ACK
    }

    fn c22_read(&mut self, reg: u16) -> u16 {
        let r = usize::from(reg & 0x1F);
        match r {
            1 => {
                let mut v = BMSR_BASE;
                let up = self.link_up();
                if up && !self.lstatus_latched_low {
                    v |= 0x0004;
                }
                if self.aneg_done {
                    v |= 0x0020;
                }
                // Reading clears the latched-low link status.
                self.lstatus_latched_low = !up;
                v
            }
            5 => self.lpa(),
            10 => {
                let mut v = 0;
                if self.aneg_done && self.partner.max >= Mbps::M1000 && self.partner.full_duplex {
                    v |= 0x0800; // LP 1000T FD
                }
                if self.link_up() {
                    v |= 0x1000 | 0x2000; // remote / local receiver OK
                }
                v
            }
            14 => {
                let dev = self.mmd_dev;
                if self.mmd_func_data {
                    let addr = *self.mmd_addr.get(&dev).unwrap_or(&0);
                    self.mmd_read(dev, addr)
                } else {
                    *self.mmd_addr.get(&dev).unwrap_or(&0)
                }
            }
            _ => self.c22[r],
        }
    }

    fn mmd_read(&self, dev: u16, addr: u16) -> u16 {
        match (dev, addr) {
            (7, 0x21) => {
                // MULTI-GBASE-T AN status: LP 2.5G able
                if self.aneg_done && self.partner.max >= Mbps::M2500 {
                    0x0020
                } else {
                    0
                }
            }
            (7, 0x3D) => {
                if self.aneg_done && self.partner.eee {
                    let mut v = 0;
                    if self.partner.max >= Mbps::M100 {
                        v |= 0x2;
                    }
                    if self.partner.max >= Mbps::M1000 {
                        v |= 0x4;
                    }
                    v
                } else {
                    0
                }
            }
            (7, 0x3F) => {
                u16::from(self.aneg_done && self.partner.eee && self.partner.max >= Mbps::M2500)
            }
            _ => *self.mmd.get(&(dev, addr)).unwrap_or(&0),
        }
    }

    /// A Clause-22 write. Returns whether autonegotiation (re)starts.
    fn c22_write(&mut self, reg: u16, v: u16) -> bool {
        let r = usize::from(reg & 0x1F);
        match r {
            0 => {
                if v & 0x8000 != 0 {
                    self.reset();
                    return true;
                }
                let was_down = self.powered_down();
                self.c22[0] = v & !0x0200;
                if v & 0x0200 != 0 || (was_down && !self.powered_down()) {
                    return true;
                }
                if !self.autoneg_enabled() {
                    self.aneg_done = false;
                }
                false
            }
            1..=3 | 5 | 10 | 0x0F | 0x1E => false,
            13 => {
                self.mmd_dev = v & 0x1F;
                self.mmd_func_data = v & 0xC000 == 0x4000;
                false
            }
            14 => {
                let dev = self.mmd_dev;
                if self.mmd_func_data {
                    let addr = *self.mmd_addr.get(&dev).unwrap_or(&0);
                    self.mmd.insert((dev, addr), v);
                } else {
                    self.mmd_addr.insert(dev, v);
                }
                false
            }
            _ => {
                self.c22[r] = v;
                false
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Configuration space with an extended region
// ---------------------------------------------------------------------------

/// A 4 KiB PCI Express configuration space (the shared
/// `pure_sim::pci::ConfigBytes` stops at 256 bytes; the I226 erratum lives
/// in the extended region).
#[derive(Debug, Clone)]
pub struct ExtConfig {
    bytes: RefCell<Vec<u8>>,
}

impl ExtConfig {
    /// All zeros.
    #[must_use]
    pub fn new() -> Self {
        Self {
            bytes: RefCell::new(vec![0; 4096]),
        }
    }
    fn set8(&self, off: u16, v: u8) {
        if let Some(b) = self.bytes.borrow_mut().get_mut(usize::from(off)) {
            *b = v;
        }
    }
    fn get8(&self, off: u16) -> u8 {
        *self.bytes.borrow().get(usize::from(off)).unwrap_or(&0xFF)
    }
    /// Set a little-endian word.
    pub fn set16(&self, off: u16, v: u16) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            self.set8(off + i as u16, b);
        }
    }
    /// Set a little-endian dword.
    pub fn set32(&self, off: u16, v: u32) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            self.set8(off + i as u16, b);
        }
    }
    /// Read a little-endian dword.
    #[must_use]
    pub fn get32(&self, off: u16) -> u32 {
        u32::from_le_bytes([
            self.get8(off),
            self.get8(off + 1),
            self.get8(off + 2),
            self.get8(off + 3),
        ])
    }
}

impl Default for ExtConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl PciConfig for ExtConfig {
    fn read32(&self, offset: u16) -> u32 {
        if offset >= 4096 {
            return u32::MAX;
        }
        self.get32(offset & !3)
    }
    fn write32(&self, offset: u16, value: u32) {
        if offset < 4096 {
            self.set32(offset & !3, value);
        }
    }
}

/// Configuration space of the model's function: the id, class Ethernet,
/// PM/MSI/MSI-X/PCIe capabilities, and extended capabilities AER (0x100),
/// L1 PM Substates ([`L1SS_OFFSET`], with PCI-PM and ASPM L1.1/L1.2
/// enabled) and PTM (0x1F0).
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ExtConfig {
    let c = ExtConfig::new();
    c.set16(0x00, VENDOR_INTEL);
    c.set16(0x02, cfg.device_id);
    c.set32(0x08, 0x0200_0003); // class 02/00/00, revision 3
    c.set16(0x2C, VENDOR_INTEL);
    c.set16(0x2E, 0x0000);
    c.set16(0x06, 0x0010); // capability list
    c.set8(0x34, 0x40);
    // PM at 0x40 -> MSI at 0x50 -> MSI-X at 0x70 -> PCIe at 0xA0
    c.set32(0x40, 0x0003_5001);
    c.set32(0x50, 0x0180_7005);
    c.set32(0x70, 0x0004_A011); // 5 vectors
    c.set32(0x74, 0x0000_0003); // table BAR3
    c.set32(0x78, 0x0000_2003); // PBA BAR3 + 0x2000
    c.set32(0xA0, 0x0002_0010);
    // Extended: AER -> L1SS -> PTM
    c.set32(0x100, (u32::from(L1SS_OFFSET) << 20) | (1 << 16) | 0x0001);
    c.set32(
        u32::from(L1SS_OFFSET) as u16,
        (0x1F0 << 20) | (1 << 16) | 0x001E,
    );
    c.set32(L1SS_OFFSET + 4, 0x0000_001F); // capabilities: PCI-PM/ASPM L1.1/L1.2
    c.set32(L1SS_OFFSET + 8, 0x0000_000F); // control 1: all enabled
    c.set32(0x1F0, (1 << 16) | 0x001F);
    c
}

// ---------------------------------------------------------------------------
// The model
// ---------------------------------------------------------------------------

/// The I225/I226 model.
#[derive(Debug)]
pub struct IgcModel {
    cfg: ModelConfig,
    regs: Vec<u32>,
    shadow: Vec<u16>,
    flash_image: Vec<u16>,
    phy: PhyModel,
    now: Instant,
    auto_rd_at: Option<Instant>,
    mdic_ready_at: Option<Instant>,
    eerd_done_at: Option<Instant>,
    eewr_done_at: Option<Instant>,
    phy_rst_comp_at: Option<Instant>,
    fludone_at: Option<Instant>,
    once: Vec<Fault>,
    sticky: Vec<Fault>,
    vanished: bool,
    link_was_up: bool,
    contexts: [TxContext; QUEUES],
    partial: [Vec<u8>; QUEUES],
    first_desc: [Option<TxData>; QUEUES],
    transmitted: VecDeque<Vec<u8>>,
    stats: BTreeMap<usize, u64>,
    pending_rx: VecDeque<Vec<u8>>,
    /// Frames offered to [`inject_frame`](Self::inject_frame) that the
    /// filters or the ring rejected.
    pub rx_dropped: u64,
    /// Frames written to Rx descriptors.
    pub rx_delivered: u64,
    /// Tx descriptors written back with `DD`.
    pub tx_completions: u64,
    /// Frames sent with `TSE` (recorded whole).
    pub tso_frames: u64,
    /// Tx descriptors the model could not interpret.
    pub bad_descriptors: u64,
    /// Shadow-RAM commits to flash.
    pub flash_commits: u32,
}

impl IgcModel {
    /// A model with `cfg`, as after power-on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let words = 1usize << (cfg.nvm_size_ex + 6).min(15);
        let shadow = nvm_image(cfg.mac, words);
        let phy = PhyModel::new(cfg.partner, cfg.link_up);
        let mut m = Self {
            regs: vec![0u32; BAR0_SIZE / 4],
            flash_image: shadow.clone(),
            shadow,
            phy,
            now: Instant::ZERO,
            auto_rd_at: None,
            mdic_ready_at: None,
            eerd_done_at: None,
            eewr_done_at: None,
            phy_rst_comp_at: None,
            fludone_at: None,
            once: Vec::new(),
            sticky: Vec::new(),
            vanished: false,
            link_was_up: false,
            contexts: [TxContext::default(); QUEUES],
            partial: std::array::from_fn(|_| Vec::new()),
            first_desc: [None; QUEUES],
            transmitted: VecDeque::new(),
            stats: BTreeMap::new(),
            pending_rx: VecDeque::new(),
            rx_dropped: 0,
            rx_delivered: 0,
            tx_completions: 0,
            tso_frames: 0,
            bad_descriptors: 0,
            flash_commits: 0,
            cfg,
        };
        m.mac_reset();
        m.or(regs::EECD.offset, Eecd(0).with(Eecd::AUTO_RD, 1).0);
        m.or(regs::PHPM.offset, Phpm(0).with(Phpm::RST_COMP, 1).0);
        // Power-on: the hardware advertises EEE (Linux turns it off).
        m.set(regs::IPCNFG.offset, 0x1C);
        m.set(
            regs::EEER.offset,
            Eeer(0)
                .with(Eeer::TX_LPI_EN, 1)
                .with(Eeer::RX_LPI_EN, 1)
                .with(Eeer::LPI_FC, 1)
                .0,
        );
        m.start_autoneg();
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    fn get(&self, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn set(&mut self, off: usize, v: u32) {
        self.regs[off / 4] = v;
    }
    fn or(&mut self, off: usize, v: u32) {
        self.regs[off / 4] |= v;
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

    /// A register's value without read side effects.
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        if stats::RANGE.contains(&off) {
            return self.stat_peek(off);
        }
        match off {
            o if o == regs::STATUS.offset => self.status().0,
            o if o == regs::MANC.offset => self.manc().0,
            o if o == regs::EEER.offset => self.eeer().0,
            _ => self.get(off),
        }
    }
    /// Set a register directly (to build a scenario), without side effects.
    pub fn set_reg(&mut self, off: usize, v: u32) {
        self.set(off, v);
    }

    fn stat_peek(&self, off: usize) -> u32 {
        let lo = |o: usize| *self.stats.get(&o).unwrap_or(&0);
        match off {
            stats::GORCH | stats::GOTCH | stats::TORH | stats::TOTH => (lo(off - 4) >> 32) as u32,
            _ => lo(off) as u32,
        }
    }

    /// What `CTRL.RST` resets: the MAC, not the PHY.
    fn mac_reset(&mut self) {
        let keep_phpm = self.get(regs::PHPM.offset) & Phpm(0).with(Phpm::RST_COMP, 1).0;
        let keep_ipcnfg = self.get(regs::IPCNFG.offset);
        let keep_eeer = self.get(regs::EEER.offset);
        self.regs.fill(0);
        self.set(regs::CTRL.offset, Ctrl(0).with(Ctrl::FD, 1).0);
        self.set(
            regs::STATUS.offset,
            Status(0).with(Status::FUNC, u32::from(self.cfg.func & 3)).0,
        );
        let mut eecd = Eecd(0)
            .with(Eecd::SIZE_EX, self.cfg.nvm_size_ex)
            .with(Eecd::FLUDONE, 1);
        if self.cfg.flash {
            eecd = eecd.with(Eecd::FLASH_DETECTED, 1);
        }
        self.set(regs::EECD.offset, eecd.0);
        let mac = self.nvm_mac();
        let lo = u32::from_le_bytes([mac[0], mac[1], mac[2], mac[3]]);
        let hi = u32::from(u16::from_le_bytes([mac[4], mac[5]]));
        self.set(regs::ral(0).offset, lo);
        self.set(regs::rah(0).offset, Rah(hi).with(Rah::AV, 1).0);
        self.set(regs::RXPBS.offset, regs::val::RXPBSIZE_EXP_BMC_DEFAULT);
        self.set(regs::TXPBS.offset, regs::val::TXPBSIZE_DEFAULT);
        self.set(
            regs::RXCSUM.offset,
            Rxcsum(0).with(Rxcsum::IPOFL, 1).with(Rxcsum::TUOFL, 1).0,
        );
        // "disable queue 0 which could be enabled by default"
        self.set(
            regs::txdctl(0).offset,
            Txdctl(0).with(Txdctl::QUEUE_ENABLE, 1).0,
        );
        self.set(
            regs::rxdctl(0).offset,
            Rxdctl(0).with(Rxdctl::QUEUE_ENABLE, 1).0,
        );
        self.set(regs::PHPM.offset, keep_phpm);
        self.set(regs::IPCNFG.offset, keep_ipcnfg);
        self.set(regs::EEER.offset, keep_eeer);
        self.set(regs::TXARB.offset, 0x1B); // something other than the default order
        self.contexts = [TxContext::default(); QUEUES];
        for p in &mut self.partial {
            p.clear();
        }
        self.first_desc = [None; QUEUES];
    }

    fn nvm_mac(&self) -> [u8; 6] {
        let mut m = [0u8; 6];
        for (i, w) in self.shadow[..3].iter().enumerate() {
            m[2 * i..2 * i + 2].copy_from_slice(&w.to_le_bytes());
        }
        m
    }

    fn start_autoneg(&mut self) {
        self.phy.aneg_done = false;
        self.phy.lstatus_latched_low = true;
        self.phy.aneg_done_at =
            if self.sticky(Fault::LinkNeverUp) || !self.phy.cable || !self.phy.autoneg_enabled() {
                None
            } else {
                Some(self.now + self.cfg.autoneg_latency)
            };
    }

    // --- fault injection, external events ---

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::BadChecksum => {
                self.shadow[0x3F] = self.shadow[0x3F].wrapping_add(1);
                self.sticky.push(f);
            }
            Fault::SwsmStale => {
                self.or(regs::SWSM.offset, Swsm(0).with(Swsm::SMBI, 1).0);
            }
            Fault::FirmwareHoldsSwFwSync
            | Fault::SwsmStuck
            | Fault::MasterNeverDisables
            | Fault::PhyResetNeverCompletes
            | Fault::PhyResetBlocked
            | Fault::LinkNeverUp
            | Fault::TxWritebackWithheld => {
                if f == Fault::LinkNeverUp {
                    self.phy.aneg_done_at = None;
                }
                self.sticky.push(f);
            }
            _ => self.once.push(f),
        }
    }

    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.once.clear();
        self.sticky.clear();
        if self.phy.cable && !self.phy.aneg_done && self.phy.aneg_done_at.is_none() {
            self.start_autoneg();
        }
    }

    /// The device leaves the bus: every read returns all ones.
    pub fn vanish(&mut self) {
        self.vanished = true;
    }

    /// Plug or unplug the cable.
    pub fn set_link(&mut self, up: bool) {
        self.phy.cable = up;
        if up {
            self.start_autoneg();
        } else {
            self.phy.aneg_done = false;
            self.phy.aneg_done_at = None;
        }
        self.update_link_status();
    }

    /// Replace the link partner (takes effect on the next negotiation).
    pub fn set_partner(&mut self, p: Partner) {
        self.phy.partner = p;
        if self.phy.cable {
            self.start_autoneg();
        }
        self.update_link_status();
    }

    /// Is the MAC's link up (`STATUS.LU`)?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.status().is_set(Status::LU)
    }

    /// Frames transmitted so far.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<Vec<u8>> {
        &self.transmitted
    }
    /// Take the oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<Vec<u8>> {
        self.transmitted.pop_front()
    }
    /// The shadow RAM.
    pub fn shadow_mut(&mut self) -> &mut Vec<u16> {
        &mut self.shadow
    }
    /// What the flash holds (the shadow RAM as of the last commit).
    #[must_use]
    pub fn flash_image(&self) -> &[u16] {
        &self.flash_image
    }
    /// A PHY register (Clause 22), without side effects.
    #[must_use]
    pub fn phy_reg(&self, reg: u16) -> u16 {
        self.phy.c22[usize::from(reg & 0x1F)]
    }
    /// An MMD register, without side effects.
    #[must_use]
    pub fn phy_mmd(&self, dev: u16, reg: u16) -> u16 {
        self.phy.mmd_read(dev, reg)
    }
    /// How many PHY resets happened.
    #[must_use]
    pub fn phy_resets(&self) -> u32 {
        self.phy.resets
    }

    /// Deliver MSI-X vector `vector`: clear its `EIAC` bit in `EICR` and,
    /// with `GPIE.EIAME`, its `EIAM` bit in `EIMS`.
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

    // --- receive ---

    /// Queue `frame` for reception once descriptors are available.
    pub fn queue_frame(&mut self, frame: &[u8]) {
        self.pending_rx.push_back(frame.to_vec());
    }

    /// Receive `frame` now, on the queue RSS picks (queue 0 without RSS).
    /// Returns whether it was delivered.
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        self.inject_frame_inner(bus, None, frame)
    }

    /// Receive `frame` on queue `q`, whatever RSS says.
    pub fn inject_frame_on(&mut self, bus: &mut Bus, q: usize, frame: &[u8]) -> bool {
        self.inject_frame_inner(bus, Some(q), frame)
    }

    fn inject_frame_inner(&mut self, bus: &mut Bus, force_q: Option<usize>, frame: &[u8]) -> bool {
        let rctl = Rctl(self.get(regs::RCTL.offset));
        if !rctl.is_set(Rctl::EN) || !self.accepts(frame, rctl) {
            self.rx_dropped += 1;
            return false;
        }
        if frame.len() > MAX_NON_JUMBO && !rctl.is_set(Rctl::LPE) {
            self.rx_dropped += 1;
            self.stat_add(stats::ROC, 1);
            return false;
        }
        let vet = self.get(regs::VET.offset) as u16;
        let tagged = frame.len() >= 18 && u16::from_be_bytes([frame[12], frame[13]]) == vet;
        let mut data = frame.to_vec();
        let mut vlan = None;
        if tagged && Ctrl(self.get(regs::CTRL.offset)).is_set(Ctrl::VME) {
            vlan = Some(u16::from_be_bytes([frame[14], frame[15]]));
            data.drain(12..16);
        }
        let (ptype, csum) = self.rx_checksum(&data);
        let (rss_type, hash) = self.rss(&data);
        let q = match force_q {
            Some(q) => q,
            None => self.rss_queue(rss_type, hash),
        };
        if q >= QUEUES {
            self.rx_dropped += 1;
            return false;
        }
        let rxdctl = Rxdctl(self.get(regs::rxdctl(q).offset));
        let count = (self.get(regs::rdlen(q).offset) as usize) / DESC_SIZE;
        if !rxdctl.is_set(Rxdctl::QUEUE_ENABLE) || count == 0 {
            self.rx_dropped += 1;
            self.stat_add(stats::MPC, 1);
            return false;
        }
        let srrctl = Srrctl(self.get(regs::srrctl(q).offset));
        let bufsize = match srrctl.get(Srrctl::BSIZEPKT) {
            0 => 2048,
            k => (k as usize) << 10,
        };
        let mut tsip = false;
        if self.cfg.rx_timestamps {
            let ns = self.now.as_nanos();
            let t = Systim {
                secs: (ns / 1_000_000_000) as u32,
                nsecs: (ns % 1_000_000_000) as u32,
            };
            let hdr = RxTimestamps {
                timer1: t,
                timer0: t,
            }
            .encode();
            data.splice(0..0, hdr);
            tsip = true;
        }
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
            let d = regs::rqdpc(q).offset;
            let v = self.get(d);
            self.set(d, v.wrapping_add(1));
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
        let pcsd = Rxcsum(self.get(regs::RXCSUM.offset)).is_set(Rxcsum::PCSD);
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
            if tsip {
                se = se.with(RxStatErr::TSIP, 1);
            }
            if last {
                se = RxStatErr(se.0 | csum | errors).with(RxStatErr::EOP, 1);
                if vlan.is_some() {
                    se = se.with(RxStatErr::VP, 1);
                }
            }
            let wb = RxWriteback {
                pkt_info: (ptype << 4) | if pcsd { rss_type } else { 0 },
                hdr_info: 0,
                rss: if pcsd { hash } else { 0 },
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
        self.stat_add(stats::TORL, frame.len() as u64 + 4);
        if frame[..6] == [0xff; 6] {
            self.stat_add(stats::BPRC, 1);
        } else if frame[0] & 1 != 0 {
            self.stat_add(stats::MPRC, 1);
        }
        self.raise_queue(Icr(0).with(Icr::RXT0, 1), q, false);
        true
    }

    /// Packet type and checksum status for an untagged IPv4 frame.
    fn rx_checksum(&self, data: &[u8]) -> (u16, u32) {
        let rxcsum = Rxcsum(self.get(regs::RXCSUM.offset));
        let Some((ihl, proto, l4)) = ipv4(data) else {
            return (0, 0);
        };
        let ip = &data[14..];
        let mut ptype = pkt_type::IPV4;
        let mut st = 0u32;
        if rxcsum.is_set(Rxcsum::IPOFL) {
            st |= RxStatErr(0).with(RxStatErr::IPCS, 1).0;
            if ones_sum(&ip[..ihl], 0) != 0xFFFF {
                st |= RxStatErr(0).with(RxStatErr::IPE, 1).0;
            }
        }
        let Some(l4) = l4 else { return (ptype, st) };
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
                st |= RxStatErr(0).with(RxStatErr::L4E, 1).0;
            }
        }
        (ptype, st)
    }

    /// The RSS type and Toeplitz hash for an IPv4 frame (`MRQC` fields).
    fn rss(&self, data: &[u8]) -> (u16, u32) {
        let mrqc = regs::Mrqc(self.get(regs::MRQC.offset));
        if mrqc.get(regs::Mrqc::ENABLE) != regs::Mrqc::ENABLE_RSS_MQ {
            return (0, 0);
        }
        let Some((ihl, proto, l4)) = ipv4(data) else {
            return (0, 0);
        };
        let ip = &data[14..];
        let mut key = [0u8; 40];
        for i in 0..10 {
            key[4 * i..4 * i + 4].copy_from_slice(&self.get(regs::rssrk(i).offset).to_le_bytes());
        }
        let mut input = Vec::with_capacity(12);
        input.extend_from_slice(&ip[12..20]);
        let _ = ihl;
        let l4ports = l4.filter(|l| l.len() >= 4).map(|l| &l[..4]);
        let (ty, with_ports) = match (proto, l4ports) {
            (6, Some(_)) if mrqc.is_set(regs::Mrqc::RSS_FIELD_IPV4_TCP) => (1, true),
            (17, Some(_)) if mrqc.is_set(regs::Mrqc::RSS_FIELD_IPV4_UDP) => (7, true),
            _ if mrqc.is_set(regs::Mrqc::RSS_FIELD_IPV4) => (2, false),
            _ => return (0, 0),
        };
        if with_ports {
            input.extend_from_slice(l4ports.unwrap_or(&[]));
        }
        (ty, toeplitz(&key, &input))
    }

    fn rss_queue(&self, rss_type: u16, hash: u32) -> usize {
        if rss_type == 0 {
            return 0;
        }
        let idx = (hash & 0x7F) as usize;
        let word = self.get(regs::reta(idx / 4).offset);
        ((word >> (8 * (idx % 4))) & 0x3) as usize
    }

    /// `RCTL`/RAR/MTA filtering.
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
            let shift = [4u32, 5, 6, 8][rctl.get(Rctl::MO) as usize & 3];
            let h = ((u32::from(dst[4]) >> (8 - shift)) | (u32::from(dst[5]) << shift)) & 0xFFF;
            let word = self.get(regs::mta((h >> 5) as usize).offset);
            return word & (1 << (h & 0x1F)) != 0;
        }
        if rctl.is_set(Rctl::UPE) {
            return true;
        }
        (0..regs::RAR_ENTRIES).any(|i| {
            let hi = Rah(self.get(regs::rah(i).offset));
            let lo = self.get(regs::ral(i).offset);
            hi.is_set(Rah::AV)
                && hi.get(Rah::ASEL) == 0
                && lo.to_le_bytes() == dst[..4]
                && (hi.get(Rah::RAH) as u16).to_le_bytes() == dst[4..]
        })
    }

    // --- interrupts ---

    fn msix_mode(&self) -> bool {
        Gpie(self.get(regs::GPIE.offset)).is_set(Gpie::MSIX_MODE)
    }

    /// The vector the row-major `IVAR` gives queue `q`: row `q >> 1`, byte
    /// `(q & 1) * 2 + tx`.
    fn queue_vector(&self, q: usize, tx: bool) -> Option<u32> {
        let word = self.get(regs::ivar(q >> 1).offset);
        let shift = (q & 1) * 16 + if tx { 8 } else { 0 };
        let b = (word >> shift) & 0xFF;
        (b & 0x80 != 0).then_some(b & 0x1F)
    }

    fn other_vector(&self) -> Option<u32> {
        let b = (self.get(regs::IVAR_MISC.offset) >> 8) & 0xFF;
        (b & 0x80 != 0).then_some(b & 0x1F)
    }

    fn raise_queue(&mut self, cause: Icr, q: usize, tx: bool) {
        self.or(regs::ICR.offset, cause.0);
        if self.msix_mode()
            && let Some(v) = self.queue_vector(q, tx)
        {
            self.or(regs::EICR.offset, 1 << v);
        }
    }

    fn raise_other(&mut self, causes: Icr) {
        self.or(regs::ICR.offset, causes.0);
        if self.msix_mode()
            && causes.0 & self.get(regs::IMS.offset) != 0
            && let Some(v) = self.other_vector()
        {
            self.or(regs::EICR.offset, 1 << v);
        }
    }

    // --- link, EEE ---

    fn status(&self) -> Status {
        let ctrl = Ctrl(self.get(regs::CTRL.offset));
        let master =
            !ctrl.is_set(Ctrl::GIO_MASTER_DISABLE) || self.sticky(Fault::MasterNeverDisables);
        let mut s = Status(self.get(regs::STATUS.offset))
            .without(Status::LU)
            .without(Status::FD)
            .without(Status::SPEED_100)
            .without(Status::SPEED_1000)
            .without(Status::SPEED_2500)
            .with(Status::GIO_MASTER_ENABLE, u32::from(master));
        if self.phy.link_up()
            && ctrl.is_set(Ctrl::SLU)
            && let Some((speed, fd)) = self.phy.resolved()
        {
            s = s.with(Status::LU, 1).with(Status::FD, u32::from(fd));
            s = match speed {
                Mbps::M10 => s,
                Mbps::M100 => s.with(Status::SPEED_100, 1),
                Mbps::M1000 => s.with(Status::SPEED_1000, 1),
                Mbps::M2500 => s.with(Status::SPEED_1000, 1).with(Status::SPEED_2500, 1),
            };
        }
        s
    }

    fn manc(&self) -> Manc {
        Manc(self.get(regs::MANC.offset)).with(
            Manc::BLK_PHY_RST_ON_IDE,
            u32::from(self.sticky(Fault::PhyResetBlocked)),
        )
    }

    /// `EEER` with `EEE_NEG`: both ends advertise EEE at the negotiated
    /// speed and the link is full duplex.
    fn eeer(&self) -> Eeer {
        let e = Eeer(self.get(regs::EEER.offset));
        let ip = Ipcnfg(self.get(regs::IPCNFG.offset));
        let neg = self.link_up()
            && self.phy.partner.eee
            && match self.phy.resolved() {
                Some((Mbps::M100, true)) => ip.is_set(Ipcnfg::EEE_100M_AN),
                Some((Mbps::M1000, true)) => ip.is_set(Ipcnfg::EEE_1G_AN),
                Some((Mbps::M2500, true)) => ip.is_set(Ipcnfg::EEE_2_5G_AN),
                _ => false,
            };
        e.with(Eeer::EEE_NEG, u32::from(neg))
    }

    fn update_link_status(&mut self) {
        let up = self.status().is_set(Status::LU);
        if up != self.link_was_up {
            self.link_was_up = up;
            self.raise_other(Icr(0).with(Icr::LSC, 1));
        }
    }

    // --- transmit ---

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
        while tdh != tdt {
            let desc = BusAddr(base + (tdh * DESC_SIZE) as u64);
            let mut d = [0u8; DESC_SIZE];
            bus.read(desc, &mut d);
            let cmd = TxCmd(d[11]);
            match tx_desc_kind(&d) {
                TxDescKind::Context => self.contexts[q] = TxContext::decode(&d),
                TxDescKind::Data => {
                    let x = TxData::decode(&d);
                    if self.first_desc[q].is_none() {
                        self.first_desc[q] = Some(x);
                    }
                    let mut buf = vec![0u8; usize::from(x.len)];
                    bus.read(BusAddr(x.addr), &mut buf);
                    self.partial[q].extend_from_slice(&buf);
                    if x.cmd.is_set(TxCmd::EOP) {
                        let f = self.first_desc[q].take().unwrap_or(x);
                        let frame = std::mem::take(&mut self.partial[q]);
                        self.emit(bus, q, frame, &f);
                    }
                }
                TxDescKind::Legacy | TxDescKind::Unknown => self.bad_descriptors += 1,
            }
            if cmd.is_set(TxCmd::RS) {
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

    fn emit(&mut self, bus: &mut Bus, q: usize, mut frame: Vec<u8>, first: &TxData) {
        let ctx = self.contexts[q];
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
        if first.cmd.is_set(TxCmd::VLE) && frame.len() >= 12 {
            let vet = self.get(regs::VET.offset) as u16;
            let mut tag = vet.to_be_bytes().to_vec();
            tag.extend_from_slice(&ctx.vlan.to_be_bytes());
            frame.splice(12..12, tag);
        }
        self.stat_add(stats::GPTC, 1);
        self.stat_add(stats::TPT, 1);
        self.stat_add(stats::GOTCL, frame.len() as u64 + 4);
        self.stat_add(stats::TOTL, frame.len() as u64 + 4);
        if frame[..6] == [0xff; 6] {
            self.stat_add(stats::BPTC, 1);
        } else if frame[0] & 1 != 0 {
            self.stat_add(stats::MPTC, 1);
        }
        let loopback = self.cfg.loopback || Rctl(self.get(regs::RCTL.offset)).get(Rctl::LBM) == 1;
        if loopback {
            self.inject_frame(bus, &frame);
        }
        self.transmitted.push_back(frame);
    }

    // --- register side effects ---

    fn mdic_write(&mut self, v: u32) {
        let m = Mdic(v);
        let reg = m.get(Mdic::REG) as u16;
        let mut out = m.without(Mdic::READY).without(Mdic::ERROR);
        if self.take_once(Fault::MdicNeverReady) {
            self.set(regs::MDIC.offset, out.0);
            self.mdic_ready_at = None;
            return;
        }
        if self.take_once(Fault::MdicError) || m.get(Mdic::PHY) != 0 {
            out = out.with(Mdic::ERROR, 1);
        } else {
            match m.get(Mdic::OP) {
                Mdic::OP_READ => out = out.with(Mdic::DATA, u32::from(self.phy.c22_read(reg))),
                Mdic::OP_WRITE => {
                    if self.phy.c22_write(reg, m.get(Mdic::DATA) as u16) {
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
        if v & 1 == 0 {
            self.set(regs::EERD.offset, v);
            return;
        }
        let addr = ((v >> 2) & 0x3FFF) as usize;
        let data = *self.shadow.get(addr).unwrap_or(&0xFFFF);
        let out = Eerd((addr as u32) << 2).with(Eerd::DATA, u32::from(data));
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

    fn eewr_write(&mut self, v: u32) {
        if v & 1 == 0 {
            self.set(regs::EEWR.offset, v);
            return;
        }
        let addr = ((v >> 2) & 0x3FFF) as usize;
        if let Some(w) = self.shadow.get_mut(addr) {
            *w = (v >> 16) as u16;
        }
        let out = Eerd(v & !3);
        if self.take_once(Fault::EewrNeverDone) {
            self.set(regs::EEWR.offset, out.0);
            self.eewr_done_at = None;
        } else if self.cfg.eerd_latency.is_zero() {
            self.set(regs::EEWR.offset, out.with(Eerd::DONE, 1).0);
        } else {
            self.set(regs::EEWR.offset, out.0);
            self.eewr_done_at = Some(self.now + self.cfg.eerd_latency);
        }
    }

    fn tx_queue_of(off: usize) -> Option<usize> {
        (0..QUEUES).find(|&q| regs::tdt(q).offset == off || regs::txdctl(q).offset == off)
    }
    fn rx_queue_of(off: usize) -> Option<usize> {
        (0..QUEUES).find(|&q| regs::rdt(q).offset == off)
    }

    fn write_reg(&mut self, bus: &mut Bus, off: usize, v: u32) {
        match off {
            o if o == regs::CTRL.offset => {
                let c = Ctrl(v);
                if c.is_set(Ctrl::RST) {
                    self.mac_reset();
                    self.auto_rd_at = if self.take_once(Fault::AutoRdNeverDone) {
                        None
                    } else {
                        Some(self.now + self.cfg.reset_latency)
                    };
                    self.update_link_status();
                    return;
                }
                let was_rst = Ctrl(self.get(off)).is_set(Ctrl::PHY_RST);
                if c.is_set(Ctrl::PHY_RST) && !was_rst {
                    // Held in reset: RST_COMP drops.
                    let p = self.get(regs::PHPM.offset) & !Phpm(0).with(Phpm::RST_COMP, 1).0;
                    self.set(regs::PHPM.offset, p);
                    self.phy_rst_comp_at = None;
                } else if !c.is_set(Ctrl::PHY_RST) && was_rst {
                    let cable = self.phy.cable;
                    self.phy.reset();
                    self.phy.cable = cable;
                    self.start_autoneg();
                    self.phy_rst_comp_at = if self.sticky(Fault::PhyResetNeverCompletes) {
                        None
                    } else {
                        Some(self.now + self.cfg.phy_reset_latency)
                    };
                }
                self.set(off, v);
                self.update_link_status();
            }
            o if o == regs::STATUS.offset => {}
            o if o == regs::EECD.offset => {
                let cur = Eecd(self.get(off));
                let mut next = Eecd((cur.0 & !Eecd(0).with(Eecd::FLUPD, 1).0) | (v & 0x0000_00C0));
                if Eecd(v).is_set(Eecd::FLUPD) && cur.is_set(Eecd::FLUDONE) {
                    next = next.without(Eecd::FLUDONE);
                    self.fludone_at = if self.take_once(Fault::FlashUpdateNeverDone) {
                        None
                    } else {
                        Some(self.now + self.cfg.flash_latency)
                    };
                }
                self.set(off, next.0);
            }
            o if o == regs::EERD.offset => self.eerd_write(v),
            o if o == regs::EEWR.offset => self.eewr_write(v),
            o if o == regs::MDIC.offset => self.mdic_write(v),
            o if o == regs::SWSM.offset => {
                let s = Swsm(v);
                let cur = Swsm(self.get(off));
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
                self.or(off, v);
                let pending = self.get(regs::ICR.offset) & v;
                if pending != 0 {
                    self.raise_other(Icr(pending));
                }
            }
            o if o == regs::IMC.offset => {
                let cur = self.get(regs::IMS.offset);
                self.set(regs::IMS.offset, cur & !v);
            }
            o if o == regs::EICS.offset => self.or(regs::EICR.offset, v),
            o if o == regs::EIMS.offset => self.or(off, v),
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
            o if o == regs::EEER.offset => {
                self.set(off, v & !Eeer(0).with(Eeer::EEE_NEG, 1).0);
            }
            o if stats::RANGE.contains(&o) => {}
            o => {
                self.set(off, v);
                if let Some(q) = Self::tx_queue_of(o) {
                    self.process_tx(bus, q);
                } else if Self::rx_queue_of(o).is_some() {
                    self.deliver_pending(bus);
                }
            }
        }
    }

    fn read_reg(&mut self, off: usize) -> u32 {
        match off {
            o if o == regs::STATUS.offset => self.status().0,
            o if o == regs::MANC.offset => self.manc().0,
            o if o == regs::EEER.offset => self.eeer().0,
            o if o == regs::ICR.offset => {
                let icr = self.get(off);
                let ims = self.get(regs::IMS.offset);
                let asserted = icr & ims != 0;
                let v = if asserted {
                    Icr(icr).with(Icr::INT_ASSERTED, 1).0
                } else {
                    icr
                };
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
                    0xFFFF_0000
                } else {
                    0
                };
                self.get(off) | fw
            }
            stats::GORCH | stats::GOTCH | stats::TORH | stats::TOTH => {
                let lo = off - 4;
                (self.stats.remove(&lo).unwrap_or(0) >> 32) as u32
            }
            stats::GORCL | stats::GOTCL | stats::TORL | stats::TOTL => {
                *self.stats.get(&off).unwrap_or(&0) as u32
            }
            o if stats::RANGE.contains(&o) => self.stats.remove(&o).unwrap_or(0) as u32,
            _ => self.get(off),
        }
    }

    fn deliver_pending(&mut self, bus: &mut Bus) {
        while let Some(f) = self.pending_rx.pop_front() {
            if !self.inject_frame(bus, &f) {
                self.rx_dropped -= 1;
                self.pending_rx.push_front(f);
                break;
            }
        }
    }

    fn advance(&mut self, now: Instant) {
        self.now = now.max(self.now);
        let due = |t: Option<Instant>, now: Instant| t.is_some_and(|t| now >= t);
        if due(self.auto_rd_at, self.now) {
            self.auto_rd_at = None;
            self.or(regs::EECD.offset, Eecd(0).with(Eecd::AUTO_RD, 1).0);
        }
        if due(self.mdic_ready_at, self.now) {
            self.mdic_ready_at = None;
            self.or(regs::MDIC.offset, Mdic(0).with(Mdic::READY, 1).0);
        }
        if due(self.eerd_done_at, self.now) {
            self.eerd_done_at = None;
            self.or(regs::EERD.offset, Eerd(0).with(Eerd::DONE, 1).0);
        }
        if due(self.eewr_done_at, self.now) {
            self.eewr_done_at = None;
            self.or(regs::EEWR.offset, Eerd(0).with(Eerd::DONE, 1).0);
        }
        if due(self.phy_rst_comp_at, self.now) {
            self.phy_rst_comp_at = None;
            self.or(regs::PHPM.offset, Phpm(0).with(Phpm::RST_COMP, 1).0);
        }
        if due(self.fludone_at, self.now) {
            self.fludone_at = None;
            self.flash_image.clone_from(&self.shadow);
            self.flash_commits += 1;
            self.or(regs::EECD.offset, Eecd(0).with(Eecd::FLUDONE, 1).0);
        }
        if due(self.phy.aneg_done_at, self.now) {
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
            self.eewr_done_at,
            self.phy_rst_comp_at,
            self.fludone_at,
            self.phy.aneg_done_at,
        ]
        .into_iter()
        .flatten()
        .min()
    }
}

impl DwordRegs for IgcModel {
    fn read_dword(&mut self, _bus: &mut Bus, offset: usize) -> u32 {
        self.read_reg(offset)
    }
    fn write_dword(&mut self, bus: &mut Bus, offset: usize, value: u32) {
        self.write_reg(bus, offset, value);
    }
}

impl Device for IgcModel {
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

    /// The legacy/MSI line: `ICR & IMS`; in MSI-X mode any enabled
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
        if self.vanished {
            return Vec::new();
        }
        if !self.msix_mode() {
            return if self.irq_asserted() {
                vec![0]
            } else {
                Vec::new()
            };
        }
        let bits = self.get(regs::EICR.offset) & self.get(regs::EIMS.offset);
        (0..32u16).filter(|v| bits & (1 << v) != 0).collect()
    }
}

/// A shadow-RAM image of `words` words for `mac` with a valid checksum
/// over words `0..=0x3F`: MAC in words 0..3, the PCI ids, the rest blank.
#[must_use]
pub fn nvm_image(mac: [u8; 6], words: usize) -> Vec<u16> {
    let mut w = vec![0xFFFFu16; words.max(0x40)];
    for x in &mut w[..0x40] {
        *x = 0;
    }
    w[0] = u16::from_le_bytes([mac[0], mac[1]]);
    w[1] = u16::from_le_bytes([mac[2], mac[3]]);
    w[2] = u16::from_le_bytes([mac[4], mac[5]]);
    w[0x0A] = 0x0C03;
    w[0x0C] = VENDOR_INTEL;
    w[0x0E] = VENDOR_INTEL;
    let sum = w[..0x3F].iter().fold(0u16, |a, x| a.wrapping_add(*x));
    w[0x3F] = 0xBABAu16.wrapping_sub(sum);
    w
}

/// `(ihl, protocol, l4 bytes)` of an untagged, unfragmented IPv4 frame.
fn ipv4(data: &[u8]) -> Option<(usize, u8, Option<&[u8]>)> {
    if data.len() < 34 || u16::from_be_bytes([data[12], data[13]]) != 0x0800 {
        return None;
    }
    let ip = &data[14..];
    let ihl = usize::from(ip[0] & 0xF) * 4;
    if ip[0] >> 4 != 4 || ihl < 20 || ip.len() < ihl {
        return None;
    }
    let total = usize::from(u16::from_be_bytes([ip[2], ip[3]])).min(ip.len());
    let frag = u16::from_be_bytes([ip[6], ip[7]]) & 0x3FFF != 0;
    let l4 = (!frag && total >= ihl).then(|| &ip[ihl..total]);
    Some((ihl, ip[9], l4))
}

/// The Toeplitz hash of `input` under `key` (Microsoft RSS).
#[must_use]
pub fn toeplitz(key: &[u8; 40], input: &[u8]) -> u32 {
    let mut result = 0u32;
    let mut window = u32::from_be_bytes([key[0], key[1], key[2], key[3]]);
    for (next, byte) in (4..).zip(input.iter()) {
        for bit in (0..8).rev() {
            if byte & (1 << bit) != 0 {
                result ^= window;
            }
            let kbyte = *key.get(next).unwrap_or(&0);
            let kbit = (kbyte >> bit) & 1;
            window = (window << 1) | u32::from(kbit);
        }
    }
    result
}

fn ones_sum(data: &[u8], seed: u32) -> u16 {
    let mut s = seed;
    let mut i = 0;
    while i + 1 < data.len() {
        s += u32::from(u16::from_be_bytes([data[i], data[i + 1]]));
        i += 2;
    }
    if i < data.len() {
        s += u32::from(data[i]) << 8;
    }
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    s as u16
}

fn l4_sum(ip: &[u8], l4: &[u8]) -> u16 {
    let mut s = 0u32;
    for i in (12..20).step_by(2) {
        s += u32::from(u16::from_be_bytes([ip[i], ip[i + 1]]));
    }
    s += u32::from(ip[9]);
    s += l4.len() as u32;
    ones_sum(l4, s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::PciId;

    fn bus() -> Bus {
        Bus::new(BusAddr(0x1000_0000))
    }
    fn rd(m: &mut IgcModel, b: &mut Bus, off: usize) -> u32 {
        m.mmio_read(b, off, Width::W32) as u32
    }
    fn wr(m: &mut IgcModel, b: &mut Bus, off: usize, v: u32) {
        m.mmio_write(b, off, Width::W32, u64::from(v));
    }
    fn mdic(m: &mut IgcModel, b: &mut Bus, op: u32, reg: u32, data: u16) -> Mdic {
        wr(
            m,
            b,
            regs::MDIC.offset,
            Mdic(0)
                .with(Mdic::OP, op)
                .with(Mdic::REG, reg)
                .with(Mdic::DATA, u32::from(data))
                .0,
        );
        Mdic(rd(m, b, regs::MDIC.offset))
    }

    #[test]
    fn toeplitz_matches_the_microsoft_vectors() {
        let key = pure_igc::ctrl::DEFAULT_RSS_KEY;
        // 66.9.149.187:2794 -> 161.142.100.80:1766
        let ips = [66, 9, 149, 187, 161, 142, 100, 80];
        assert_eq!(toeplitz(&key, &ips), 0x323e_8fc2);
        let mut with_ports = ips.to_vec();
        with_ports.extend_from_slice(&2794u16.to_be_bytes());
        with_ports.extend_from_slice(&1766u16.to_be_bytes());
        assert_eq!(toeplitz(&key, &with_ports), 0x51cc_c178);
    }

    #[test]
    fn nvm_flash_and_checksum() {
        let mut m = IgcModel::new(ModelConfig::default());
        let mut b = bus();
        let sum = m.shadow[..0x40]
            .iter()
            .fold(0u16, |a, x| a.wrapping_add(*x));
        assert_eq!(sum, 0xBABA);
        wr(&mut m, &mut b, regs::EERD.offset, (0x0C << 2) | 1);
        let v = Eerd(rd(&mut m, &mut b, regs::EERD.offset));
        assert!(v.is_set(Eerd::DONE));
        assert_eq!(v.get(Eerd::DATA), u32::from(VENDOR_INTEL));
        wr(
            &mut m,
            &mut b,
            regs::EEWR.offset,
            (0x1234 << 16) | (0x20 << 2) | 1,
        );
        assert!(Eerd(rd(&mut m, &mut b, regs::EEWR.offset)).is_set(Eerd::DONE));
        assert_eq!(m.shadow[0x20], 0x1234);
        assert_ne!(m.flash_image()[0x20], 0x1234);
        let e = rd(&mut m, &mut b, regs::EECD.offset);
        assert!(Eecd(e).is_set(Eecd::FLUDONE) && Eecd(e).is_set(Eecd::FLASH_DETECTED));
        wr(
            &mut m,
            &mut b,
            regs::EECD.offset,
            Eecd(e).with(Eecd::FLUPD, 1).0,
        );
        assert!(!Eecd(rd(&mut m, &mut b, regs::EECD.offset)).is_set(Eecd::FLUDONE));
        m.tick(&mut b, Instant::ZERO + Duration::from_millis(10));
        assert!(Eecd(rd(&mut m, &mut b, regs::EECD.offset)).is_set(Eecd::FLUDONE));
        assert_eq!((m.flash_image()[0x20], m.flash_commits), (0x1234, 1));
    }

    #[test]
    fn phy_mmd_window_and_link_resolution() {
        let mut m = IgcModel::new(ModelConfig::default());
        let mut b = bus();
        let id1 = mdic(&mut m, &mut b, Mdic::OP_READ, 2, 0);
        assert!(id1.is_set(Mdic::READY) && !id1.is_set(Mdic::ERROR));
        assert_eq!(id1.get(Mdic::DATA), PHY_ID >> 16);
        assert_eq!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 0x1E, 0).get(Mdic::DATA),
            u32::from(GPHY_VERSION)
        );
        // MMD 7.32 through the window: address, then data.
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 13, 7);
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 14, 0x20);
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 13, 0x4007);
        assert_eq!(
            mdic(&mut m, &mut b, Mdic::OP_READ, 14, 0).get(Mdic::DATA),
            0x80
        );
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 14, 0);
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 13, 0);
        assert_eq!(m.phy_mmd(7, 0x20), 0);
        // Without 2.5G the link resolves at 1000.
        wr(
            &mut m,
            &mut b,
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::SLU, 1).0,
        );
        mdic(&mut m, &mut b, Mdic::OP_WRITE, 0, 0x1340);
        m.tick(&mut b, Instant::ZERO + Duration::from_secs(1));
        let s = Status(rd(&mut m, &mut b, regs::STATUS.offset));
        assert!(
            s.is_set(Status::LU) && s.is_set(Status::SPEED_1000) && !s.is_set(Status::SPEED_2500)
        );
        // Bad PHY address errors.
        let e = {
            wr(
                &mut m,
                &mut b,
                regs::MDIC.offset,
                Mdic(0).with(Mdic::OP, Mdic::OP_READ).with(Mdic::PHY, 1).0,
            );
            Mdic(rd(&mut m, &mut b, regs::MDIC.offset))
        };
        assert!(e.is_set(Mdic::ERROR));
    }

    #[test]
    fn phy_reset_handshake_and_semaphores() {
        let mut m = IgcModel::new(ModelConfig::default());
        let mut b = bus();
        assert!(Phpm(rd(&mut m, &mut b, regs::PHPM.offset)).is_set(Phpm::RST_COMP));
        wr(
            &mut m,
            &mut b,
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::PHY_RST, 1).0,
        );
        assert!(!Phpm(rd(&mut m, &mut b, regs::PHPM.offset)).is_set(Phpm::RST_COMP));
        wr(&mut m, &mut b, regs::CTRL.offset, 0);
        m.tick(&mut b, Instant::ZERO + Duration::from_micros(60));
        assert!(Phpm(rd(&mut m, &mut b, regs::PHPM.offset)).is_set(Phpm::RST_COMP));
        assert_eq!(m.phy_resets(), 2);
        assert_eq!(rd(&mut m, &mut b, regs::SWSM.offset) & 1, 0);
        assert_eq!(rd(&mut m, &mut b, regs::SWSM.offset) & 1, 1);
        wr(&mut m, &mut b, regs::SWSM.offset, 0);
        assert_eq!(rd(&mut m, &mut b, regs::SWSM.offset) & 1, 0);
        m.inject(Fault::FirmwareHoldsSwFwSync);
        assert_eq!(rd(&mut m, &mut b, regs::SW_FW_SYNC.offset), 0xFFFF_0000);
    }

    #[test]
    fn interrupts_route_through_row_major_ivar() {
        let mut m = IgcModel::new(ModelConfig::default());
        let mut b = bus();
        wr(
            &mut m,
            &mut b,
            regs::GPIE.offset,
            Gpie(0).with(Gpie::MSIX_MODE, 1).0,
        );
        wr(
            &mut m,
            &mut b,
            regs::ivar(1).offset,
            0x0000_8200 | (0x83 << 16),
        );
        assert_eq!(m.queue_vector(3, false), Some(3));
        assert_eq!(m.queue_vector(2, true), Some(2));
        assert_eq!(m.queue_vector(2, false), None);
        wr(&mut m, &mut b, regs::EIMS.offset, 0xF);
        m.raise_queue(Icr(0).with(Icr::RXT0, 1), 3, false);
        assert_eq!(m.asserted_vectors(), vec![3]);
        m.vanish();
        assert_eq!(rd(&mut m, &mut b, regs::STATUS.offset), u32::MAX);
    }

    #[test]
    fn pci_config_has_l1ss() {
        let c = pci_config(&ModelConfig::default());
        assert_eq!(
            PciId::read_from(&c),
            PciId::new(VENDOR_INTEL, pure_igc::quirks::dev_id::I225_LM)
        );
        assert_eq!(c.read32(L1SS_OFFSET) & 0xFFFF, 0x1E);
        assert_eq!(c.read32(L1SS_OFFSET + 8), 0xF);
        assert_eq!(c.read32(0x1000), u32::MAX);
        assert!(c.find_capability(0x10).is_some());
    }
}
