//! # halos-r8169-model
//!
//! A software Realtek RTL8168h (`10ec:8168`, `RTL_GIGA_MAC_VER_46`),
//! RTL8125B (`10ec:8125`, `VER_63`), RTL8169SC (`10ec:8169`, `VER_05`) or
//! RTL8127A (`10ec:8127`, `VER_80`)
//! implementing [`sim::Device`], for exercising `halos-r8169` against
//! something that behaves like the silicon. QEMU emulates no r8169, so this
//! model is the only device the driver runs against in this repository.
//!
//! What it does, from the register descriptions in Linux `r8169_main.c`
//! (Realtek publishes no datasheet for these parts) and the RTL8169 /
//! RTL8139 datasheet behaviour of the shared core:
//!
//! * a byte-addressed register file with mixed widths and the side
//!   effects that matter: the chip id in `TxConfig` bits 31:20,
//!   `ChipCmd.CmdReset` self-clearing after a delay (and resetting the ring
//!   indices, interrupt state and engines), `Cfg9346` locking `MAC0..5` and
//!   `Config0..5`, write-1-to-clear `IntrStatus` (16-bit on 8168/8169,
//!   32-bit at `0x3c` on 8125), `PHYstatus` computed from the PHY, `MCU`
//!   and `TXCFG_EMPTY` FIFO status, the tally counter dump and reset;
//! * every indirect window the driver uses, each a flag-handshake
//!   protocol: ERI (`ERIAR`/`ERIDR`, byte-enable masks), MAC OCP (`OCPDR`,
//!   synchronous), GPHY OCP (`GPHY_OCP`, the PHY of 8168g and later),
//!   `PHYAR` (the PHY of 8169/8168 before g), EPHY (`EPHYAR`), CSI
//!   (`CSIAR`/`CSIDR`) and e-fuse (`EFUSEAR`);
//! * an integrated PHY behind those windows: standard MII registers with
//!   `BMCR.RESET` self-clearing, `ANRESTART` starting a timed
//!   autonegotiation, `PDOWN`, `BMSR` link/aneg status; everything else a
//!   plain store (the vendor parameter writes land there);
//! * a Tx engine kicked by `TxPoll.NPQ` (or `TxPoll_8125` bit 0) that walks
//!   descriptors from `TxDescStartAddr` while `DescOwn` is set, gathers
//!   `FirstFrag..LastFrag`, clears `DescOwn`, wraps at `RingEnd`, raises
//!   `TxOK`;
//! * an Rx engine fed by [`R8169Model::inject_frame`]: `RxConfig` accept
//!   bits, the `MAR` multicast hash (in each family's byte order), the
//!   station address, multi-descriptor frames when a buffer is short,
//!   protocol id bits, VLAN stripping into `opts2`, `RxDescUnavail`
//!   (`RxOverflow`) when the next descriptor is not owned;
//! * on RTL8127A, receive side scaling: the Toeplitz hash
//!   (`eth::rss::toeplitz`) of IPv4 and TCP/UDP-over-IPv4 frames under the
//!   key in `RSS_KEY_REG` and the types `RSS_CTRL_8125` enables, the ring
//!   from the indirection table, up to eight rings (`Q_NUM_CTRL_8125`,
//!   `RxDescAddr` and `RDSAR_Q1..7`), the `RX_DESC_TYPE_RSS` write-back
//!   (`rss_info`/`rss_result` over the buffer address) when
//!   `RTL_DESC_TYPE_CTRL` selects it, and vector-mapped interrupts
//!   (`INT_CFG0_8125.ENABLE`: `IMR_SET/CLEAR_VEC_MAP_REG`, `ISR_VEC_MAP_REG`,
//!   Rx ring `q` on vector `q`, Tx on 8, link on 29; `asserted_vectors`);
//! * link control ([`set_link`](R8169Model::set_link)) with `LinkChg`;
//! * fault injection ([`Fault`]) and [`vanish`](R8169Model::vanish).
//!
//! Descriptors and counters are encoded and decoded with `r8169::wire`
//! (pure data code shared with the driver); everything about behaviour is
//! written here independently so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hw::{BusAddr, Instant};
use r8169::regs::{self, ChipCmd, IntrStatus, PhyStatus, cfg9346, cpcmd, rxcfg};
use r8169::wire::counters::Counters;
use r8169::wire::rx::{
    RSS_INFO_OFFSET, RSS_OPTS1_OFFSET, RSS_OPTS2_OFFSET, RSS_RESULT_OFFSET, RX_VLAN_TAG, RxStatus,
    rss as rss_bits,
};
use r8169::wire::tx::{LEN_MASK, TxDesc};
use r8169::wire::{DESC_SIZE, desc};
use sim::Ctx;
use sim::{Bus, Device, Presence, Width};

/// Bytes of register space modelled (the 8125 registers reach `0x6048`).
pub const REGS_SIZE: usize = 0x8000;
/// Rx rings the RSS engine can fill (`R8169_MAX_RX_QUEUES`).
pub const RX_RINGS: usize = 8;

/// Which chip the model is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// RTL8168h/8111h (`xid 0x541`, `VER_46`): GPHY OCP PHY, ERI, EPHY,
    /// MAC OCP, 16-bit interrupt registers.
    Rtl8168h,
    /// RTL8125B (`xid 0x641`, `VER_63`): the 8125 register layout
    /// (32-bit interrupts at `0x38`/`0x3c`, `TxPoll_8125`).
    Rtl8125b,
    /// RTL8169SC/8110SC (`xid 0x180`, `VER_05`): the PCI part, `PHYAR` PHY.
    Rtl8169sc,
    /// RTL8127A (`xid 0x6c9`, `VER_80`): the 8125 layout plus RSS (key,
    /// indirection table, up to eight Rx rings at `RxDescAddr` and
    /// `RDSAR_Q1..7`, the `RX_DESC_TYPE_RSS` write-back) and the
    /// vector-mapped interrupt registers.
    Rtl8127a,
}

impl Chip {
    /// The `xid` the chip reports (`TxConfig` bits 31:20).
    #[must_use]
    pub const fn xid(self) -> u32 {
        match self {
            Chip::Rtl8168h => 0x541,
            Chip::Rtl8125b => 0x641,
            Chip::Rtl8169sc => 0x180,
            Chip::Rtl8127a => 0x6c9,
        }
    }
    /// Its PCI device id.
    #[must_use]
    pub const fn device_id(self) -> u16 {
        match self {
            Chip::Rtl8168h => 0x8168,
            Chip::Rtl8125b => 0x8125,
            Chip::Rtl8169sc => 0x8169,
            Chip::Rtl8127a => 0x8127,
        }
    }
    const fn is_8125(self) -> bool {
        matches!(self, Chip::Rtl8125b | Chip::Rtl8127a)
    }
    const fn is_8169(self) -> bool {
        matches!(self, Chip::Rtl8169sc)
    }
}

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip.
    pub chip: Chip,
    /// The factory MAC address (in ERI `0xe0`, `MAC0_BKP` and `MAC0..5`).
    pub mac: [u8; 6],
    /// The PHY id (`PHYSID1 << 16 | PHYSID2`).
    pub phy_id: u32,
    /// Is a cable plugged in at start?
    pub link_up: bool,
    /// Autonegotiation time after `BMCR.ANRESTART`.
    pub autoneg_latency: Duration,
    /// Time `ChipCmd.CmdReset` stays set.
    pub reset_latency: Duration,
    /// Received frames carry their FCS in the buffer and the length.
    pub deliver_fcs: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            chip: Chip::Rtl8168h,
            mac: [0x00, 0xe0, 0x4c, 0x68, 0x00, 0x01],
            phy_id: 0x001c_c912,
            link_up: true,
            autoneg_latency: Duration::from_millis(300),
            reset_latency: Duration::from_micros(150),
            deliver_fcs: true,
        }
    }
}

/// Something the device does wrong. "Never" faults are sticky until
/// [`R8169Model::clear_faults`]; the rest apply once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `ChipCmd.CmdReset` never clears.
    ResetNeverDone,
    /// `ERIAR.FLAG` never flips.
    EriNeverDone,
    /// `GPHY_OCP.FLAG` never flips.
    GphyOcpNeverDone,
    /// `PHYAR.FLAG` never flips.
    PhyarNeverDone,
    /// `EPHYAR.FLAG` never flips.
    EphyNeverDone,
    /// `CSIAR.FLAG` never flips.
    CsiNeverDone,
    /// `MCU.LINK_LIST_RDY` never sets.
    LinkListNeverReady,
    /// `TxConfig.TXCFG_EMPTY` and `MCU.RXTX_EMPTY` never set.
    FifoNeverEmpty,
    /// The tally counter command bits never clear.
    CountersStuck,
    /// `BMCR.RESET` never clears.
    PhyResetStuck,
    /// The next received frame has a CRC error (`RxRES | RxCRC`).
    RxCrcError,
    /// The next received TCP/UDP frame fails its checksum.
    RxChecksumFail,
    /// The next `TxPoll` write is lost.
    LostTxPoll,
    /// Raise `SYSErr` now (a PCI error on 8169).
    SysErr,
}

impl Fault {
    const fn sticky(self) -> bool {
        !matches!(
            self,
            Fault::RxCrcError | Fault::RxChecksumFail | Fault::LostTxPoll | Fault::SysErr
        )
    }
}

/// A frame the Tx engine sent, with the option dwords of its first
/// descriptor.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxFrame {
    /// The bytes, all segments concatenated.
    pub bytes: Vec<u8>,
    /// `opts1` of the first descriptor (as the driver wrote it).
    pub opts1: u32,
    /// `opts2` of the first descriptor.
    pub opts2: u32,
    /// Descriptors the frame used.
    pub descriptors: u32,
}

/// The PHY behind the windows: standard MII registers plus a plain store.
#[derive(Debug, Clone)]
struct PhyModel {
    id: u32,
    bmcr: u16,
    store: BTreeMap<u32, u16>,
    /// `PHYAR` page (register `0x1f`).
    page: u16,
    partner: bool,
    aneg_done: bool,
    aneg_done_at: Option<Instant>,
    reset_stuck: bool,
}

use eth::mii::{
    BMCR_ANENABLE, BMCR_ANRESTART, BMCR_FULLDPLX, BMCR_PDOWN, BMCR_RESET, BMCR_SPEED1000,
};
/// `BMCR` after reset: autonegotiation on, gigabit full duplex selected.
const BMCR_DEFAULT: u16 = BMCR_ANENABLE | BMCR_FULLDPLX | BMCR_SPEED1000;

impl PhyModel {
    fn new(id: u32, partner: bool) -> Self {
        Self {
            id,
            bmcr: BMCR_DEFAULT,
            store: BTreeMap::new(),
            page: 0,
            partner,
            aneg_done: false,
            aneg_done_at: None,
            reset_stuck: false,
        }
    }

    fn link_up(&self) -> bool {
        self.partner
            && self.bmcr & BMCR_PDOWN == 0
            && (self.bmcr & BMCR_ANENABLE == 0 || self.aneg_done)
    }

    fn read_std(&self, reg: u16) -> u16 {
        match reg {
            0 => self.bmcr,
            1 => {
                let mut v = 0x7949;
                if self.link_up() {
                    v |= 0x0004;
                }
                if self.aneg_done {
                    v |= 0x0020;
                }
                v
            }
            2 => (self.id >> 16) as u16,
            3 => self.id as u16,
            5 => {
                if self.aneg_done {
                    0xcde1
                } else {
                    0
                }
            }
            10 => {
                if self.aneg_done {
                    0x7800
                } else {
                    0
                }
            }
            r => *self.store.get(&u32::from(r)).unwrap_or(&0),
        }
    }

    fn write_std(&mut self, now: Instant, latency: Duration, reg: u16, v: u16) {
        match reg {
            0 => {
                if v & BMCR_RESET != 0 {
                    // Back to defaults; autoneg restarts if enabled.
                    self.bmcr = if self.reset_stuck {
                        BMCR_DEFAULT | BMCR_RESET
                    } else {
                        BMCR_DEFAULT
                    };
                    self.start_aneg(now, latency);
                    return;
                }
                let restart = v & BMCR_ANRESTART != 0;
                let was_down = self.bmcr & BMCR_PDOWN != 0;
                self.bmcr = (v & !BMCR_ANRESTART) | (self.bmcr & BMCR_RESET);
                if restart || (was_down && v & BMCR_PDOWN == 0) {
                    self.start_aneg(now, latency);
                }
            }
            1..=3 => {}
            r => {
                self.store.insert(u32::from(r), v);
            }
        }
    }

    fn start_aneg(&mut self, now: Instant, latency: Duration) {
        self.aneg_done = false;
        self.aneg_done_at = (self.partner && self.bmcr & BMCR_ANENABLE != 0).then(|| now + latency);
    }

    /// A GPHY OCP access: `0xa400 + 2 * reg` is the standard page.
    fn ocp_read(&self, addr: u16) -> u16 {
        if (0xa400..0xa420).contains(&addr) {
            self.read_std((addr - 0xa400) / 2)
        } else {
            *self.store.get(&(0x1_0000 | u32::from(addr))).unwrap_or(&0)
        }
    }
    fn ocp_write(&mut self, now: Instant, latency: Duration, addr: u16, v: u16) {
        if (0xa400..0xa420).contains(&addr) {
            self.write_std(now, latency, (addr - 0xa400) / 2, v);
        } else {
            self.store.insert(0x1_0000 | u32::from(addr), v);
        }
    }

    /// A `PHYAR` access: register `0x1f` is the page; page 0 below `0x10`
    /// is the standard set.
    fn mdio_read(&self, reg: u16) -> u16 {
        if reg == 0x1f {
            return self.page;
        }
        if self.page == 0 && reg < 0x10 {
            return self.read_std(reg);
        }
        *self
            .store
            .get(&(0x2_0000 | (u32::from(self.page) << 5) | u32::from(reg)))
            .unwrap_or(&0)
    }
    fn mdio_write(&mut self, now: Instant, latency: Duration, reg: u16, v: u16) {
        if reg == 0x1f {
            self.page = v;
        } else if self.page == 0 && reg < 0x10 {
            self.write_std(now, latency, reg, v);
        } else {
            self.store
                .insert(0x2_0000 | (u32::from(self.page) << 5) | u32::from(reg), v);
        }
    }
}

/// The model.
#[derive(Debug)]
pub struct R8169Model {
    cfg: ModelConfig,
    regs: Vec<u8>,
    now: Instant,
    reset_done_at: Option<Instant>,
    eri: BTreeMap<u16, u32>,
    mac_ocp: BTreeMap<u16, u16>,
    mac_ocp_latch: u16,
    ephy: BTreeMap<u8, u16>,
    csi: BTreeMap<u16, u32>,
    phy: PhyModel,
    isr: u32,
    imr: u32,
    tx_idx: u32,
    /// `cur` of each Rx ring the device fills (ring 0 alone without RSS).
    rx_idx: [u32; RX_RINGS],
    link_was_up: bool,
    faults: Vec<Fault>,
    presence: Presence,
    counters: Counters,
    transmitted: VecDeque<TxFrame>,
    /// Frames dropped by the Rx engine (filter, no descriptor, disabled).
    pub rx_dropped: u64,
    /// Frames written to the Rx ring.
    pub rx_delivered: u64,
    /// Frames written to each Rx ring.
    pub rx_per_ring: [u64; RX_RINGS],
    /// `TxPoll` kicks seen.
    pub tx_polls: u64,
    /// Writes to `MAC0..5`/`Config0..5` while `Cfg9346` was locked
    /// (ignored, as on the chip).
    pub locked_writes: u64,
    /// Chip resets performed.
    pub resets: u64,
}

impl R8169Model {
    /// A powered-on chip.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            regs: vec![0u8; REGS_SIZE],
            now: Instant::ZERO,
            reset_done_at: None,
            eri: BTreeMap::new(),
            mac_ocp: BTreeMap::new(),
            mac_ocp_latch: 0,
            ephy: BTreeMap::new(),
            csi: BTreeMap::new(),
            phy: PhyModel::new(cfg.phy_id, cfg.link_up),
            isr: 0,
            imr: 0,
            tx_idx: 0,
            rx_idx: [0; RX_RINGS],
            link_was_up: false,
            faults: Vec::new(),
            presence: Presence::new(REGS_SIZE),
            counters: Counters::default(),
            transmitted: VecDeque::new(),
            rx_dropped: 0,
            rx_delivered: 0,
            rx_per_ring: [0; RX_RINGS],
            tx_polls: 0,
            locked_writes: 0,
            resets: 0,
            cfg,
        };
        m.power_on();
        m
    }

    /// The configuration the model was built from.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    fn power_on(&mut self) {
        let mac = self.cfg.mac;
        self.regs.fill(0);
        self.regs[0..6].copy_from_slice(&mac);
        self.regs[regs::MAC0_BKP..regs::MAC0_BKP + 6].copy_from_slice(&mac);
        // CPlusCmd: the BIOS leaves RxChkSum set on some boards.
        self.put(regs::CPLUS_CMD.offset, 2, u64::from(cpcmd::RX_CHK_SUM));
        self.eri
            .insert(0xe0, u32::from_le_bytes([mac[0], mac[1], mac[2], mac[3]]));
        self.eri
            .insert(0xe4, u32::from(u16::from_le_bytes([mac[4], mac[5]])));
        self.phy.start_aneg(self.now, self.cfg.autoneg_latency);
    }

    // --- register helpers ---

    fn get(&self, off: usize, bytes: usize) -> u64 {
        let mut v = 0u64;
        for i in 0..bytes {
            v |= u64::from(self.regs[off + i]) << (8 * i);
        }
        v
    }
    fn put(&mut self, off: usize, bytes: usize, v: u64) {
        for i in 0..bytes {
            self.regs[off + i] = (v >> (8 * i)) as u8;
        }
    }
    fn get32(&self, off: usize) -> u32 {
        self.get(off, 4) as u32
    }
    fn get8(&self, off: usize) -> u8 {
        self.regs[off]
    }

    /// A register's stored value (tests).
    #[must_use]
    pub fn reg(&self, off: usize, width: Width) -> u64 {
        self.get(off, width.bytes())
    }
    /// The MAC OCP register `reg`.
    #[must_use]
    pub fn mac_ocp(&self, reg: u16) -> u16 {
        *self.mac_ocp.get(&reg).unwrap_or(&0)
    }
    /// The ERI dword at `addr`.
    #[must_use]
    pub fn eri(&self, addr: u16) -> u32 {
        *self.eri.get(&addr).unwrap_or(&0)
    }
    /// The EPHY register `reg`.
    #[must_use]
    pub fn ephy(&self, reg: u8) -> u16 {
        *self.ephy.get(&reg).unwrap_or(&0)
    }
    /// The CSI dword at `addr`.
    #[must_use]
    pub fn csi(&self, addr: u16) -> u32 {
        *self.csi.get(&addr).unwrap_or(&0)
    }
    /// A standard PHY register.
    #[must_use]
    pub fn phy_reg(&self, reg: u16) -> u16 {
        self.phy.read_std(reg)
    }
    /// A GPHY OCP address.
    #[must_use]
    pub fn phy_ocp(&self, addr: u16) -> u16 {
        self.phy.ocp_read(addr)
    }
    /// Interrupt status (unacknowledged causes).
    #[must_use]
    pub fn isr(&self) -> u32 {
        self.isr
    }
    /// Interrupt mask.
    #[must_use]
    pub fn imr(&self) -> u32 {
        self.imr
    }
    /// The Rx engine's next descriptor (ring 0).
    #[must_use]
    pub fn rx_index(&self) -> u32 {
        self.rx_idx[0]
    }
    /// The Rx engine's next descriptor in ring `ring`.
    #[must_use]
    pub fn rx_index_of(&self, ring: usize) -> u32 {
        self.rx_idx[ring]
    }
    /// The Tx engine's next descriptor.
    #[must_use]
    pub fn tx_index(&self) -> u32 {
        self.tx_idx
    }
    /// The station address in `MAC0..5`.
    #[must_use]
    pub fn station_addr(&self) -> [u8; 6] {
        self.regs[0..6].try_into().unwrap_or([0; 6])
    }
    /// The tally counters as they stand.
    pub fn counters_mut(&mut self) -> &mut Counters {
        &mut self.counters
    }

    // --- public control ---

    /// Make the device misbehave.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::SysErr => self.raise(IntrStatus(0).with(IntrStatus::SYS_ERR, 1).0),
            Fault::PhyResetStuck => self.phy.reset_stuck = true,
            other => self.faults.push(other),
        }
    }
    /// Undo every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        self.phy.reset_stuck = false;
        self.phy.bmcr &= !BMCR_RESET;
    }
    /// Leave the bus: every read returns all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn take(&mut self, f: Fault) -> bool {
        if let Some(i) = self.faults.iter().position(|x| *x == f) {
            if !f.sticky() {
                self.faults.remove(i);
            }
            true
        } else {
            false
        }
    }

    /// Plug or unplug the cable.
    pub fn set_link(&mut self, up: bool) {
        self.phy.partner = up;
        if up {
            self.phy.start_aneg(self.now, self.cfg.autoneg_latency);
        } else {
            self.phy.aneg_done = false;
            self.phy.aneg_done_at = None;
        }
        self.update_link();
    }
    /// Is the link up?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.phy.link_up()
    }

    /// Frames transmitted so far, oldest first.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<TxFrame> {
        &self.transmitted
    }
    /// Take the oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<TxFrame> {
        self.transmitted.pop_front()
    }

    fn raise(&mut self, bits: u32) {
        self.isr |= bits;
    }

    fn update_link(&mut self) {
        let up = self.phy.link_up();
        if up != self.link_was_up {
            self.link_was_up = up;
            let bit = if self.vec_map() || (self.cfg.chip.is_8125() && self.imr & (1 << 29) != 0) {
                IntrStatus::LINK_CHG_8125
            } else {
                IntrStatus::LINK_CHG
            };
            self.raise(IntrStatus(0).with(bit, 1).0);
        }
    }

    fn advance(&mut self, now: Instant) {
        self.now = now;
        if let Some(t) = self.reset_done_at
            && now >= t
        {
            self.reset_done_at = None;
            let c = self.get8(regs::CHIP_CMD.offset) & !ChipCmd(0).with(ChipCmd::RESET, 1).0;
            self.regs[regs::CHIP_CMD.offset] = c;
        }
        if let Some(t) = self.phy.aneg_done_at
            && now >= t
        {
            self.phy.aneg_done_at = None;
            self.phy.aneg_done = true;
        }
        self.update_link();
    }

    fn next_wake(&self) -> Option<Instant> {
        [self.reset_done_at, self.phy.aneg_done_at]
            .into_iter()
            .flatten()
            .min()
    }

    fn config_locked(&self) -> bool {
        self.get8(regs::CFG9346.offset) & cfg9346::UNLOCK != cfg9346::UNLOCK
    }

    /// `ChipCmd.CmdReset`: engines off, indices to 0, interrupts cleared;
    /// the station address, configuration registers and PHY survive.
    fn chip_reset(&mut self) {
        self.resets += 1;
        self.tx_idx = 0;
        self.rx_idx = [0; RX_RINGS];
        self.isr = 0;
        self.imr = 0;
        let reset = ChipCmd(0).with(ChipCmd::RESET, 1).0;
        self.regs[regs::CHIP_CMD.offset] = reset;
        if self.has(Fault::ResetNeverDone) {
            self.reset_done_at = None;
        } else if self.cfg.reset_latency.is_zero() {
            self.regs[regs::CHIP_CMD.offset] = 0;
        } else {
            self.reset_done_at = Some(self.now + self.cfg.reset_latency);
        }
    }

    fn chip_cmd(&self) -> ChipCmd {
        ChipCmd(self.get8(regs::CHIP_CMD.offset))
    }

    // --- indirect windows ---

    fn eriar_write(&mut self, v: u32) {
        let cmd = regs::Eriar(v);
        let addr = cmd.get(regs::Eriar::ADDR) as u16 & !3;
        let mask = cmd.get(regs::Eriar::MASK);
        if self.has(Fault::EriNeverDone) {
            self.put(regs::ERIAR.offset, 4, u64::from(v));
            return;
        }
        if cmd.is_set(regs::Eriar::FLAG) {
            let data = self.get32(regs::ERIDR.offset);
            let old = self.eri(addr);
            let mut bytes = old.to_le_bytes();
            for (i, b) in bytes.iter_mut().enumerate() {
                if mask & (1 << i) != 0 {
                    *b = data.to_le_bytes()[i];
                }
            }
            self.eri.insert(addr, u32::from_le_bytes(bytes));
            self.put(regs::ERIAR.offset, 4, u64::from(v & !(1 << 31)));
        } else {
            let data = self.eri(addr);
            self.put(regs::ERIDR.offset, 4, u64::from(data));
            self.put(regs::ERIAR.offset, 4, u64::from(v | (1 << 31)));
        }
    }

    fn ocpdr_write(&mut self, v: u32) {
        let reg = ((v >> 15) & 0xfffe) as u16;
        if v & (1 << 31) != 0 {
            self.mac_ocp.insert(reg, v as u16);
        } else {
            self.mac_ocp_latch = self.mac_ocp(reg);
        }
        self.put(regs::OCPDR.offset, 4, u64::from(v & 0x7fff_0000));
    }

    fn gphy_ocp_write(&mut self, v: u32) {
        let reg = ((v >> 15) & 0xfffe) as u16;
        if self.has(Fault::GphyOcpNeverDone) {
            self.put(regs::GPHY_OCP.offset, 4, u64::from(v));
            return;
        }
        if v & (1 << 31) != 0 {
            self.phy
                .ocp_write(self.now, self.cfg.autoneg_latency, reg, v as u16);
            self.put(regs::GPHY_OCP.offset, 4, u64::from(v & 0x7fff_ffff));
            self.update_link();
        } else {
            let data = self.phy.ocp_read(reg);
            self.put(
                regs::GPHY_OCP.offset,
                4,
                u64::from((1 << 31) | (v & 0x7fff_0000) | u32::from(data)),
            );
        }
    }

    fn phyar_write(&mut self, v: u32) {
        let reg = ((v >> 16) & 0x1f) as u16;
        if self.has(Fault::PhyarNeverDone) {
            self.put(regs::PHYAR.offset, 4, u64::from(v));
            return;
        }
        if v & (1 << 31) != 0 {
            self.phy
                .mdio_write(self.now, self.cfg.autoneg_latency, reg, v as u16);
            self.put(regs::PHYAR.offset, 4, u64::from(v & 0x7fff_ffff));
            self.update_link();
        } else {
            let data = self.phy.mdio_read(reg);
            self.put(
                regs::PHYAR.offset,
                4,
                u64::from((1 << 31) | (v & 0x7fff_0000) | u32::from(data)),
            );
        }
    }

    fn ephyar_write(&mut self, v: u32) {
        let reg = ((v >> 16) & 0x1f) as u8;
        if self.has(Fault::EphyNeverDone) {
            self.put(regs::EPHYAR.offset, 4, u64::from(v));
            return;
        }
        if v & (1 << 31) != 0 {
            self.ephy.insert(reg, v as u16);
            self.put(regs::EPHYAR.offset, 4, u64::from(v & 0x7fff_ffff));
        } else {
            let data = self.ephy(reg);
            self.put(
                regs::EPHYAR.offset,
                4,
                u64::from((1 << 31) | (v & 0x7fff_0000) | u32::from(data)),
            );
        }
    }

    fn csiar_write(&mut self, v: u32) {
        let addr = (v & 0x0fff) as u16;
        if self.has(Fault::CsiNeverDone) {
            self.put(regs::CSIAR.offset, 4, u64::from(v));
            return;
        }
        if v & (1 << 31) != 0 {
            let data = self.get32(regs::CSIDR.offset);
            self.csi.insert(addr, data);
            self.put(regs::CSIAR.offset, 4, u64::from(v & 0x7fff_ffff));
        } else {
            let data = self.csi(addr);
            self.put(regs::CSIDR.offset, 4, u64::from(data));
            self.put(regs::CSIAR.offset, 4, u64::from(v | (1 << 31)));
        }
    }

    // --- counters ---

    fn counter_cmd(&mut self, bus: &mut Bus, v: u32) {
        let cmd = v & (regs::COUNTER_RESET | regs::COUNTER_DUMP);
        if cmd == 0 || self.has(Fault::CountersStuck) {
            self.put(regs::COUNTER_ADDR_LOW.offset, 4, u64::from(v));
            return;
        }
        let addr =
            (u64::from(self.get32(regs::COUNTER_ADDR_HIGH.offset)) << 32) | u64::from(v & !0x3f);
        if cmd & regs::COUNTER_RESET != 0 {
            self.counters = Counters::default();
        }
        if cmd & regs::COUNTER_DUMP != 0 {
            let block = self.counters.encode();
            let n = if self.cfg.chip.is_8125() {
                block.len()
            } else {
                64
            };
            bus.write(BusAddr(addr), &block[..n]);
        }
        self.put(regs::COUNTER_ADDR_LOW.offset, 4, u64::from(v & !cmd));
    }

    // --- Tx engine ---

    fn tx_poll(&mut self, bus: &mut Bus) {
        self.tx_polls += 1;
        if self.take(Fault::LostTxPoll) {
            return;
        }
        if !self.chip_cmd().is_set(ChipCmd::TX_ENB) {
            return;
        }
        let base = (u64::from(self.get32(regs::TX_DESC_START_ADDR_HIGH.offset)) << 32)
            | u64::from(self.get32(regs::TX_DESC_START_ADDR_LOW.offset));
        let mut frame: Option<TxFrame> = None;
        let mut sent_any = false;
        // A ring is at most 1024 descriptors; bound the walk.
        for _ in 0..1024 {
            let at = BusAddr(base + u64::from(self.tx_idx) * DESC_SIZE as u64);
            let mut raw = [0u8; DESC_SIZE];
            bus.read(at, &mut raw);
            let d = TxDesc::decode(&raw);
            if !d.owned() {
                break;
            }
            let mut buf = vec![0u8; (d.opts1 & LEN_MASK) as usize];
            bus.read(BusAddr(d.addr), &mut buf);
            if d.first() || frame.is_none() {
                frame = Some(TxFrame {
                    bytes: Vec::new(),
                    opts1: d.opts1,
                    opts2: d.opts2,
                    descriptors: 0,
                });
            }
            if let Some(f) = frame.as_mut() {
                f.bytes.extend_from_slice(&buf);
                f.descriptors += 1;
            }
            if d.last()
                && let Some(f) = frame.take()
            {
                self.counters.tx_packets += 1;
                self.counters.tx_octets += f.bytes.len() as u64;
                self.transmitted.push_back(f);
                sent_any = true;
            }
            bus.write_u32_le(at, d.opts1 & !desc::OWN);
            self.tx_idx = if d.ring_end() { 0 } else { self.tx_idx + 1 };
        }
        if sent_any {
            let bit = if self.vec_map() {
                IntrStatus::TOK_Q0
            } else {
                IntrStatus::TX_OK
            };
            self.raise(IntrStatus(0).with(bit, 1).0);
        }
    }

    // --- Rx engine ---

    /// The 64-bit multicast filter bit for hash `bit` as this family lays
    /// out `MAR0..7`: byte `bit / 8` on 8169, byte `7 - bit / 8` on later
    /// chips (which is why Linux swaps and byte-reverses the two words).
    fn mar_bit(&self, bit: u32) -> bool {
        let byte = if self.cfg.chip.is_8169() {
            bit / 8
        } else {
            7 - bit / 8
        };
        self.regs[regs::MAR0.offset + byte as usize] & (1 << (bit % 8)) != 0
    }

    fn accepts(&self, frame: &[u8]) -> bool {
        if frame.len() < 14 {
            return false;
        }
        let rxc = self.get32(regs::RX_CONFIG.offset);
        let dst: [u8; 6] = frame[..6].try_into().unwrap_or([0; 6]);
        if dst == [0xff; 6] {
            return rxc & rxcfg::ACCEPT_BROADCAST != 0;
        }
        if dst[0] & 1 != 0 {
            return rxc & rxcfg::ACCEPT_MULTICAST != 0
                && self.mar_bit(eth::crc::ether_crc(&dst) >> 26);
        }
        if rxc & rxcfg::ACCEPT_ALL_PHYS != 0 {
            return true;
        }
        rxc & rxcfg::ACCEPT_MY_PHYS != 0 && dst == self.station_addr()
    }

    fn vlan_strip(&self) -> bool {
        if self.cfg.chip.is_8125() {
            self.get32(regs::RX_CONFIG.offset) & rxcfg::RX_VLAN_8125 != 0
        } else {
            self.get(regs::CPLUS_CMD.offset, 2) as u16 & cpcmd::RX_VLAN != 0
        }
    }

    /// Is vector mapping on (`INT_CFG0_8125.ENABLE`, 8125 family)? Then the
    /// interrupt bits are per vector: Rx ring `q` is bit `q`, Tx bit 8,
    /// link bit 29, masked through `IMR_SET/CLEAR_VEC_MAP_REG`.
    fn vec_map(&self) -> bool {
        self.cfg.chip.is_8125()
            && regs::IntCfg0(self.get8(regs::INT_CFG0_8125.offset)).is_set(regs::IntCfg0::ENABLE)
    }

    /// Rx rings the device fills: `2^Q_NUM_CTRL_8125[4:2]` on RTL8127A.
    fn rx_rings(&self) -> usize {
        if self.cfg.chip != Chip::Rtl8127a {
            return 1;
        }
        let q = self.get(regs::Q_NUM_CTRL_8125.offset, 2) as u16;
        (1usize << ((q & regs::RTL_RX_Q_NUM_MASK) >> 2)).min(RX_RINGS)
    }

    /// The `RX_DESC_TYPE_RSS` write-back is on (`RTL_DESC_TYPE_CTRL`).
    fn rss_layout(&self) -> bool {
        self.cfg.chip == Chip::Rtl8127a
            && self.get8(regs::RTL_DESC_TYPE_CTRL.offset) & regs::RTL_DESC_TYPE_RSS != 0
    }

    /// The descriptor base of Rx ring `q`.
    fn rx_ring_base(&self, q: usize) -> u64 {
        let (high, low) = if q == 0 {
            (
                regs::RX_DESC_ADDR_HIGH.offset,
                regs::RX_DESC_ADDR_LOW.offset,
            )
        } else {
            let low = regs::RDSAR_Q1_LOW.offset + (q - 1) * 8;
            (low + 4, low)
        };
        (u64::from(self.get32(high)) << 32) | u64::from(self.get32(low))
    }

    /// The RSS engine on an untagged frame: `(rss_info, hash, ring)`.
    /// Hashes IPv4 (and TCP/UDP over it when `RSS_CTRL_8125` enables the
    /// type) with the Toeplitz function over the key in `RSS_KEY_REG`, and
    /// picks the ring from the indirection table at
    /// `RSS_INDIRECTION_TBL_REG` (entry `hash mod 2^RSS_HASH`). Anything
    /// else is unhashed and goes to ring 0.
    fn rss_classify(&self, data: &[u8]) -> (u32, u32, usize) {
        let ctrl = regs::RssCtrl(self.get32(regs::RSS_CTRL_8125.offset));
        let rings = self.rx_rings();
        if self.cfg.chip != Chip::Rtl8127a
            || !ctrl.is_set(regs::RssCtrl::IPV4_SUPP)
            || data.len() < 34
            || data[12..14] != [0x08, 0x00]
        {
            return (0, 0, 0);
        }
        let ihl = usize::from(data[14] & 0x0f) * 4;
        let mut input = data[26..34].to_vec();
        let mut info = rss_bits::INFO_IPV4;
        let l4 = 14 + ihl;
        let l4_type = match data[23] {
            6 if ctrl.is_set(regs::RssCtrl::TCP_IPV4_SUPP) => rss_bits::INFO_TCP,
            17 if ctrl.is_set(regs::RssCtrl::UDP_IPV4_SUPP) => rss_bits::INFO_UDP,
            _ => 0,
        };
        if l4_type != 0 && ihl >= 20 && data.len() >= l4 + 4 {
            input.extend_from_slice(&data[l4..l4 + 4]);
            info |= l4_type;
        }
        let key = &self.regs[regs::RSS_KEY_REG..regs::RSS_KEY_REG + 40];
        let hash = eth::rss::toeplitz(key, &input);
        let entries = 1usize << ctrl.get(regs::RssCtrl::HASH);
        let entry = self.regs[regs::RSS_INDIRECTION_TBL_REG + (hash as usize & (entries - 1))];
        (info, hash, usize::from(entry) & (rings - 1))
    }

    /// Receive `frame` from the wire: filter it, pick the Rx ring (RSS),
    /// write it into the descriptor(s) at that ring's index in the layout
    /// `RTL_DESC_TYPE_CTRL` selects, raise `RxOK` (or the ring's vector
    /// bit). `false` if dropped.
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        if !self.presence.is_present()
            || !self.chip_cmd().is_set(ChipCmd::RX_ENB)
            || !self.accepts(frame)
        {
            self.rx_dropped += 1;
            return false;
        }
        let mut data = frame.to_vec();
        let mut opts2 = 0u32;
        if data.len() >= 18 && data[12..14] == [0x81, 0x00] && self.vlan_strip() {
            let tci = u16::from_be_bytes([data[14], data[15]]);
            data.drain(12..16);
            opts2 = RX_VLAN_TAG | u32::from(tci.swap_bytes());
        }
        let rss = self.rss_layout();
        let (info, hash, ring) = self.rss_classify(&data);
        // Protocol id from the (untagged) frame.
        let mut proto = 0u32;
        if data.len() >= 34 && data[12..14] == [0x08, 0x00] {
            proto = match data[23] {
                6 => RxStatus::PROTO_TCP,
                17 => RxStatus::PROTO_UDP,
                _ => RxStatus::PROTO_IP,
            };
        }
        if self.cfg.deliver_fcs {
            data.extend_from_slice(&eth::crc::fcs(&data).to_le_bytes());
        }
        let csum_fail =
            proto != RxStatus::PROTO_IP && proto != 0 && self.take(Fault::RxChecksumFail);
        let crc_error = self.take(Fault::RxCrcError);
        // The status bits in the ring's layout (`enum rtl_rx_desc_bit`, or
        // the `*_RSS` bits of the RSS write-back).
        let status = if rss {
            let mut s = match proto {
                p if p == RxStatus::PROTO_TCP => rss_bits::TCPT,
                p if p == RxStatus::PROTO_UDP => rss_bits::UDPT,
                _ => 0,
            };
            if csum_fail {
                s |= if proto == RxStatus::PROTO_TCP {
                    rss_bits::TCPF
                } else {
                    rss_bits::UDPF
                };
            }
            if crc_error {
                s |= rss_bits::RES | rss_bits::CRC;
            }
            s
        } else {
            let mut s = proto;
            if csum_fail {
                s |= if proto == RxStatus::PROTO_TCP {
                    1 << 14
                } else {
                    1 << 15
                };
            }
            if crc_error {
                s |= (1 << 21) | (1 << 19);
            }
            s
        };
        let (opts1_at, opts2_at, addr_at): (usize, usize, usize) = if rss {
            (RSS_OPTS1_OFFSET, RSS_OPTS2_OFFSET, 0)
        } else {
            (0, 4, 8)
        };
        let base = self.rx_ring_base(ring);
        let vec_map = self.vec_map();
        // Check the descriptors the frame needs are ours before writing any.
        let mut idx = self.rx_idx[ring];
        let mut plan = Vec::new();
        let mut left = data.len();
        while left > 0 || plan.is_empty() {
            let at = BusAddr(base + u64::from(idx) * DESC_SIZE as u64);
            let opts1 = bus.read_u32_le(at.offset(opts1_at as u64));
            if opts1 & desc::OWN == 0 || plan.len() >= 1024 {
                self.rx_dropped += 1;
                self.counters.rx_missed = self.counters.rx_missed.wrapping_add(1);
                if !vec_map {
                    self.raise(IntrStatus(0).with(IntrStatus::RX_OVERFLOW, 1).0);
                }
                return false;
            }
            let size = (opts1 & 0x3fff) as usize;
            let n = left.min(size);
            plan.push((at, opts1, n));
            left -= n;
            idx = if opts1 & desc::EOR != 0 { 0 } else { idx + 1 };
            if size == 0 {
                break;
            }
        }
        let last = plan.len() - 1;
        let mut off = 0;
        for (i, (at, opts1, n)) in plan.into_iter().enumerate() {
            let addr = bus.read_u64_le(at.offset(addr_at as u64));
            bus.write(BusAddr(addr), &data[off..off + n]);
            off += n;
            let mut s = status | (opts1 & desc::EOR) | n as u32;
            if i == 0 {
                s |= desc::FS;
            }
            if i == last {
                s |= desc::LS;
            }
            if rss {
                // The write-back overwrites `rss_addr` with the hash.
                bus.write_u32_le(at.offset(RSS_INFO_OFFSET as u64), info);
                bus.write_u32_le(at.offset(RSS_RESULT_OFFSET as u64), hash);
            }
            bus.write_u32_le(at.offset(opts2_at as u64), opts2);
            bus.write_u32_le(at.offset(opts1_at as u64), s);
        }
        self.rx_idx[ring] = idx;
        self.rx_delivered += 1;
        self.rx_per_ring[ring] += 1;
        self.counters.rx_packets += 1;
        self.counters.rx_octets += frame.len() as u64;
        let bits = if vec_map {
            1 << ring
        } else if crc_error {
            IntrStatus(0).with(IntrStatus::RX_ERR, 1).0
        } else {
            IntrStatus(0).with(IntrStatus::RX_OK, 1).0
        };
        self.raise(bits);
        true
    }

    // --- register file ---

    fn read_reg(&mut self, off: usize, width: Width) -> u64 {
        let is_8125 = self.cfg.chip.is_8125();
        match (off, width) {
            (o, Width::W32) if o == regs::TX_CONFIG.offset => {
                let mut v = (self.cfg.chip.xid() << 20) | (self.get32(o) & 0x000f_f7ff);
                if !self.has(Fault::FifoNeverEmpty) {
                    v |= regs::txcfg::EMPTY;
                }
                u64::from(v)
            }
            (o, Width::W8) if o == regs::MCU.offset => {
                let mut v = self.get8(o) & !(regs::Mcu::RXTX_EMPTY | 0x02);
                if !self.has(Fault::FifoNeverEmpty) {
                    v |= regs::Mcu::RXTX_EMPTY;
                }
                if !self.has(Fault::LinkListNeverReady) {
                    v |= 0x02;
                }
                u64::from(v)
            }
            (o, Width::W8) if o == regs::PHY_STATUS.offset => {
                let mut s = PhyStatus(0);
                if self.phy.link_up() {
                    s = s
                        .with(PhyStatus::LINK_STATUS, 1)
                        .with(PhyStatus::FULL_DUP, 1)
                        .with(PhyStatus::SPEED_1000F, 1)
                        .with(PhyStatus::TX_FLOW_CTRL, 1)
                        .with(PhyStatus::RX_FLOW_CTRL, 1);
                }
                u64::from(s.0)
            }
            (o, Width::W16) if !is_8125 && o == regs::INTR_STATUS.offset => {
                u64::from(self.isr & 0xffff)
            }
            (o, Width::W16) if !is_8125 && o == regs::INTR_MASK.offset => {
                u64::from(self.imr & 0xffff)
            }
            (o, Width::W32) if is_8125 && o == regs::INTR_STATUS_8125.offset => u64::from(self.isr),
            (o, Width::W32) if is_8125 && o == regs::INTR_MASK_8125.offset => u64::from(self.imr),
            (o, Width::W32) if is_8125 && o == regs::ISR_VEC_MAP_REG.offset => u64::from(self.isr),
            (o, Width::W16) if is_8125 && o == regs::INTR_MITIGATE.offset => {
                // rtl_rxtx_empty_cond_2: the 8125's FIFO-empty bits.
                let mut v = self.get(o, 2);
                if !self.has(Fault::FifoNeverEmpty) {
                    v |= 0x0103;
                }
                v
            }
            (o, Width::W32) if o == regs::OCPDR.offset => {
                self.get(o, 4) | u64::from(self.mac_ocp_latch)
            }
            (o, Width::W32) if o == regs::EFUSEAR.offset => u64::from(self.get32(o) | (1 << 31)),
            _ => self.get(off, width.bytes()),
        }
    }

    fn write_reg(&mut self, bus: &mut Bus, off: usize, width: Width, v: u64) {
        let is_8125 = self.cfg.chip.is_8125();
        let v32 = v as u32;
        match (off, width) {
            (o, Width::W8) if o == regs::CHIP_CMD.offset => {
                let c = ChipCmd(v as u8);
                if c.is_set(ChipCmd::RESET) {
                    self.chip_reset();
                } else {
                    let keep = self.get8(o) & ChipCmd(0).with(ChipCmd::RESET, 1).0;
                    self.regs[o] = (v as u8) | keep;
                }
            }
            (o, Width::W8) if !is_8125 && o == regs::TX_POLL.offset => {
                if v & 0x40 != 0 {
                    self.tx_poll(bus);
                }
            }
            (o, Width::W16) if is_8125 && o == regs::TX_POLL_8125.offset => {
                if v & 1 != 0 {
                    self.tx_poll(bus);
                }
            }
            (o, Width::W16) if !is_8125 && o == regs::INTR_STATUS.offset => {
                self.isr &= !(v32 & 0xffff);
            }
            (o, Width::W16) if !is_8125 && o == regs::INTR_MASK.offset => self.imr = v32 & 0xffff,
            (o, Width::W32) if is_8125 && o == regs::INTR_STATUS_8125.offset => self.isr &= !v32,
            (o, Width::W32) if is_8125 && o == regs::INTR_MASK_8125.offset => self.imr = v32,
            (o, Width::W32) if is_8125 && o == regs::ISR_VEC_MAP_REG.offset => self.isr &= !v32,
            (o, Width::W32) if is_8125 && o == regs::IMR_SET_VEC_MAP_REG.offset => self.imr |= v32,
            (o, Width::W32) if is_8125 && o == regs::IMR_CLEAR_VEC_MAP_REG.offset => {
                self.imr &= !v32;
            }
            (o, Width::W32) if o == regs::ERIAR.offset => self.eriar_write(v32),
            (o, Width::W32) if o == regs::OCPDR.offset => self.ocpdr_write(v32),
            (o, Width::W32) if o == regs::GPHY_OCP.offset => self.gphy_ocp_write(v32),
            (o, Width::W32) if o == regs::PHYAR.offset => self.phyar_write(v32),
            (o, Width::W32) if o == regs::EPHYAR.offset => self.ephyar_write(v32),
            (o, Width::W32) if o == regs::CSIAR.offset => self.csiar_write(v32),
            (o, Width::W32) if o == regs::COUNTER_ADDR_LOW.offset => self.counter_cmd(bus, v32),
            (o, _) if (o < 8 || (0x51..=0x56).contains(&o)) && self.config_locked() => {
                self.locked_writes += 1;
            }
            _ => self.put(off, width.bytes(), v),
        }
    }
}

impl Device for R8169Model {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_reg(offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.write_reg(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now);
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.isr & self.imr != 0
    }

    /// With vector mapping on, each pending unmasked bit is its vector
    /// (Rx ring `q` = vector `q`, Tx 8, link 29); otherwise the one line.
    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.presence.is_present() {
            return Vec::new();
        }
        let pending = self.isr & self.imr;
        if !self.vec_map() {
            return if pending != 0 { vec![0] } else { Vec::new() };
        }
        (0..32u16).filter(|v| pending & (1 << v) != 0).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fcs_of_known_vector() {
        // CRC-32 (IEEE) of "123456789" is 0xcbf43926.
        assert_eq!(eth::crc::fcs(b"123456789"), 0xcbf4_3926);
    }

    #[test]
    fn phy_paging_and_reset() {
        let mut p = PhyModel::new(0x001c_c912, true);
        assert_eq!(p.ocp_read(0xa404), 0x001c);
        assert_eq!(p.ocp_read(0xa406), 0xc912);
        p.ocp_write(Instant::ZERO, Duration::ZERO, 0xb87c, 0x1234);
        assert_eq!(p.ocp_read(0xb87c), 0x1234);
        p.mdio_write(Instant::ZERO, Duration::ZERO, 0x1f, 2);
        p.mdio_write(Instant::ZERO, Duration::ZERO, 0x05, 0x99);
        assert_eq!(p.mdio_read(0x05), 0x99);
        p.mdio_write(Instant::ZERO, Duration::ZERO, 0x1f, 0);
        assert_eq!(p.mdio_read(0x02), 0x001c);
        p.write_std(Instant::ZERO, Duration::ZERO, 0, BMCR_RESET);
        assert_eq!(p.read_std(0), BMCR_DEFAULT);
    }
}
