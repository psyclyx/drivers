//! # halos-ixgbe-model
//!
//! A software Intel 10 GbE port implementing [`sim::Device`]: an 82599
//! with an SFP+ cage (the default), an X540 or X550 with the internal
//! 10GBASE-T PHY, or an X550EM, chosen by PCI device id. Derived from the
//! 82599, X540 and X550 datasheets (register side effects, the I2C and
//! MDIO cycles, the firmware host interface), written independently of
//! the driver's behaviour; it shares only the driver's register names and
//! the pure descriptor and command codecs:
//!
//! * the register file: `CTRL.RST`/`LNK_RST` (a reset back to power-on
//!   values that self-clears after [`ModelConfig::reset_latency`], `RAR[0]`
//!   reloaded), `CTRL.GIO_DIS` → `STATUS.GIO`, `EEC` (size, present,
//!   auto-read done), `EERD` over an NVM image whose checksum the model
//!   computes itself for the MAC's layout (with a PHY init list and SFP
//!   init sequences), the `SWSM`/`GSSR` semaphores (82599) or `SWSM` +
//!   `SW_FW_SYNC.REGSMP` (X540+), the firmware host interface (`HICR`,
//!   `FLEX_MNG`: shadow-RAM reads) on X550+;
//! * an SFP+ module on a bit-banged I2C bus (an I2C slave clocked by
//!   `I2CCTL`, answering at `0xA0` from [`ModelConfig::sfp`]), `CORECTL`
//!   writes recorded, `AUTOC`/`AUTOC2`/`ANLP1` with link coming up after an
//!   autonegotiation restart;
//! * a clause-45 PHY behind `MSCA`/`MSRWD` (X540/X550): ids, speed
//!   ability, the advertisement registers, autonegotiation restart;
//! * `LINKS` (up, speed, KX autonegotiation complete), `LSC` on every link
//!   change;
//! * the extended interrupt block (`EICR` read-to-clear, `EICS` read
//!   without clearing, `EIMS`/`EIMC`/`EIMS_EX`, `EIAM` auto-mask, the
//!   `IVAR`/`IVAR_MISC` vector routing in MSI-X mode);
//! * Tx queues walking advanced context and data descriptors (VLAN
//!   insertion, IPv4 and TCP/UDP checksum insertion, `DD` on `RS`), Rx
//!   queues fed by [`IxgbeModel::inject_frame`] (RAR/MTA/promiscuous and
//!   VLAN filtering, tag stripping per queue, RSS over `RSSRK`/`RETA`/
//!   `ERETA`/`MRQC` with the Toeplitz hash, checksum status, multi-buffer
//!   frames, missed-packet counting), clear-on-read statistics;
//! * fault injection ([`Fault`]) and [`IxgbeModel::vanish`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use eth::ip::ones_sum;
use hw::{BusAddr, Instant, PciId};
use intel_eth::filters::{mc_hash, mta_position};
use ixgbe::quirks::{self, I2cLayout, MacInfo, MacType, MediaType, SemKind, dev_id};
use ixgbe::regs::{
    self, Autoc, Ctrl, Eec, Fctrl, Gpie, Hicr, Links, Msca, Rah, Rxctrl, Rxdctl, Srrctl, Swsm,
    Txdctl, Vlnctrl, eicr, stats,
};
use ixgbe::wire::DESC_SIZE;
use ixgbe::wire::hostif;
use ixgbe::wire::rx::{RxStatErr, RxWriteback, pkt_type};
use ixgbe::wire::tx::{
    L4Type, POPTS_IXSM, POPTS_TXSM, STAT_DD, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind,
};
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Bus, Ctx, Device, Presence, Width};

/// BAR0 is 128 KiB.
pub const BAR0_SIZE: usize = regs::BAR0_SIZE;
/// The model's queue count (the register map has 128).
pub const QUEUES: usize = 128;
/// The default station address.
pub const DEFAULT_MAC: [u8; 6] = [0x52, 0x54, 0x00, 0xab, 0xcd, 0x01];
/// The PCI function's id for `device`.
#[must_use]
pub const fn pci_id(device: u16) -> PciId {
    PciId::new(quirks::VENDOR_INTEL, device)
}

/// NVM word of the PHY init list (`IXGBE_PHY_INIT_OFFSET_NL` points here).
pub const NVM_PHY_INIT_LIST: u16 = 0x100;
/// The init sequence the list gives SR/LR modules (port 0).
pub const NVM_SEQ_SRLR: u16 = 0x120;
/// The init sequence for passive DA cables (port 0).
pub const NVM_SEQ_DA: u16 = 0x140;
/// The words the SR/LR init sequence writes to `CORECTL`.
pub const SEQ_SRLR_WORDS: [u16; 3] = [0x1A2B, 0x3C4D, 0x5E6F];
/// The words the DA init sequence writes.
pub const SEQ_DA_WORDS: [u16; 2] = [0x0DA0, 0x0DA1];

/// An Intel 10GBASE-SR/1000BASE-SX dual-rate optic (SFF-8472): what the
/// default 82599 cage holds.
#[must_use]
pub fn sfp_intel_sr() -> [u8; 256] {
    let mut e = [0u8; 256];
    e[0] = 0x03; // SFP
    e[3] = 0x10; // 10GBASE-SR
    e[6] = 0x01; // 1000BASE-SX
    e[12] = 0x67;
    e[0x25] = 0x00; // Intel OUI 00:1b:21
    e[0x26] = 0x1B;
    e[0x27] = 0x21;
    e
}

/// A passive direct-attach copper cable from Tyco.
#[must_use]
pub fn sfp_da_passive() -> [u8; 256] {
    let mut e = [0u8; 256];
    e[0] = 0x03;
    e[8] = 0x04; // passive DA
    e[0x25] = 0x00;
    e[0x26] = 0x40;
    e[0x27] = 0x76;
    e
}

/// A third-party 10GBASE-LR optic (Linux refuses it unless allowed).
#[must_use]
pub fn sfp_third_party_lr() -> [u8; 256] {
    let mut e = [0u8; 256];
    e[0] = 0x03;
    e[3] = 0x20;
    e[0x25] = 0x00;
    e[0x26] = 0x11;
    e[0x27] = 0x22;
    e
}

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id: selects the MAC and medium.
    pub device: u16,
    /// Station address (loaded into `RAR[0]` at reset).
    pub mac: [u8; 6],
    /// `STATUS.LAN_ID`.
    pub lan_id: u8,
    /// A link partner (or cable) is there.
    pub partner: bool,
    /// From an autonegotiation restart to `LINKS.UP`.
    pub link_latency: Duration,
    /// From `CTRL.RST` to its self-clear.
    pub reset_latency: Duration,
    /// The module in the SFP+ cage (`None`: empty cage).
    pub sfp: Option<[u8; 256]>,
    /// The NVM allows any SFP module (`IXGBE_DEVICE_CAPS_ALLOW_ANY_SFP`).
    pub allow_any_sfp: bool,
    /// The NVM says firmware runs the link state machine (82599 LESM).
    pub lesm: bool,
    /// The clause-45 PHY's MDIO address (copper).
    pub phy_addr: u8,
    /// Every transmitted frame is also received on queue 0.
    pub loopback: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device: dev_id::I82599_SFP,
            mac: DEFAULT_MAC,
            lan_id: 0,
            partner: true,
            link_latency: Duration::from_millis(100),
            reset_latency: Duration::from_micros(2),
            sfp: Some(sfp_intel_sr()),
            allow_any_sfp: false,
            lesm: false,
            phy_addr: 0,
            loopback: false,
        }
    }
}

impl ModelConfig {
    /// An X540-T2 port.
    #[must_use]
    pub fn x540() -> Self {
        Self {
            device: dev_id::X540T,
            sfp: None,
            ..Self::default()
        }
    }
    /// An X550-T port.
    #[must_use]
    pub fn x550() -> Self {
        Self {
            device: dev_id::X550T,
            sfp: None,
            ..Self::default()
        }
    }
    /// An 82599 KX4 backplane port.
    #[must_use]
    pub fn kx4() -> Self {
        Self {
            device: dev_id::I82599_KX4,
            sfp: None,
            ..Self::default()
        }
    }
    /// The MAC's row.
    #[must_use]
    pub fn info(&self) -> MacInfo {
        self.board().info()
    }
    fn board(&self) -> quirks::BoardInfo {
        quirks::board_for(hw::PciKey::new(pci_id(self.device))).expect("an ixgbe device id")
    }
}

/// Something the device does wrong, until [`IxgbeModel::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `EERD.DONE` never sets.
    EerdNeverDone,
    /// `MSCA.MDI_COMMAND` never clears.
    MdiNeverDone,
    /// `SWSM.SMBI` reads set: another driver holds it.
    SwsmStuck,
    /// Firmware holds every `SW_FW_SYNC` resource.
    FirmwareHoldsSwFw,
    /// `CTRL.RST` never self-clears.
    ResetStuck,
    /// `STATUS.GIO` never clears (primary requests pending).
    GioStuck,
    /// The SFP module never acknowledges.
    SfpNoAck,
    /// The NVM checksum word is wrong.
    BadChecksum,
    /// Firmware leaves `HICR.EN` clear.
    HostIfDisabled,
    /// Firmware never completes a host interface command.
    HostIfStuck,
    /// The link never comes up.
    LinkNeverUp,
    /// The Tx engine stops writing back (a Tx hang).
    TxHang,
    /// Every received frame carries these `status_error` error bits.
    RxErrors(u32),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum I2cPhase {
    Idle,
    /// Shifting in the device address.
    Addr,
    /// Driving the address ACK.
    AckAddr,
    /// Shifting in the byte offset.
    Offset,
    /// Driving the offset ACK.
    AckOffset,
    /// Shifting a data byte out.
    Read,
    /// Waiting for the master's ACK/NACK.
    ReadAck,
}

/// The SFP module's I2C slave (SFF-8472 0xA0 page).
#[derive(Debug, Clone)]
struct I2cSlave {
    phase: I2cPhase,
    bits: u8,
    shift: u8,
    read: bool,
    pointer: u8,
    out: u8,
    /// `SDA` released by the slave.
    sda: bool,
    scl_line: bool,
    sda_line: bool,
    master_ack: bool,
}

impl I2cSlave {
    fn new() -> Self {
        Self {
            phase: I2cPhase::Idle,
            bits: 0,
            shift: 0,
            read: false,
            pointer: 0,
            out: 0,
            sda: true,
            scl_line: true,
            sda_line: true,
            master_ack: false,
        }
    }

    /// The lines changed: run the slave on the edges.
    fn lines(&mut self, scl: bool, master_sda: bool, eeprom: Option<&[u8; 256]>, nak: bool) {
        let sda = master_sda && self.sda;
        let (pscl, psda) = (self.scl_line, self.sda_line);
        self.scl_line = scl;
        self.sda_line = sda;
        let Some(e) = eeprom else {
            return;
        };
        if scl && pscl && psda && !sda {
            // START (or repeated START)
            self.phase = I2cPhase::Addr;
            self.bits = 0;
            self.shift = 0;
            self.sda = true;
            return;
        }
        if scl && pscl && !psda && sda {
            // STOP
            self.phase = I2cPhase::Idle;
            self.sda = true;
            return;
        }
        if scl && !pscl {
            // rising edge: sample
            match self.phase {
                I2cPhase::Addr | I2cPhase::Offset => {
                    self.shift = (self.shift << 1) | u8::from(sda);
                    self.bits += 1;
                }
                I2cPhase::Read => self.bits += 1,
                I2cPhase::ReadAck => self.master_ack = !sda,
                _ => {}
            }
        } else if !scl && pscl {
            // falling edge: drive
            match self.phase {
                I2cPhase::Addr if self.bits == 8 => {
                    if self.shift & 0xFE == 0xA0 && !nak {
                        self.read = self.shift & 1 != 0;
                        self.sda = false;
                        self.phase = I2cPhase::AckAddr;
                    } else {
                        self.phase = I2cPhase::Idle;
                    }
                }
                I2cPhase::Offset if self.bits == 8 => {
                    self.pointer = self.shift;
                    self.sda = false;
                    self.phase = I2cPhase::AckOffset;
                }
                I2cPhase::AckAddr => {
                    if self.read {
                        self.out = e[usize::from(self.pointer)];
                        self.pointer = self.pointer.wrapping_add(1);
                        self.bits = 0;
                        self.sda = self.out & 0x80 != 0;
                        self.phase = I2cPhase::Read;
                    } else {
                        self.sda = true;
                        self.bits = 0;
                        self.shift = 0;
                        self.phase = I2cPhase::Offset;
                    }
                }
                I2cPhase::AckOffset => {
                    self.sda = true;
                    self.phase = I2cPhase::Idle;
                }
                I2cPhase::Read => {
                    if self.bits < 8 {
                        self.sda = (self.out >> (7 - self.bits)) & 1 != 0;
                    } else {
                        self.sda = true;
                        self.phase = I2cPhase::ReadAck;
                    }
                }
                I2cPhase::ReadAck => {
                    if self.master_ack {
                        self.out = e[usize::from(self.pointer)];
                        self.pointer = self.pointer.wrapping_add(1);
                        self.bits = 0;
                        self.sda = self.out & 0x80 != 0;
                        self.phase = I2cPhase::Read;
                    } else {
                        self.sda = true;
                        self.phase = I2cPhase::Idle;
                    }
                }
                _ => {}
            }
        }
        self.sda_line = master_sda && self.sda;
    }
}

/// The model.
#[derive(Debug)]
pub struct IxgbeModel {
    cfg: ModelConfig,
    info: MacInfo,
    media: MediaType,
    regs: Vec<u32>,
    nvm: Vec<u16>,
    /// Clause-45 PHY registers by `(mmd, reg)`.
    phy: BTreeMap<(u8, u16), u16>,
    phy_latch: BTreeMap<u8, u16>,
    i2c: I2cSlave,
    faults: Vec<Fault>,
    bus: Presence,
    now: Instant,
    reset_done_at: Option<Instant>,
    link_up_at: Option<Instant>,
    link_up: bool,
    hicr_done_at: Option<Instant>,
    /// `EIMS` bits for queue vectors 32..63 (`EIMS_EX(1)`).
    eims_hi: u32,
    contexts: [TxContext; QUEUES],
    first: Vec<Option<TxData>>,
    partial: Vec<Vec<u8>>,
    transmitted: VecDeque<Vec<u8>>,
    counters: BTreeMap<usize, u64>,
    /// `CORECTL` words written since the last [`take_corectl`](Self::take_corectl).
    corectl: Vec<u16>,
    /// Frames offered that the filters or the rings refused.
    pub rx_dropped: u64,
    /// Frames written to Rx descriptors.
    pub rx_delivered: u64,
    /// Tx descriptors written back.
    pub tx_completions: u64,
    /// Frames sent with `TSE` (recorded whole).
    pub tso_frames: u64,
    /// Descriptors the model could not interpret.
    pub bad_descriptors: u64,
    /// Host interface commands answered.
    pub hostif_commands: u64,
}

impl IxgbeModel {
    /// A port as after power-on: NVM auto-read done, link down.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let board = cfg.board();
        let info = board.info();
        let nvm = nvm_image(&cfg, info.checksum);
        let mut m = Self {
            info,
            media: board.media,
            regs: vec![0; BAR0_SIZE / 4],
            nvm,
            phy: BTreeMap::new(),
            phy_latch: BTreeMap::new(),
            i2c: I2cSlave::new(),
            faults: Vec::new(),
            bus: Presence::new(BAR0_SIZE),
            now: Instant::ZERO,
            reset_done_at: None,
            link_up_at: None,
            link_up: false,
            hicr_done_at: None,
            eims_hi: 0,
            contexts: [TxContext::default(); QUEUES],
            first: vec![None; QUEUES],
            partial: vec![Vec::new(); QUEUES],
            transmitted: VecDeque::new(),
            counters: BTreeMap::new(),
            corectl: Vec::new(),
            rx_dropped: 0,
            rx_delivered: 0,
            tx_completions: 0,
            tso_frames: 0,
            bad_descriptors: 0,
            hostif_commands: 0,
            cfg,
        };
        m.power_on_phy();
        m.mac_reset();
        m.restart_link();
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
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn count(&mut self, off: usize, by: u64) {
        *self.counters.entry(off).or_insert(0) += by;
    }

    /// Inject a fault (it stays until [`clear_faults`](Self::clear_faults)).
    pub fn inject(&mut self, f: Fault) {
        if f == Fault::BadChecksum {
            self.nvm[0x3F] ^= 0x5A5A;
        }
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        if self.has(Fault::BadChecksum) {
            self.nvm[0x3F] ^= 0x5A5A;
        }
        self.faults.clear();
    }
    /// The device leaves the bus: reads float high, writes are lost.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Plug a module in (or pull it, `None`): the module-present pin
    /// interrupt fires.
    pub fn set_sfp(&mut self, sfp: Option<[u8; 256]>) {
        self.cfg.sfp = sfp;
        self.i2c = I2cSlave::new();
        let cause = match self.info.mac {
            MacType::I82599 => eicr::GPI_SDP1_8259X,
            _ => eicr::GPI_SDP0_X540,
        };
        self.raise_other(cause);
        if sfp.is_none() {
            self.set_link(false);
        }
    }
    /// Connect or disconnect the partner.
    pub fn set_partner(&mut self, on: bool) {
        self.cfg.partner = on;
        if on {
            self.link_up_at = Some(self.now + self.cfg.link_latency);
        } else {
            self.link_up_at = None;
            self.set_link(false);
        }
    }
    /// Is the link up?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.link_up
    }
    /// A register without read side effects.
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        if stats::is_counter(off) {
            return *self.counters.get(&off).unwrap_or(&0) as u32;
        }
        self.get(off)
    }
    /// Set a register directly, without side effects.
    pub fn set_reg(&mut self, off: usize, v: u32) {
        self.set(off, v);
    }
    /// The NVM image.
    pub fn nvm_mut(&mut self) -> &mut Vec<u16> {
        &mut self.nvm
    }
    /// A clause-45 PHY register.
    #[must_use]
    pub fn phy_reg(&self, mmd: u8, reg: u16) -> u16 {
        *self.phy.get(&(mmd, reg)).unwrap_or(&0)
    }
    /// The words written to `CORECTL` since the last call.
    pub fn take_corectl(&mut self) -> Vec<u16> {
        std::mem::take(&mut self.corectl)
    }
    /// Frames transmitted so far.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<Vec<u8>> {
        &self.transmitted
    }
    /// The oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<Vec<u8>> {
        self.transmitted.pop_front()
    }

    // --- power-on and reset ---

    fn power_on_phy(&mut self) {
        if self.media != MediaType::Copper {
            return;
        }
        let (hi, lo) = match self.info.mac {
            MacType::X540 => (0x0154, 0x0200),
            _ => (0x0154, 0x0221),
        };
        let p = &mut self.phy;
        p.insert((1, 2), hi);
        p.insert((1, 3), lo);
        // PMA speed ability: 10G, 1G, 100M.
        p.insert((1, 4), 0x0001 | 0x0010 | 0x0020);
        p.insert((1, 11), 0x0004 | 0x0020);
        p.insert((7, 32), 0x1000);
        p.insert((7, 0xC400), 0x8000);
        p.insert((7, 16), 0x0100);
    }

    /// `CTRL.RST`: registers to power-on values (the queues, filters and
    /// interrupt state cleared; the NVM loaded again).
    fn mac_reset(&mut self) {
        let rar_hi = |m: [u8; 6]| u32::from(m[4]) | (u32::from(m[5]) << 8);
        self.regs.fill(0);
        let ws_exp = 4; // 1 << (4 + 6) = 1024 words
        let eec = Eec(0)
            .with(Eec::PRES, 1)
            .with(Eec::ARD, 1)
            .with(Eec::SIZE, ws_exp);
        self.set(self.info.regs.eec.offset, eec.0);
        let status = regs::Status(0)
            .with(regs::Status::LAN_ID, u32::from(self.cfg.lan_id))
            .with(regs::Status::GIO, 1);
        self.set(regs::STATUS.offset, status.0);
        let m = self.cfg.mac;
        self.set(
            regs::ral(0).offset,
            u32::from_le_bytes([m[0], m[1], m[2], m[3]]),
        );
        self.set(regs::rah(0).offset, Rah(rar_hi(m)).with(Rah::AV, 1).0);
        self.set(
            regs::HLREG0.offset,
            regs::Hlreg0(0)
                .with(regs::Hlreg0::TXCRCEN, 1)
                .with(regs::Hlreg0::RXCRCSTRP, 1)
                .with(regs::Hlreg0::TXPADEN, 1)
                .0,
        );
        self.set(
            regs::VLNCTRL.offset,
            Vlnctrl(0).with(Vlnctrl::VET, 0x8100).0,
        );
        self.set(regs::MHADD.offset, 1518 << 16);
        self.set(regs::rxpbsize(0).offset, self.info.rx_pb_size_kb << 10);
        // 82599 NVM AUTOC: 10G serial on SFI ports, KX4/KX/KR on backplane.
        let autoc = match self.media {
            MediaType::Backplane | MediaType::Cx4 => Autoc(0)
                .with(Autoc::LMS, Autoc::LMS_KX4_KX_KR)
                .with(Autoc::KX4_SUPP, 1)
                .with(Autoc::KX_SUPP, 1)
                .with(Autoc::PMA_PMD_10G, 1)
                .with(Autoc::PMA_PMD_1G, 1),
            _ => Autoc(0).with(Autoc::LMS, Autoc::LMS_10G_SERIAL),
        };
        self.set(regs::AUTOC.offset, autoc.0);
        self.set(regs::AUTOC2.offset, regs::autoc2::PMA_PMD_10G_SFI);
        if self.info.nvm == quirks::NvmAccess::HostIf && !self.has(Fault::HostIfDisabled) {
            self.set(regs::HICR.offset, Hicr(0).with(Hicr::EN, 1).0);
        }
        self.eims_hi = 0;
        self.i2c = I2cSlave::new();
        self.set_i2cctl_reset();
        self.update_links();
    }

    fn set_i2cctl_reset(&mut self) {
        let l = self.info.i2c;
        // Lines released: clock and data out high.
        self.set(
            l.reg.offset,
            l.clk_out | l.data_out | l.data_oe_n | l.clk_oe_n,
        );
    }

    // --- link ---

    fn link_capable(&self) -> bool {
        self.cfg.partner
            && !self.has(Fault::LinkNeverUp)
            && (self.media != MediaType::Fiber || self.cfg.sfp.is_some())
    }

    fn restart_link(&mut self) {
        self.set_link(false);
        self.link_up_at = self
            .link_capable()
            .then(|| self.now + self.cfg.link_latency);
    }

    fn set_link(&mut self, up: bool) {
        if up != self.link_up {
            self.link_up = up;
            self.raise_other(eicr::LSC);
        }
        self.update_links();
    }

    /// The speed the link runs at: from `AUTOC` (82599) or the PHY's
    /// advertisement (copper), against a partner that can do everything.
    #[allow(clippy::single_match_else)]
    fn link_speed(&self) -> (u32, bool) {
        match self.media {
            MediaType::Copper => {
                let adv10 = self.phy_reg(7, 32) & 0x1000 != 0;
                let prov = self.phy_reg(7, 0xC400);
                let x550 = self.info.mac == MacType::X550;
                if adv10 {
                    (3, false)
                } else if x550 && prov & 0x0800 != 0 {
                    (1, true) // 5G
                } else if x550 && prov & 0x0400 != 0 {
                    (3, true) // 2.5G
                } else if prov & 0x8000 != 0 {
                    (2, false)
                } else {
                    (1, false)
                }
            }
            _ => {
                let a = Autoc(self.get(regs::AUTOC.offset));
                match a.get(Autoc::LMS) {
                    Autoc::LMS_1G_LINK_NO_AN | Autoc::LMS_1G_AN => (2, false),
                    Autoc::LMS_KX4_KX_KR
                    | Autoc::LMS_KX4_KX_KR_1G_AN
                    | Autoc::LMS_KX4_KX_KR_SGMII => {
                        if a.is_set(Autoc::KX4_SUPP) || a.is_set(Autoc::KR_SUPP) {
                            (3, false)
                        } else {
                            (2, false)
                        }
                    }
                    _ => (3, false),
                }
            }
        }
    }

    fn update_links(&mut self) {
        let mut l = Links(0);
        if self.link_up {
            let (speed, non_std) = self.link_speed();
            l = l
                .with(Links::UP, 1)
                .with(Links::SPEED_82599, speed)
                .with(Links::SPEED_NON_STD, u32::from(non_std));
            let a = Autoc(self.get(regs::AUTOC.offset));
            if ixgbe::link::lms_is_kx(a) {
                l = l.with(Links::KX_AN_COMP, 1);
            }
        }
        self.set(regs::LINKS.offset, l.0);
    }

    // --- interrupts ---

    fn msix(&self) -> bool {
        Gpie(self.get(regs::GPIE.offset)).is_set(Gpie::MSIX_MODE)
    }

    fn raise_other(&mut self, cause: u32) {
        let v = self.get(regs::EICR.offset) | cause;
        self.set(regs::EICR.offset, v);
    }

    fn queue_vector(&self, q: usize, tx: bool) -> Option<u8> {
        let (word, shift) = {
            let e = ixgbe::irq::ivar_entry(
                q as u8,
                if tx {
                    ixgbe::irq::Direction::Tx
                } else {
                    ixgbe::irq::Direction::Rx
                },
            );
            (self.get(e.reg.offset), e.shift)
        };
        ixgbe::irq::ivar_vector(word, shift)
    }

    fn other_vector(&self) -> Option<u8> {
        ixgbe::irq::ivar_vector(self.get(regs::IVAR_MISC.offset), 8)
    }

    fn raise_queue(&mut self, q: usize, tx: bool) {
        if let Some(v) = self.queue_vector(q, tx)
            && v < 16
        {
            self.raise_other(1 << v);
        }
    }

    // --- NVM, semaphores, host interface ---

    fn eerd_write(&mut self, v: u32) {
        let e = regs::Eerd(v);
        if !e.is_set(regs::Eerd::START) {
            self.set(regs::EERD.offset, v);
            return;
        }
        let addr = e.get(regs::Eerd::ADDR) as usize;
        let data = *self.nvm.get(addr).unwrap_or(&0xFFFF);
        let mut out = regs::Eerd(0)
            .with(regs::Eerd::ADDR, addr as u32)
            .with(regs::Eerd::DATA, u32::from(data));
        if !self.has(Fault::EerdNeverDone) {
            out = out.with(regs::Eerd::DONE, 1);
        }
        self.set(regs::EERD.offset, out.0);
    }

    fn hostif_command(&mut self) {
        let block: [u32; hostif::READ_SHADOW_RAM_DWORDS] =
            std::array::from_fn(|i| self.get(regs::flex_mng(i).offset));
        let mut hicr = Hicr(self.get(regs::HICR.offset)).without(Hicr::C);
        if let Some((off, words)) = hostif::decode_read_shadow_ram(block) {
            for i in 0..usize::from(words) {
                let w = *self.nvm.get(usize::from(off) + i).unwrap_or(&0xFFFF);
                let (dw, high) = hostif::data_position(i);
                let reg = regs::flex_mng(dw).offset;
                let cur = self.get(reg);
                let v = if high {
                    (cur & 0xFFFF) | (u32::from(w) << 16)
                } else {
                    (cur & 0xFFFF_0000) | u32::from(w)
                };
                self.set(reg, v);
            }
            hicr = hicr.with(Hicr::SV, 1);
        } else {
            hicr = hicr.without(Hicr::SV);
        }
        self.hostif_commands += 1;
        self.set(regs::HICR.offset, hicr.0);
    }

    // --- MDIO ---

    fn msca_write(&mut self, v: u32) {
        let c = Msca(v);
        if !c.is_set(Msca::MDI_COMMAND) {
            self.set(regs::MSCA.offset, v);
            return;
        }
        let present = self.media == MediaType::Copper
            && c.get(Msca::PHY_ADDR) == u32::from(self.cfg.phy_addr);
        let dev = c.get(Msca::DEV_TYPE) as u8;
        let reg = c.get(Msca::NP_ADDR) as u16;
        match c.get(Msca::OP_CODE) {
            Msca::OP_ADDR_CYCLE => {
                self.phy_latch.insert(dev, reg);
            }
            Msca::OP_READ => {
                let r = *self.phy_latch.get(&dev).unwrap_or(&reg);
                let data = if present {
                    *self.phy.get(&(dev, r)).unwrap_or(&0)
                } else {
                    0xFFFF
                };
                let lo = self.get(regs::MSRWD.offset) & 0xFFFF;
                self.set(regs::MSRWD.offset, lo | (u32::from(data) << 16));
            }
            Msca::OP_WRITE => {
                let r = *self.phy_latch.get(&dev).unwrap_or(&reg);
                if present {
                    let data = self.get(regs::MSRWD.offset) as u16;
                    if (dev, r) == (7, 0) && data & 0x0200 != 0 {
                        // AN restart: self-clearing.
                        self.phy.insert((7, 0), data & !0x0200);
                        self.restart_link();
                    } else {
                        self.phy.insert((dev, r), data);
                    }
                }
            }
            _ => {}
        }
        let done = if self.has(Fault::MdiNeverDone) {
            c
        } else {
            c.without(Msca::MDI_COMMAND)
        };
        self.set(regs::MSCA.offset, done.0);
    }

    // --- I2C ---

    fn i2cctl_write(&mut self, v: u32) {
        let l: I2cLayout = self.info.i2c;
        let scl = if l.clk_oe_n != 0 {
            v & l.clk_oe_n != 0 || v & l.clk_out != 0
        } else {
            v & l.clk_out != 0
        };
        let master_sda = if l.data_oe_n != 0 {
            v & l.data_oe_n != 0 || v & l.data_out != 0
        } else {
            v & l.data_out != 0
        };
        let nak = self.has(Fault::SfpNoAck);
        let eeprom = self.cfg.sfp;
        self.i2c.lines(scl, master_sda, eeprom.as_ref(), nak);
        let outs = l.clk_out | l.data_out | l.data_oe_n | l.clk_oe_n | l.bb_en;
        let mut r = v & outs;
        if self.i2c.scl_line {
            r |= l.clk_in;
        }
        if self.i2c.sda_line {
            r |= l.data_in;
        }
        self.set(l.reg.offset, r);
    }

    // --- register access ---

    fn tx_queue_of(off: usize, base: usize) -> Option<usize> {
        (off >= base && off < base + QUEUES * 0x40 && (off - base).is_multiple_of(0x40))
            .then(|| (off - base) / 0x40)
    }

    fn rx_queue_of(off: usize, lo: usize, hi: usize) -> Option<usize> {
        if off >= lo && off < lo + 64 * 0x40 && (off - lo).is_multiple_of(0x40) {
            Some((off - lo) / 0x40)
        } else if off >= hi && off < hi + 64 * 0x40 && (off - hi).is_multiple_of(0x40) {
            Some(64 + (off - hi) / 0x40)
        } else {
            None
        }
    }

    #[allow(clippy::many_single_char_names)]
    fn write_reg(&mut self, bus: &mut Bus, off: usize, v: u32) {
        let r = self.info.regs;
        match off {
            o if o == regs::CTRL.offset => {
                let c = Ctrl(v);
                if c.0 & Ctrl::RST_MASK != 0 {
                    self.mac_reset();
                    // LNK_RST resets the link too; RST leaves it up.
                    if c.is_set(Ctrl::LNK_RST) || !self.link_up {
                        self.restart_link();
                    }
                    self.set(off, c.0 & Ctrl::RST_MASK);
                    self.reset_done_at =
                        (!self.has(Fault::ResetStuck)).then(|| self.now + self.cfg.reset_latency);
                    return;
                }
                let s = regs::Status(self.get(regs::STATUS.offset));
                let gio = !c.is_set(Ctrl::GIO_DIS) || self.has(Fault::GioStuck);
                self.set(
                    regs::STATUS.offset,
                    s.with(regs::Status::GIO, u32::from(gio)).0,
                );
                self.set(off, v);
            }
            o if o == r.eec.offset => {
                let cur = Eec(self.get(off));
                self.set(off, cur.with(Eec::REQ, Eec(v).get(Eec::REQ)).0);
            }
            o if o == regs::EERD.offset => self.eerd_write(v),
            o if o == r.swsm.offset => {
                // SMBI: written 0 releases it; set by reading.
                let cur = Swsm(self.get(off));
                let s = Swsm(v);
                let smbi = if s.is_set(Swsm::SMBI) {
                    cur.get(Swsm::SMBI)
                } else {
                    0
                };
                self.set(off, s.with(Swsm::SMBI, smbi).0);
            }
            o if o == r.swfw_sync.offset => {
                // REGSMP (X540+) behaves like SMBI.
                let cur = self.get(off);
                let regsmp = if v & ixgbe::sem::gssr::REGSMP != 0 {
                    cur & ixgbe::sem::gssr::REGSMP
                } else {
                    0
                };
                self.set(off, (v & !ixgbe::sem::gssr::REGSMP) | regsmp);
            }
            o if o == regs::HICR.offset => {
                let h = Hicr(v);
                let cur = Hicr(self.get(off));
                if h.is_set(Hicr::C) && cur.is_set(Hicr::EN) {
                    self.set(off, cur.with(Hicr::C, 1).without(Hicr::SV).0);
                    if !self.has(Fault::HostIfStuck) {
                        self.hicr_done_at = Some(self.now + Duration::from_micros(200));
                    }
                }
            }
            o if o == regs::FWSTS.offset => {
                let cur = self.get(off);
                self.set(off, cur & !(v & regs::FWSTS_FWRI));
            }
            o if o == regs::MSCA.offset => self.msca_write(v),
            o if o == self.info.i2c.reg.offset => self.i2cctl_write(v),
            o if o == regs::CORECTL.offset => self.corectl.push(v as u16),
            o if o == regs::AUTOC.offset => {
                let a = Autoc(v);
                self.set(off, a.without(Autoc::AN_RESTART).0);
                if a.is_set(Autoc::AN_RESTART) {
                    // the autonegotiation state machine leaves state 0
                    self.set(regs::ANLP1.offset, 0x0001_0000);
                    self.restart_link();
                }
            }
            o if o == regs::EICR.offset => {
                let cur = self.get(off);
                self.set(off, cur & !v);
            }
            o if o == regs::EICS.offset => self.raise_other(v),
            o if o == regs::EIMS.offset => {
                let cur = self.get(off);
                self.set(off, cur | v);
            }
            o if o == regs::EIMC.offset => {
                let cur = self.get(regs::EIMS.offset);
                self.set(regs::EIMS.offset, cur & !v);
            }
            o if o == regs::eims_ex(0).offset => {
                let cur = self.get(regs::EIMS.offset);
                self.set(regs::EIMS.offset, cur | (v & eicr::RTX_QUEUE));
            }
            o if o == regs::eims_ex(1).offset => self.eims_hi |= v,
            o if o == regs::eimc_ex(0).offset => {
                let cur = self.get(regs::EIMS.offset);
                self.set(regs::EIMS.offset, cur & !(v & eicr::RTX_QUEUE));
            }
            o if o == regs::eimc_ex(1).offset => self.eims_hi &= !v,
            o if o == regs::DMATXCTL.offset || o == regs::RXCTRL.offset => {
                self.set(off, v);
                self.process_all_tx(bus);
            }
            o if o == regs::SECRXCTRL.offset => {
                self.set(off, v);
                self.set(
                    regs::SECRXSTAT.offset,
                    if v & regs::val::SECRXCTRL_RX_DIS != 0 {
                        regs::val::SECRXSTAT_SECRX_RDY
                    } else {
                        0
                    },
                );
            }
            o if stats::is_counter(o) => {}
            o => {
                if let Some(q) = Self::tx_queue_of(o, 0x06028) {
                    // TXDCTL: SWFLSH self-clears; ENABLE reads back.
                    self.set(off, Txdctl(v).without(Txdctl::SWFLSH).0);
                    self.process_tx(bus, q);
                } else if let Some(q) = Self::tx_queue_of(o, 0x06018) {
                    self.set(off, v);
                    self.process_tx(bus, q);
                } else if Self::rx_queue_of(o, 0x01028, 0x0D028).is_some() {
                    self.set(off, Rxdctl(v).without(Rxdctl::SWFLSH).0);
                } else {
                    self.set(off, v);
                }
            }
        }
    }

    fn read_reg(&mut self, off: usize) -> u32 {
        let r = self.info.regs;
        match off {
            o if o == regs::EICR.offset => {
                let v = self.get(off);
                self.set(off, 0);
                if !self.msix() {
                    // EIAM: the causes read auto-mask.
                    let eiam = self.get(regs::EIAM.offset);
                    let ims = self.get(regs::EIMS.offset);
                    self.set(regs::EIMS.offset, ims & !(eiam & v));
                }
                v
            }
            o if o == regs::EICS.offset => self.get(regs::EICR.offset),
            o if o == r.swsm.offset => {
                let s = Swsm(self.get(off));
                if self.has(Fault::SwsmStuck) {
                    return s.with(Swsm::SMBI, 1).0;
                }
                if !s.is_set(Swsm::SMBI) {
                    self.set(off, s.with(Swsm::SMBI, 1).0);
                }
                s.0
            }
            o if o == r.swfw_sync.offset => {
                let v = self.get(off);
                let fw = if self.has(Fault::FirmwareHoldsSwFw) {
                    match self.info.sem {
                        SemKind::Gssr => 0x3E0,
                        SemKind::X540 => 0x1E0,
                    }
                } else {
                    0
                };
                if self.info.sem == SemKind::X540 && v & ixgbe::sem::gssr::REGSMP == 0 {
                    self.set(off, v | ixgbe::sem::gssr::REGSMP);
                }
                v | fw
            }
            stats::GORCL | stats::GOTCL | stats::TORL => {
                *self.counters.get(&off).unwrap_or(&0) as u32
            }
            stats::GORCH | stats::GOTCH | stats::TORH => {
                let lo = off - 4;
                (self.counters.remove(&lo).unwrap_or(0) >> 32) as u32
            }
            o if stats::is_counter(o) => self.counters.remove(&o).unwrap_or(0) as u32,
            _ => self.get(off),
        }
    }

    fn advance(&mut self, now: Instant) {
        self.now = now.max(self.now);
        if let Some(t) = self.reset_done_at
            && self.now >= t
        {
            self.reset_done_at = None;
            let c = Ctrl(self.get(regs::CTRL.offset));
            self.set(regs::CTRL.offset, c.0 & !Ctrl::RST_MASK);
        }
        if let Some(t) = self.link_up_at
            && self.now >= t
        {
            self.link_up_at = None;
            if self.link_capable() {
                self.set_link(true);
            }
        }
        if let Some(t) = self.hicr_done_at
            && self.now >= t
        {
            self.hicr_done_at = None;
            self.hostif_command();
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        [self.reset_done_at, self.link_up_at, self.hicr_done_at]
            .into_iter()
            .flatten()
            .min()
    }

    // --- transmit ---

    fn process_all_tx(&mut self, bus: &mut Bus) {
        for q in 0..QUEUES {
            if self.get(regs::tdt(q).offset) != self.get(regs::tdh(q).offset) {
                self.process_tx(bus, q);
            }
        }
    }

    /// Walk queue `q` from `TDH` to `TDT` (82599 datasheet §7.2).
    fn process_tx(&mut self, bus: &mut Bus, q: usize) {
        if self.get(regs::DMATXCTL.offset) & regs::val::DMATXCTL_TE == 0
            || !Txdctl(self.get(regs::txdctl(q).offset)).is_set(Txdctl::ENABLE)
            || self.has(Fault::TxHang)
        {
            return;
        }
        let count = self.get(regs::tdlen(q).offset) as usize / DESC_SIZE;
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
                    if self.partial[q].is_empty() {
                        // the first descriptor's POPTS and command rule the frame
                        self.first[q] = Some(x);
                    }
                    let mut buf = vec![0u8; usize::from(x.len)];
                    bus.read(BusAddr(x.addr), &mut buf);
                    self.partial[q].extend_from_slice(&buf);
                    if x.cmd.is_set(TxCmd::EOP) {
                        let frame = std::mem::take(&mut self.partial[q]);
                        self.emit(bus, q, frame);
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
            self.raise_queue(q, true);
        }
    }

    /// A frame leaves: checksum offloads, VLAN insertion, counters,
    /// loopback.
    fn emit(&mut self, bus: &mut Bus, q: usize, mut frame: Vec<u8>) {
        let ctx = self.contexts[q];
        let first = self.first[q].take().unwrap_or_default();
        let popts = first.popts;
        let cmd = first.cmd;
        if cmd.is_set(TxCmd::TSE) {
            self.tso_frames += 1;
        } else {
            let mac = usize::from(ctx.maclen);
            let ipl = usize::from(ctx.iplen);
            if popts & POPTS_IXSM != 0 && frame.len() >= mac + ipl.max(20) {
                frame[mac + 10] = 0;
                frame[mac + 11] = 0;
                let s = !ones_sum(&frame[mac..mac + ipl.max(20)], 0);
                frame[mac + 10..mac + 12].copy_from_slice(&s.to_be_bytes());
            }
            if popts & POPTS_TXSM != 0 {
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
        if cmd.is_set(TxCmd::VLE) && frame.len() >= 12 {
            let vet = Vlnctrl(self.get(regs::VLNCTRL.offset)).get(Vlnctrl::VET) as u16;
            let mut tag = vet.to_be_bytes().to_vec();
            tag.extend_from_slice(&ctx.vlan.to_be_bytes());
            frame.splice(12..12, tag);
        }
        self.count(stats::GPTC, 1);
        self.count(stats::TPT, 1);
        self.count(stats::GOTCL, frame.len() as u64 + 4);
        if q < 16 {
            self.count(stats::qptc(q), 1);
            self.count(stats::qbtc_l(q), frame.len() as u64);
        }
        let lpbk = regs::Hlreg0(self.get(regs::HLREG0.offset)).is_set(regs::Hlreg0::LPBK);
        if self.cfg.loopback || lpbk {
            self.inject_frame(bus, &frame);
        }
        self.transmitted.push_back(frame);
    }

    // --- receive ---

    /// Receive `frame` from the wire: filter, pick the queue (RSS), strip
    /// the tag, DMA into the posted buffers, write back. Returns whether
    /// it was delivered.
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        if !self.link_up && !self.cfg.loopback {
            self.rx_dropped += 1;
            return false;
        }
        let rxctrl = Rxctrl(self.get(regs::RXCTRL.offset));
        let fctrl = Fctrl(self.get(regs::FCTRL.offset));
        if !rxctrl.is_set(Rxctrl::RXEN) || !self.accepts(frame, fctrl) {
            self.rx_dropped += 1;
            return false;
        }
        let max = (self.get(regs::MHADD.offset) >> 16) as usize;
        if frame.len() + 4 > max {
            self.rx_dropped += 1;
            self.count(stats::ROC, 1);
            return false;
        }
        let vln = Vlnctrl(self.get(regs::VLNCTRL.offset));
        let vet = vln.get(Vlnctrl::VET) as u16;
        let tagged = frame.len() >= 18 && u16::from_be_bytes([frame[12], frame[13]]) == vet;
        let tci = tagged.then(|| u16::from_be_bytes([frame[14], frame[15]]));
        if let Some(t) = tci
            && vln.is_set(Vlnctrl::VFE)
        {
            let vid = usize::from(t & 0xFFF);
            if self.get(regs::vfta(vid >> 5).offset) & (1 << (vid & 31)) == 0 {
                self.rx_dropped += 1;
                return false;
            }
        }
        let untagged: Vec<u8> = if tagged {
            let mut d = frame.to_vec();
            d.drain(12..16);
            d
        } else {
            frame.to_vec()
        };
        let (rss_type, hash) = self.rss(&untagged);
        let q = if rss_type != 0 {
            let entries = self.info.reta_entries;
            let words: Vec<u32> = (0..entries / 4)
                .map(|w| self.get(ixgbe::rss::table_reg(w).offset))
                .collect();
            usize::from(ixgbe::rss::queue_for_hash(&words, entries, hash))
        } else {
            0
        };
        let rxdctl = Rxdctl(self.get(regs::rxdctl(q).offset));
        let count = self.get(regs::rdlen(q).offset) as usize / DESC_SIZE;
        if !rxdctl.is_set(Rxdctl::ENABLE) || count == 0 {
            self.rx_dropped += 1;
            self.count(stats::mpc(0), 1);
            return false;
        }
        let (data, vlan) = if tagged && rxdctl.is_set(Rxdctl::VME) {
            (untagged.clone(), tci)
        } else {
            (frame.to_vec(), None)
        };
        let (ptype, csum) = rx_checksum(&untagged);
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
            self.count(stats::mpc(0), 1);
            if q < 16 {
                self.count(stats::qprdc(q), 1);
            }
            return false;
        }
        let errors = self
            .faults
            .iter()
            .find_map(|f| match f {
                Fault::RxErrors(e) => Some(*e),
                _ => None,
            })
            .unwrap_or(0);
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
            let pcsd = self.get(regs::RXCSUM.offset) & regs::val::RXCSUM_PCSD != 0;
            let wb = RxWriteback {
                pkt_info: ptype | rss_type,
                hdr_info: 0,
                rss: if pcsd { hash } else { 0 },
                status_error: intel_eth::desc::rx::RxStatErr(se.0),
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
        self.count(stats::GPRC, 1);
        self.count(stats::TPR, 1);
        self.count(stats::GORCL, frame.len() as u64 + 4);
        if q < 16 {
            self.count(stats::qprc(q), 1);
            self.count(stats::qbrc_l(q), frame.len() as u64);
        }
        if frame[..6] == [0xff; 6] {
            self.count(stats::BPRC, 1);
        } else if frame[0] & 1 != 0 {
            self.count(stats::MPRC, 1);
        }
        self.raise_queue(q, false);
        true
    }

    /// The RSS type and hash for an untagged frame (82599 datasheet
    /// §7.1.2.8): IPv4, with TCP when `MRQC` asks for it.
    fn rss(&self, data: &[u8]) -> (u16, u32) {
        let mrqc = self.get(regs::MRQC.offset);
        if mrqc & ixgbe::rss::mrqc::RSSEN == 0
            || data.len() < 34
            || u16::from_be_bytes([data[12], data[13]]) != 0x0800
        {
            return (0, 0);
        }
        let key: Vec<u8> = (0..10)
            .flat_map(|i| self.get(regs::rssrk(i).offset).to_le_bytes())
            .collect();
        let ip = &data[14..];
        let ihl = usize::from(ip[0] & 0xF) * 4;
        let mut input = ip[12..20].to_vec();
        if ip[9] == 6 && mrqc & ixgbe::rss::mrqc::RSS_FIELD_IPV4_TCP != 0 && ip.len() >= ihl + 4 {
            input.extend_from_slice(&ip[ihl..ihl + 4]);
            return (1, eth::rss::toeplitz(&key, &input));
        }
        if mrqc & ixgbe::rss::mrqc::RSS_FIELD_IPV4 != 0 {
            return (2, eth::rss::toeplitz(&key, &input));
        }
        (0, 0)
    }

    /// `FCTRL`/RAR/MTA filtering (82599 datasheet §7.1.1).
    fn accepts(&self, frame: &[u8], fctrl: Fctrl) -> bool {
        if frame.len() < 14 {
            return false;
        }
        let dst: [u8; 6] = frame[..6].try_into().unwrap_or([0; 6]);
        if dst == [0xff; 6] {
            return fctrl.is_set(Fctrl::BAM) || fctrl.is_set(Fctrl::MPE);
        }
        if dst[0] & 1 != 0 {
            if fctrl.is_set(Fctrl::MPE) {
                return true;
            }
            let mcst = self.get(regs::MCSTCTRL.offset);
            if mcst & regs::val::MCSTCTRL_MFE == 0 {
                return false;
            }
            let (reg, bit) = mta_position(mc_hash(&dst, mcst & 3, 128), 128);
            return self.get(regs::mta(reg).offset) & bit != 0;
        }
        if fctrl.is_set(Fctrl::UPE) {
            return true;
        }
        (0..self.info.rar_entries).any(|i| {
            let hi = Rah(self.get(regs::rah(i).offset));
            hi.is_set(Rah::AV)
                && intel_eth::nvm::mac_from_rar(self.get(regs::ral(i).offset), hi.0) == dst
        })
    }
}

/// Packet type and checksum status for an untagged frame (82599 datasheet
/// §7.1.11): IPv4 header checksum, TCP/UDP checksum.
fn rx_checksum(data: &[u8]) -> (u16, u32) {
    if data.len() < 34 || u16::from_be_bytes([data[12], data[13]]) != 0x0800 {
        return (0, 0);
    }
    let ip = &data[14..];
    let ihl = usize::from(ip[0] & 0xF) * 4;
    if ip[0] >> 4 != 4 || ihl < 20 || ip.len() < ihl {
        return (0, 0);
    }
    let mut ptype = pkt_type::IPV4;
    let mut st = RxStatErr(0).with(RxStatErr::IPCS, 1).0;
    if ones_sum(&ip[..ihl], 0) != 0xFFFF {
        st |= RxStatErr(0).with(RxStatErr::IPE, 1).0;
    }
    let total = usize::from(u16::from_be_bytes([ip[2], ip[3]])).min(ip.len());
    let frag = u16::from_be_bytes([ip[6], ip[7]]) & 0x3FFF != 0;
    if frag || total < ihl {
        return (ptype, st);
    }
    let l4 = &ip[ihl..total];
    let ok = match ip[9] {
        6 if l4.len() >= 20 => {
            ptype |= pkt_type::TCP;
            l4_sum(ip, l4) == 0xFFFF
        }
        17 if l4.len() >= 8 => {
            ptype |= pkt_type::UDP;
            l4_sum(ip, l4) == 0xFFFF
        }
        _ => return (ptype, st),
    };
    st |= RxStatErr(0).with(RxStatErr::L4CS, 1).0;
    if ip[9] == 17 {
        st |= RxStatErr(0).with(RxStatErr::UDPCS, 1).0;
    }
    if !ok {
        st |= RxStatErr(0).with(RxStatErr::TCPE, 1).0;
    }
    (ptype, st)
}

/// TCP/UDP checksum over the IPv4 pseudo-header and `l4`, not inverted.
fn l4_sum(ip: &[u8], l4: &[u8]) -> u16 {
    let mut pseudo = [0u8; 12];
    pseudo[..8].copy_from_slice(&ip[12..20]);
    pseudo[9] = ip[9];
    pseudo[10..12].copy_from_slice(&(l4.len() as u16).to_be_bytes());
    ones_sum(l4, u32::from(ones_sum(&pseudo, 0)))
}

/// An NVM image for `cfg` with a checksum valid for `kind`, computed
/// here from the datasheets' rules (not with the driver's walk): the
/// header words, one pointer section at `0x60`, the PHY init list with
/// SR/LR and DA sequences, the device capabilities, and (optionally) the
/// firmware module with LESM enabled.
#[must_use]
pub fn nvm_image(cfg: &ModelConfig, kind: quirks::ChecksumKind) -> Vec<u16> {
    let mut w = vec![0xFFFFu16; 1024];
    for x in &mut w[..0x42] {
        *x = 0;
    }
    for (i, x) in w.iter_mut().enumerate().take(0x40).skip(0x10) {
        *x = (i as u16).wrapping_mul(0x0101);
    }
    // pointer 0x03 (PCIe analog) → a 4-word section at 0x60
    w[0x03] = 0x60;
    w[0x60] = 4;
    for i in 0..4 {
        w[0x61 + i] = 0x1111 * (i as u16 + 1);
    }
    w[0x2B] = NVM_PHY_INIT_LIST;
    w[0x2C] = u16::from(cfg.allow_any_sfp);
    let l = usize::from(NVM_PHY_INIT_LIST);
    w[l] = 0;
    let lan = u16::from(cfg.lan_id & 1);
    // (sfp type, data offset) pairs, then the end marker
    w[l + 1] = 5 + lan;
    w[l + 2] = NVM_SEQ_SRLR;
    w[l + 3] = 3 + lan;
    w[l + 4] = NVM_SEQ_DA;
    w[l + 5] = 0xFFFF;
    let s = usize::from(NVM_SEQ_SRLR);
    w[s] = 0;
    w[s + 1..s + 1 + SEQ_SRLR_WORDS.len()].copy_from_slice(&SEQ_SRLR_WORDS);
    w[s + 1 + SEQ_SRLR_WORDS.len()] = 0xFFFF;
    let d = usize::from(NVM_SEQ_DA);
    w[d] = 0;
    w[d + 1..d + 1 + SEQ_DA_WORDS.len()].copy_from_slice(&SEQ_DA_WORDS);
    w[d + 1 + SEQ_DA_WORDS.len()] = 0xFFFF;
    if cfg.lesm {
        w[0x0F] = 0x180;
        w[0x182] = 0x190;
        w[0x191] = 0x8000;
    }
    // The checksum: header words (0x00..0x3F; X550 0x00..=0x41 but
    // 0x3F), then the section pointer 0x03's words (length first).
    let mut sum = 0u16;
    let header = if kind == quirks::ChecksumKind::X550 {
        0x42
    } else {
        0x3F
    };
    for (i, x) in w.iter().enumerate().take(header) {
        if i != 0x3F {
            sum = sum.wrapping_add(*x);
        }
    }
    for i in 0..4 {
        sum = sum.wrapping_add(w[0x61 + i]);
    }
    w[0x3F] = 0xBABA_u16.wrapping_sub(sum);
    w
}

/// Configuration space of the model's function: the id, class Ethernet,
/// MSI-X (64 vectors in BAR3) and a PCI Express capability.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(pci_id(cfg.device))
        .with_revision(1)
        .with_class(0x02_0000)
        .with_subsystem(PciId::new(quirks::VENDOR_INTEL, 0x0003));
    c.add_capability(0x01, 8, &[0x03, 0x00]);
    let mut msix = Vec::new();
    msix.extend_from_slice(&63u16.to_le_bytes());
    msix.extend_from_slice(&3u32.to_le_bytes());
    msix.extend_from_slice(&(0x2000u32 | 3).to_le_bytes());
    c.add_capability(0x11, 12, &msix);
    c.add_capability(0x10, 0x3C, &0x0002u16.to_le_bytes());
    c
}

impl DwordRegs for IxgbeModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.read_reg(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_reg(cx, offset, value);
    }
}

impl Device for IxgbeModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        self.advance(cx.now());
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        self.advance(cx.now());
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx.now());
        self.process_all_tx(cx);
        self.next_wake()
    }

    /// The legacy/MSI line: any enabled cause.
    fn irq_asserted(&self) -> bool {
        self.bus.is_present() && self.get(regs::EICR.offset) & self.get(regs::EIMS.offset) != 0
    }

    /// In MSI-X mode each enabled queue bit of `EICR` is its vector and
    /// the other causes go to `IVAR_MISC`'s vector; otherwise vector 0.
    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.bus.is_present() {
            return Vec::new();
        }
        let pending = self.get(regs::EICR.offset) & self.get(regs::EIMS.offset);
        if !self.msix() {
            return if pending != 0 { vec![0] } else { Vec::new() };
        }
        let mut v: Vec<u16> = (0..16u16).filter(|b| pending & (1 << b) != 0).collect();
        if pending & !eicr::RTX_QUEUE != 0
            && let Some(o) = self.other_vector()
        {
            v.push(u16::from(o));
        }
        v.sort_unstable();
        v.dedup();
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ixgbe::nvm::checksum_of_image;

    #[test]
    fn nvm_images_check_out_under_the_drivers_walk() {
        for cfg in [
            ModelConfig::default(),
            ModelConfig::x540(),
            ModelConfig::x550(),
        ] {
            let kind = cfg.info().checksum;
            let w = nvm_image(&cfg, kind);
            let (c, s) = checksum_of_image(kind, &w).unwrap();
            assert_eq!(c, s, "{kind:?}");
        }
    }

    #[test]
    fn i2c_slave_answers_a_byte_read() {
        // Drive the slave directly: start, 0xA0, offset 3, start, 0xA1,
        // one byte, NACK, stop.
        let e = sfp_intel_sr();
        let mut s = I2cSlave::new();
        let mut line = |s: &mut I2cSlave, scl, sda| s.lines(scl, sda, Some(&e), false);
        let start = |s: &mut I2cSlave, line: &mut dyn FnMut(&mut I2cSlave, bool, bool)| {
            line(s, false, true);
            line(s, true, true);
            line(s, true, false);
            line(s, false, false);
        };
        let send = |s: &mut I2cSlave, line: &mut dyn FnMut(&mut I2cSlave, bool, bool), b: u8| {
            for i in (0..8).rev() {
                let bit = (b >> i) & 1 != 0;
                line(s, false, bit);
                line(s, true, bit);
                line(s, false, bit);
            }
            line(s, false, true);
            line(s, true, true);
            let ack = !s.sda_line;
            line(s, false, true);
            ack
        };
        start(&mut s, &mut line);
        assert!(send(&mut s, &mut line, 0xA0));
        assert!(send(&mut s, &mut line, 0x03));
        start(&mut s, &mut line);
        assert!(send(&mut s, &mut line, 0xA1));
        let mut b = 0u8;
        for _ in 0..8 {
            line(&mut s, false, true);
            line(&mut s, true, true);
            b = (b << 1) | u8::from(s.sda_line);
            line(&mut s, false, true);
        }
        assert_eq!(b, 0x10);
    }
}
