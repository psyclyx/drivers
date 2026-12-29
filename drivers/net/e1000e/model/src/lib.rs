//! # halos-e1000e-model
//!
//! A software Intel 82574L (`8086:10d3`) implementing [`sim::Device`],
//! derived from the 82574L datasheet (and, where the datasheet is silent on
//! timing, from what QEMU's `e1000e` does), for exercising `halos-e1000e`
//! against something that behaves like silicon:
//!
//! * a register file with the right side effects: `CTRL.RST` (full reset,
//!   `EECD.AUTO_RD` after a delay, `RAR[0]` reloaded from the EEPROM),
//!   `CTRL.PHY_RST`, `CTRL.GIO_MASTER_DISABLE` → `STATUS.GIO_MASTER_ENABLE`,
//!   `EECD.REQ` → `GNT`, `EERD` reads from a 64-word EEPROM image with a
//!   valid checksum, `MDIC` with a BM-style PHY (pages through registers 22
//!   and 31, the 800/769 wakeup protocol), `SWSM` read-to-set and
//!   `EXTCNF_CTRL` latching semaphores, `ICR` read-to-clear with
//!   `IAME`/`IAM` auto-mask and `INT_ASSERTED`, `ICS`/`IMS`/`IMC`,
//!   `IVAR`/`EIAC` MSI-X vector tracking, `PBA` with the hardware-computed
//!   Tx half, clear-on-read statistics;
//! * a Tx consumer following `TDH`/`TDT` through legacy, context and data
//!   descriptors, gathering frames and writing `DD` on `RS`;
//! * an Rx producer fed by [`E1000eModel::inject_frame`]: RAR/MTA/UPE/MPE/BAM
//!   filtering, buffer sizing from `RCTL`, multi-descriptor frames, legacy
//!   and extended write-backs, `RNBC`/`RXO` on overrun;
//! * link control: `set_link`, autonegotiation completing after a delay
//!   (as QEMU's 500 ms timer), `LSC`;
//! * fault injection: MDIC never ready / error / wrong register, EERD never
//!   done, firmware holding the MDIO semaphore, auto-read never done,
//!   master requests never draining, Rx frame errors, a lost `TDT` write
//!   (the ME arbiter bug), a hung PHY, a bad EEPROM checksum, and
//!   disappearing from the bus.
//!
//! The model decodes and encodes descriptors with `e1000e::wire`, which
//! is pure data code shared with the driver; everything about *behaviour*
//! is written here independently so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use e1000e::mac::mc_hash;
use e1000e::nvm::checksum_word;
use e1000e::phy::{id as phy_id, mii};
use e1000e::regs::{
    self, Ctrl, CtrlExt, Eecd, Eerd, ExtcnfCtrl, Icr, Ivar, Mdic, Pba, Rah, Rctl, Rfctl, Status,
    Swsm, Tctl,
};
use e1000e::rx::RxBufferSize;
use e1000e::wire::DESC_SIZE;
use e1000e::wire::rx::{RxErrors, RxExtStatus, RxExtWriteback, RxLegacyWriteback, RxStatus};
use e1000e::wire::tx::{
    ContextDesc, DataDesc, LegacyTxDesc, TxCmd, TxDescKind, TxStatus, tx_desc_kind,
};
use hw::{BusAddr, Instant};
use sim::Ctx;
use sim::regfile::DwordRegs;
use sim::{Bus, Device, Presence, Width};

/// BAR0 is 128 KiB on the 82574L.
pub const BAR0_SIZE: usize = 0x20000;
/// Total packet buffer, KiB (82574L: 40 KiB).
pub const PBA_TOTAL_KB: u32 = 40;
/// Default `PBA` (20 KiB Rx / 20 KiB Tx).
pub const PBA_DEFAULT: u32 = 0x0014_0014;

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// MAC address stored in the EEPROM (and so loaded into `RAR[0]`).
    pub mac: [u8; 6],
    /// PHY id (`PHYSID1 << 16 | PHYSID2`).
    pub phy_id: u32,
    /// Is a cable plugged in at start?
    pub link_up: bool,
    /// Autonegotiation duration after `BMCR.ANRESTART` (QEMU: 500 ms).
    pub autoneg_latency: Duration,
    /// Time from `CTRL.RST` to `EECD.AUTO_RD`.
    pub reset_latency: Duration,
    /// Time from `MDIC` write to `READY`.
    pub mdic_latency: Duration,
    /// Time from `EERD.START` to `DONE`.
    pub eerd_latency: Duration,
    /// Firmware (ME) is present: `FWSM.FW_VALID`.
    pub fw_valid: bool,
    /// Append an FCS to received frames when `RCTL.SECRC` is clear (real
    /// hardware delivers the CRC; the length includes it).
    pub deliver_fcs: bool,
    /// The link partner only does 100 Mb/s half duplex: `STATUS` reports
    /// 100 half once the link is up (the case `e1000e_update_stats()`
    /// reads the collision counters in).
    pub half_duplex: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mac: [0x52, 0x54, 0x00, 0x12, 0x34, 0x56],
            phy_id: phy_id::BME1000_E_R2,
            link_up: true,
            autoneg_latency: Duration::from_millis(500),
            reset_latency: Duration::from_millis(1),
            mdic_latency: Duration::ZERO,
            eerd_latency: Duration::ZERO,
            fw_valid: false,
            deliver_fcs: true,
            half_duplex: false,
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
    /// The next `MDIC` transaction reports a different register.
    MdicWrongRegister,
    /// The next `EERD.START` never sets `DONE`.
    EerdNeverDone,
    /// Firmware holds the MDIO ownership / SW flag: `EXTCNF_CTRL` bit 5 does
    /// not latch (sticky until cleared with [`E1000eModel::clear_faults`]).
    FirmwareHoldsMdio,
    /// `EECD.AUTO_RD` never sets after the next reset.
    AutoRdNeverDone,
    /// `STATUS.GIO_MASTER_ENABLE` never clears.
    MasterNeverDisables,
    /// The next received frame carries these error bits.
    RxErrors(u8),
    /// The next `TDT` write is lost (the register keeps its old value), as
    /// the 82579 ME arbiter bug does.
    DropNextTdt,
    /// The PHY looks hung to `e1000_check_phy_82574()` (sticky).
    PhyHung,
    /// Corrupt the EEPROM checksum word (sticky until the image is reset).
    BadChecksum,
}

/// A BM-class PHY: paged 16-bit registers behind `MDIC`.
#[derive(Debug, Clone)]
pub struct PhyModel {
    regs: BTreeMap<(u16, u16), u16>,
    page: u16,
    wuc_addr: u16,
    wakeup: BTreeMap<u16, u16>,
    id: u32,
    /// Link partner is present (cable plugged in).
    link: bool,
    /// Autoneg complete.
    aneg_done: bool,
    aneg_done_at: Option<Instant>,
    powered_down: bool,
}

impl PhyModel {
    fn new(id: u32, link: bool) -> Self {
        let mut p = Self {
            regs: BTreeMap::new(),
            page: 0,
            wuc_addr: 0,
            wakeup: BTreeMap::new(),
            id,
            link,
            aneg_done: false,
            aneg_done_at: None,
            powered_down: false,
        };
        p.reset();
        p
    }

    /// Power-on / `BMCR.RESET` defaults (BM PHY datasheet, QEMU
    /// `e1000e_phy_reg_init`).
    fn reset(&mut self) {
        self.regs.clear();
        self.page = 0;
        let r = &mut self.regs;
        r.insert((0, 0), 0x1140); // BMCR: ANENABLE | FULLDPLX | SPEED1000
        r.insert((0, 2), (self.id >> 16) as u16);
        r.insert((0, 3), self.id as u16);
        r.insert((0, 4), 0x01E1); // ADVERTISE: 10/100 HD/FD, 802.3
        r.insert((0, 5), 0); // LPA
        r.insert((0, 6), 0x0004); // EXPANSION: NWAY-able... set NWAY when done
        r.insert((0, 9), 0x0300); // CTRL1000: 1000FD/HD advertised
        r.insert((0, 10), 0); // STAT1000
        r.insert((0, 15), 0x3000); // ESTATUS: 1000T FD/HD
        r.insert((0, 16), 0x0160); // M88 PSCR: auto crossover
        r.insert((0, 17), 0); // PSSR
        r.insert((0, 20), 0x0C60); // EPSCR
        r.insert((0, 21), 0); // receive error counter
        r.insert((769, 17), 0x0000);
        r.insert((769, 23), 0x0000);
        self.aneg_done = false;
        self.aneg_done_at = None;
        self.powered_down = false;
    }

    /// Where a register access lands: registers 0..16 are on page 0 always.
    fn key(&self, reg: u16) -> (u16, u16) {
        if reg < 16 { (0, reg) } else { (self.page, reg) }
    }

    fn read(&mut self, reg: u16) -> u16 {
        match (self.page, reg) {
            (_, 22) => return self.page,
            (_, 31) => return self.page << 5,
            (800, 17) => return self.wuc_addr,
            (800, 18) => return *self.wakeup.get(&self.wuc_addr).unwrap_or(&0),
            _ => {}
        }
        let k = self.key(reg);
        match k {
            (0, 1) => self.bmsr(),
            (0, 17) => self.pssr(),
            (0, 5) => {
                if self.aneg_done {
                    0xCDE1 // LPA: 10/100 HD/FD, pause + asym pause, lpack
                } else {
                    0
                }
            }
            (0, 10) => {
                if self.aneg_done {
                    0x7800 // STAT1000: LP 1000 FD/HD, local & remote rx ok
                } else {
                    0
                }
            }
            (0, 6) => {
                if self.aneg_done {
                    0x0007
                } else {
                    0x0004
                }
            }
            _ => *self.regs.get(&k).unwrap_or(&0),
        }
    }

    fn write(&mut self, reg: u16, v: u16) {
        match (self.page, reg) {
            (_, 22) => {
                self.page = v;
                return;
            }
            (_, 31) => {
                self.page = v >> 5;
                return;
            }
            (800, 17) => {
                self.wuc_addr = v;
                return;
            }
            (800, 18) => {
                self.wakeup.insert(self.wuc_addr, v);
                return;
            }
            _ => {}
        }
        let k = self.key(reg);
        if k == (0, 0) {
            if v & mii::BMCR_RESET != 0 {
                let link = self.link;
                self.reset();
                self.link = link;
                return;
            }
            self.powered_down = v & mii::BMCR_PDOWN != 0;
            let restart = v & mii::BMCR_ANRESTART != 0;
            self.regs.insert(k, v & !mii::BMCR_ANRESTART);
            if restart {
                self.aneg_done = false;
                self.aneg_done_at = None; // set by the model with its clock
            }
            return;
        }
        self.regs.insert(k, v);
    }

    fn bmsr(&self) -> u16 {
        let mut v = 0x7949u16; // 100/10 FD/HD, autoneg able, ext status, ext caps
        if self.link_up() {
            v |= mii::BMSR_LSTATUS;
        }
        if self.aneg_done {
            v |= mii::BMSR_ANEGCOMPLETE;
        }
        v
    }

    fn pssr(&self) -> u16 {
        if self.link_up() {
            0x8000 | 0x2000 | 0x0800 | 0x0400 | 0x0040 // 1000, FD, resolved, link, MDIX
        } else {
            0
        }
    }

    /// Link is up when a partner is present, we are not powered down, and
    /// (with autoneg enabled) autoneg completed.
    fn link_up(&self) -> bool {
        if !self.link || self.powered_down {
            return false;
        }
        let bmcr = *self.regs.get(&(0, 0)).unwrap_or(&0);
        if bmcr & mii::BMCR_ANENABLE != 0 {
            self.aneg_done
        } else {
            true
        }
    }
}

/// Which MSI-X vector a cause goes to, per `IVAR`.
fn ivar_vector(ivar: Ivar, field: hw::Field<u32>) -> Option<u8> {
    let v = ivar.get(field);
    if v & regs::IVAR_INT_ALLOC_VALID != 0 {
        Some((v & 0x7) as u8)
    } else {
        None
    }
}

/// The 82574L model.
#[derive(Debug)]
pub struct E1000eModel {
    cfg: ModelConfig,
    regs: Vec<u32>,
    eeprom: Vec<u16>,
    phy: PhyModel,
    now: Instant,
    auto_rd_at: Option<Instant>,
    mdic_ready_at: Option<Instant>,
    eerd_done_at: Option<Instant>,
    master_disable_pending: bool,
    faults: Vec<Fault>,
    presence: Presence,
    phy_hung: bool,
    fw_holds_mdio: bool,
    tdt_dropped_pending: bool,
    link_was_up: bool,
    /// Frames the model transmitted, oldest first.
    transmitted: VecDeque<Vec<u8>>,
    /// Frames offered to `inject_frame` that the filters or the ring
    /// rejected.
    pub rx_dropped: u64,
    /// Frames delivered to descriptors.
    pub rx_delivered: u64,
    /// Descriptors with `RS` the model wrote `DD` to.
    pub tx_completions: u64,
    /// `TDT` writes that pointed outside the ring.
    pub bad_tail_writes: u64,
    stats: BTreeMap<usize, u32>,
    pending_rx: VecDeque<Vec<u8>>,
}

impl E1000eModel {
    /// A model with `cfg`, as after power-on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let eeprom = eeprom_image(cfg.mac).to_vec();
        let phy = PhyModel::new(cfg.phy_id, cfg.link_up);
        let mut m = Self {
            regs: vec![0u32; BAR0_SIZE / 4],
            eeprom,
            phy,
            now: Instant::ZERO,
            auto_rd_at: None,
            mdic_ready_at: None,
            eerd_done_at: None,
            master_disable_pending: false,
            faults: Vec::new(),
            presence: Presence::new(BAR0_SIZE),
            phy_hung: false,
            fw_holds_mdio: false,
            tdt_dropped_pending: false,
            link_was_up: false,
            transmitted: VecDeque::new(),
            rx_dropped: 0,
            rx_delivered: 0,
            tx_completions: 0,
            bad_tail_writes: 0,
            stats: BTreeMap::new(),
            pending_rx: VecDeque::new(),
            cfg,
        };
        m.power_on_reset();
        // Power-on: the auto-read has completed long ago.
        m.set(
            regs::EECD.offset,
            m.get(regs::EECD.offset) | Eecd(0).with(Eecd::AUTO_RD, 1).0,
        );
        m.auto_rd_at = None;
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
    fn stat_inc(&mut self, off: usize, by: u32) {
        *self.stats.entry(off).or_insert(0) += by;
    }

    /// A register's current value, without read side effects (`ICR`,
    /// statistics are returned as stored).
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        match off {
            regs::stats::CRCERRS..=regs::stats::ICRXOC => *self.stats.get(&off).unwrap_or(&0),
            _ => self.get(off),
        }
    }
    /// Count `by` events in the clear-on-read statistics register `off`
    /// (collisions and other events the model does not produce itself).
    pub fn count(&mut self, off: usize, by: u32) {
        self.stat_inc(off, by);
    }
    /// Set a register directly (to build a scenario).
    pub fn set_reg(&mut self, off: usize, v: u32) {
        self.set(off, v);
    }

    /// Everything a `CTRL.RST` does (82574L datasheet §4.4 "Software
    /// Reset"; QEMU `e1000e_core_reset`).
    fn power_on_reset(&mut self) {
        let eecd_keep = Eecd(self.get(regs::EECD.offset))
            .without(Eecd::REQ)
            .without(Eecd::GNT)
            .without(Eecd::AUTO_RD);
        self.regs.fill(0);
        self.set(
            regs::CTRL.offset,
            Ctrl(0).with(Ctrl::FD, 1).with(Ctrl::ASDE, 1).0,
        );
        // EECD: EEPROM present, 64 words (SIZE_EX 0), 8-bit addresses.
        self.set(regs::EECD.offset, Eecd(eecd_keep.0).with(Eecd::PRES, 1).0);
        self.set(regs::PBA.offset, PBA_DEFAULT);
        self.set(
            regs::TCTL.offset,
            Tctl(0).with(Tctl::COLD, 0x3F).with(Tctl::CT, 0xF).0,
        );
        self.set(regs::TIPG.offset, 0x0060_200A);
        self.set(regs::txdctl(0).offset, 0);
        self.set(
            regs::FWSM.offset,
            if self.cfg.fw_valid { 0x8000 } else { 0 },
        );
        self.set(regs::IMS.offset, 0);
        self.set(regs::ICR.offset, 0);
        self.set(regs::GCR.offset, 0);
        self.set(regs::MANC.offset, 0);
        self.set(regs::EXTCNF_CTRL.offset, 0);
        // MAC address from the EEPROM into RAR[0]
        let (lo, hi) = e1000e::mac::rar_words(&self.eeprom_mac());
        self.set(regs::ral(0).offset, lo);
        self.set(regs::rah(0).offset, hi.0);
        self.master_disable_pending = false;
        self.stats.clear();
        self.phy.reset();
        self.phy.link = self.cfg.link_up;
        self.start_autoneg_if_enabled();
    }

    fn eeprom_mac(&self) -> [u8; 6] {
        let w = &self.eeprom;
        [
            w[0] as u8,
            (w[0] >> 8) as u8,
            w[1] as u8,
            (w[1] >> 8) as u8,
            w[2] as u8,
            (w[2] >> 8) as u8,
        ]
    }

    fn start_autoneg_if_enabled(&mut self) {
        let bmcr = self.phy.read(0);
        if bmcr & mii::BMCR_ANENABLE != 0 && self.phy.link {
            self.phy.aneg_done = false;
            self.phy.aneg_done_at = Some(self.now + self.cfg.autoneg_latency);
        }
    }

    fn take_fault(&mut self, f: Fault) -> bool {
        if let Some(i) = self.faults.iter().position(|x| *x == f) {
            self.faults.remove(i);
            true
        } else {
            false
        }
    }

    // --- public control ---

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::PhyHung => self.phy_hung = true,
            Fault::FirmwareHoldsMdio => self.fw_holds_mdio = true,
            Fault::BadChecksum => self.eeprom[0x3F] ^= 0x1234,
            Fault::DropNextTdt => self.tdt_dropped_pending = true,
            other => self.faults.push(other),
        }
    }
    /// The device falls off the bus: every register reads all ones and
    /// writes are ignored, from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Clear every sticky fault (a vanished device stays gone).
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        self.phy_hung = false;
        self.fw_holds_mdio = false;
        self.tdt_dropped_pending = false;
        let mut img = eeprom_image(self.cfg.mac).to_vec();
        img.truncate(self.eeprom.len());
        self.eeprom[0x3F] = img[0x3F];
    }

    /// Plug or unplug the cable. Raises `LSC`.
    pub fn set_link(&mut self, up: bool) {
        self.phy.link = up;
        if up {
            self.start_autoneg_if_enabled();
        } else {
            self.phy.aneg_done = false;
            self.phy.aneg_done_at = None;
        }
        self.update_link_status();
    }

    /// Is the MAC reporting link (`STATUS.LU`)?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.phy.link_up()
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

    /// The EEPROM image.
    pub fn eeprom_mut(&mut self) -> &mut Vec<u16> {
        &mut self.eeprom
    }

    /// A PHY register (`page`, `reg`) as stored, without side effects.
    #[must_use]
    pub fn phy_reg(&mut self, page: u16, reg: u16) -> u16 {
        let saved = self.phy.page;
        self.phy.page = page;
        let v = self.phy.read(reg);
        self.phy.page = saved;
        v
    }
    /// Set a PHY register.
    pub fn set_phy_reg(&mut self, page: u16, reg: u16, v: u16) {
        self.phy
            .regs
            .insert(if reg < 16 { (0, reg) } else { (page, reg) }, v);
    }
    /// A wakeup-page (800) register as written through the 0x11/0x12 protocol.
    #[must_use]
    pub fn wakeup_reg(&self, reg: u16) -> Option<u16> {
        self.phy.wakeup.get(&reg).copied()
    }

    /// Does `RCTL.EN` allow receiving?
    #[must_use]
    pub fn rx_enabled(&self) -> bool {
        Rctl(self.get(regs::RCTL.offset)).is_set(Rctl::EN)
    }

    /// Deliver an MSI-X vector: clear the causes `EIAC` auto-clears and,
    /// with `CTRL_EXT.EIAME`, auto-mask them in `IMS` (82574L datasheet
    /// §10.2.4.10 "Extended Interrupt Auto Mask Enable").
    pub fn deliver_vector(&mut self) {
        let eiac = self.get(regs::EIAC_82574.offset);
        let icr = self.get(regs::ICR.offset);
        self.set(regs::ICR.offset, icr & !eiac);
        if CtrlExt(self.get(regs::CTRL_EXT.offset)).is_set(CtrlExt::EIAME) {
            let ims = self.get(regs::IMS.offset);
            self.set(regs::IMS.offset, ims & !eiac);
        }
    }

    /// Queue a frame for reception; delivered on the next `tick` (or now
    /// with [`inject_frame`](Self::inject_frame)).
    pub fn queue_frame(&mut self, frame: &[u8]) {
        self.pending_rx.push_back(frame.to_vec());
    }

    /// Receive `frame` now: filter, find a descriptor, DMA the bytes, write
    /// back, raise `RXT0`/`RXQ0`. Returns whether it was delivered.
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        let rctl = Rctl(self.get(regs::RCTL.offset));
        if !rctl.is_set(Rctl::EN) || !self.accepts(frame, rctl) {
            self.rx_dropped += 1;
            return false;
        }
        let count = (self.get(regs::rdlen(0).offset) / DESC_SIZE as u32) as usize;
        if count == 0 {
            self.rx_dropped += 1;
            return false;
        }
        let base = (u64::from(self.get(regs::rdbah(0).offset)) << 32)
            | u64::from(self.get(regs::rdbal(0).offset));
        let bufsize = RxBufferSize::from_rctl(rctl).bytes() as usize;
        let mut data = frame.to_vec();
        if !rctl.is_set(Rctl::SECRC) && self.cfg.deliver_fcs {
            data.extend_from_slice(&eth::crc::fcs(frame).to_le_bytes());
        }
        // Need ceil(len / bufsize) descriptors available (RDH != RDT).
        let needed = data.len().div_ceil(bufsize).max(1);
        let rdh = self.get(regs::rdh(0).offset) as usize;
        let rdt = self.get(regs::rdt(0).offset) as usize;
        let avail = (rdt + count - rdh) % count;
        if avail < needed {
            self.rx_dropped += 1;
            self.stat_inc(regs::stats::RNBC, 1);
            self.raise(Icr(0).with(Icr::RXO, 1));
            return false;
        }
        let errors = match self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::RxErrors(_)))
        {
            Some(i) => match self.faults.remove(i) {
                Fault::RxErrors(e) => e,
                _ => 0,
            },
            None => 0,
        };
        let extended = Rfctl(self.get(regs::RFCTL.offset)).is_set(Rfctl::EXTEN);
        let mut idx = rdh;
        let mut off = 0;
        let vlan = 0u16;
        while off < data.len() || (data.is_empty() && off == 0) {
            let chunk = (data.len() - off).min(bufsize);
            let desc_addr = BusAddr(base + (idx * DESC_SIZE) as u64);
            let buf_addr = BusAddr(bus.read_u64_le(desc_addr));
            bus.write(buf_addr, &data[off..off + chunk]);
            let last = off + chunk >= data.len();
            let status = RxStatus(0)
                .with(RxStatus::DD, 1)
                .with(RxStatus::EOP, u8::from(last));
            let wb = if extended {
                RxExtWriteback {
                    mrq: 0,
                    rss: 0,
                    status_error: RxExtStatus::from_parts(status, RxErrors(errors)),
                    length: chunk as u16,
                    vlan,
                }
                .encode()
            } else {
                RxLegacyWriteback {
                    addr: buf_addr.0,
                    length: chunk as u16,
                    csum: 0,
                    status,
                    errors: RxErrors(errors),
                    vlan,
                }
                .encode()
            };
            bus.write(desc_addr, &wb);
            idx = (idx + 1) % count;
            off += chunk;
            if data.is_empty() {
                break;
            }
        }
        self.set(regs::rdh(0).offset, idx as u32);
        self.rx_delivered += 1;
        self.stat_inc(regs::stats::GPRC, 1);
        self.stat_inc(regs::stats::TPR, 1);
        self.stat_inc(regs::stats::GORCL, frame.len() as u32);
        self.raise(Icr(0).with(Icr::RXT0, 1).with(Icr::RXQ0, 1));
        true
    }

    /// `RCTL`/RAR/MTA filtering (82574L datasheet §7.1.2 "Packet Filtering").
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
            let hash = mc_hash(&dst, rctl.get(Rctl::MO), 128);
            let word = self.get(regs::mta((hash >> 5) as usize).offset);
            return word & (1 << (hash & 0x1F)) != 0;
        }
        if rctl.is_set(Rctl::UPE) {
            return true;
        }
        (0..16).any(|i| {
            let hi = Rah(self.get(regs::rah(i).offset));
            hi.is_set(Rah::AV)
                && e1000e::nvm::mac_from_rar(self.get(regs::ral(i).offset), hi.0) == dst
        })
    }

    fn raise(&mut self, causes: Icr) {
        let icr = self.get(regs::ICR.offset);
        self.set(regs::ICR.offset, icr | causes.0);
    }

    /// `STATUS` as the hardware would report it now.
    fn status(&self) -> Status {
        let up = self.phy.link_up();
        let ctrl = Ctrl(self.get(regs::CTRL.offset));
        let master_enabled = !ctrl.is_set(Ctrl::GIO_MASTER_DISABLE) || self.master_disable_pending;
        Status(0)
            .with(Status::FD, u32::from(up && !self.cfg.half_duplex))
            .with(Status::LU, u32::from(up))
            .with(
                Status::SPEED,
                match (up, self.cfg.half_duplex) {
                    (false, _) => 0,
                    (true, false) => regs::STATUS_SPEED_1000,
                    (true, true) => regs::STATUS_SPEED_100,
                },
            )
            .with(Status::GIO_MASTER_ENABLE, u32::from(master_enabled))
    }

    fn update_link_status(&mut self) {
        let up = self.phy.link_up();
        if up != self.link_was_up {
            self.link_was_up = up;
            self.raise(Icr(0).with(Icr::LSC, 1));
        }
    }

    /// Walk the Tx ring from `TDH` to `TDT` (82574L datasheet §7.2.3).
    fn process_tx(&mut self, bus: &mut Bus) {
        if !Tctl(self.get(regs::TCTL.offset)).is_set(Tctl::EN) {
            return;
        }
        let count = (self.get(regs::tdlen(0).offset) / DESC_SIZE as u32) as usize;
        if count == 0 {
            return;
        }
        let base = (u64::from(self.get(regs::tdbah(0).offset)) << 32)
            | u64::from(self.get(regs::tdbal(0).offset));
        let tdt = self.get(regs::tdt(0).offset) as usize;
        let mut tdh = self.get(regs::tdh(0).offset) as usize;
        if tdt >= count || tdh >= count {
            self.bad_tail_writes += 1;
            return;
        }
        let mut frame: Vec<u8> = Vec::new();
        let mut any = false;
        while tdh != tdt {
            let desc_addr = BusAddr(base + (tdh * DESC_SIZE) as u64);
            let mut d = [0u8; DESC_SIZE];
            bus.read(desc_addr, &mut d);
            let (cmd, addr, len) = match tx_desc_kind(&d) {
                TxDescKind::Legacy => {
                    let l = LegacyTxDesc::decode(&d);
                    (l.cmd, l.addr, usize::from(l.length))
                }
                TxDescKind::Data => {
                    let x = DataDesc::decode(&d);
                    (x.cmd, x.addr, usize::from(x.length))
                }
                TxDescKind::Context | TxDescKind::Unknown(_) => {
                    let c = ContextDesc::decode(&d);
                    (c.cmd, 0, 0)
                }
            };
            if len > 0 {
                let mut buf = vec![0u8; len];
                bus.read(BusAddr(addr), &mut buf);
                frame.extend_from_slice(&buf);
                if cmd.is_set(TxCmd::EOP) {
                    let octets = frame.len() as u32; // GOTC: good octets, FCS excluded here
                    self.transmitted.push_back(std::mem::take(&mut frame));
                    self.stat_inc(regs::stats::GPTC, 1);
                    self.stat_inc(regs::stats::TPT, 1);
                    self.stat_inc(regs::stats::GOTCL, octets);
                }
            }
            if cmd.is_set(TxCmd::RS) {
                let status = TxStatus(0).with(TxStatus::DD, 1);
                bus.write(desc_addr.offset(12), &[status.0]);
                self.tx_completions += 1;
                any = true;
            }
            tdh = (tdh + 1) % count;
        }
        self.set(regs::tdh(0).offset, tdh as u32);
        if any {
            self.raise(Icr(0).with(Icr::TXDW, 1).with(Icr::TXQ0, 1));
        }
    }

    fn mdic_write(&mut self, v: u32) {
        let m = Mdic(v);
        let reg = m.get(Mdic::REG) as u16;
        let addr = m.get(Mdic::PHY);
        let mut out = Mdic(v).without(Mdic::READY).without(Mdic::ERROR);
        if self.take_fault(Fault::MdicNeverReady) {
            self.set(regs::MDIC.offset, out.0);
            self.mdic_ready_at = None;
            return;
        }
        if self.take_fault(Fault::MdicError) {
            out = out.with(Mdic::ERROR, 1);
        } else if addr == 1 {
            match m.get(Mdic::OP) {
                regs::MDIC_OP_READ => {
                    let mut data = self.phy.read(reg);
                    if self.phy_hung && self.phy.page == 0 && reg == 21 {
                        data = 0xFFFF;
                    }
                    if self.phy_hung && self.phy.page == 0 && reg == 10 {
                        data |= 0xFF;
                    }
                    out = out.with(Mdic::DATA, u32::from(data));
                }
                regs::MDIC_OP_WRITE => {
                    let was_aneg = self.phy.aneg_done;
                    self.phy.write(reg, m.get(Mdic::DATA) as u16);
                    if reg == 0 && self.phy.page == 0 {
                        // BMCR: restart autoneg / power down / reset.
                        if !self.phy.aneg_done && (was_aneg || self.phy.aneg_done_at.is_none()) {
                            self.start_autoneg_if_enabled();
                        }
                        self.update_link_status();
                    }
                }
                _ => {}
            }
        } else {
            out = out.with(Mdic::DATA, 0xFFFF);
        }
        if self.take_fault(Fault::MdicWrongRegister) {
            out = out.with(Mdic::REG, u32::from(reg ^ 1));
        }
        self.set(regs::MDIC.offset, out.0);
        if self.cfg.mdic_latency.is_zero() {
            self.set(regs::MDIC.offset, out.with(Mdic::READY, 1).0);
            self.mdic_ready_at = None;
        } else {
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
        let data = *self.eeprom.get(addr).unwrap_or(&0xFFFF);
        let out = Eerd(0)
            .with(Eerd::ADDR, addr as u32)
            .with(Eerd::DATA, u32::from(data));
        if self.take_fault(Fault::EerdNeverDone) {
            self.set(regs::EERD.offset, out.0);
            self.eerd_done_at = None;
            return;
        }
        if self.cfg.eerd_latency.is_zero() {
            self.set(regs::EERD.offset, out.with(Eerd::DONE, 1).0);
        } else {
            self.set(regs::EERD.offset, out.0);
            self.eerd_done_at = Some(self.now + self.cfg.eerd_latency);
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        match off {
            o if o == regs::CTRL.offset => {
                let c = Ctrl(v);
                if c.is_set(Ctrl::RST) {
                    let keep_faults = std::mem::take(&mut self.faults);
                    self.power_on_reset();
                    self.faults = keep_faults;
                    if self.take_fault(Fault::AutoRdNeverDone) {
                        self.auto_rd_at = None;
                    } else {
                        self.auto_rd_at = Some(self.now + self.cfg.reset_latency);
                    }
                    return;
                }
                if c.is_set(Ctrl::PHY_RST) {
                    let link = self.phy.link;
                    self.phy.reset();
                    self.phy.link = link;
                    self.start_autoneg_if_enabled();
                }
                if c.is_set(Ctrl::GIO_MASTER_DISABLE)
                    && !Ctrl(self.get(off)).is_set(Ctrl::GIO_MASTER_DISABLE)
                {
                    self.master_disable_pending = self.faults.contains(&Fault::MasterNeverDisables);
                }
                self.set(off, c.without(Ctrl::RST).without(Ctrl::PHY_RST).0);
                self.update_link_status();
            }
            o if o == regs::STATUS.offset => {
                // Only LAN_INIT_DONE / PHYRA are writable (write 0 to clear);
                // the model keeps neither.
            }
            o if o == regs::EECD.offset => {
                let e = Eecd(v);
                let cur = Eecd(self.get(off));
                let mut next = Eecd(v)
                    .with(Eecd::PRES, 1)
                    .with(Eecd::AUTO_RD, cur.get(Eecd::AUTO_RD));
                next = next.with(Eecd::GNT, u32::from(e.is_set(Eecd::REQ)));
                self.set(off, next.0);
            }
            o if o == regs::EERD.offset => self.eerd_write(v),
            o if o == regs::MDIC.offset => self.mdic_write(v),
            o if o == regs::CTRL_EXT.offset => {
                let c = CtrlExt(v);
                if c.is_set(CtrlExt::EE_RST) {
                    // Reinitialise from EEPROM: reload RAR[0].
                    let (lo, hi) = e1000e::mac::rar_words(&self.eeprom_mac());
                    self.set(regs::ral(0).offset, lo);
                    self.set(regs::rah(0).offset, hi.0);
                }
                self.set(off, c.without(CtrlExt::EE_RST).0);
            }
            o if o == regs::SWSM.offset => {
                let s = Swsm(v);
                let cur = Swsm(self.get(off));
                // SMBI: software clears by writing 0; set by hardware on read.
                let smbi = if s.is_set(Swsm::SMBI) {
                    cur.get(Swsm::SMBI)
                } else {
                    0
                };
                // SWESMBI: latches unless firmware owns it.
                let swesmbi = if s.is_set(Swsm::SWESMBI) {
                    u32::from(!self.fw_holds_mdio)
                } else {
                    0
                };
                self.set(off, s.with(Swsm::SMBI, smbi).with(Swsm::SWESMBI, swesmbi).0);
            }
            o if o == regs::EXTCNF_CTRL.offset => {
                let e = ExtcnfCtrl(v);
                let flag = if e.is_set(ExtcnfCtrl::SWFLAG) {
                    u32::from(!self.fw_holds_mdio)
                } else {
                    0
                };
                self.set(off, e.with(ExtcnfCtrl::SWFLAG, flag).0);
            }
            o if o == regs::ICR.offset => {
                // Write-1-to-clear.
                let cur = self.get(off);
                self.set(off, cur & !v);
            }
            o if o == regs::ICS.offset => self.raise(Icr(v)),
            o if o == regs::IMS.offset => {
                let cur = self.get(off);
                self.set(off, cur | v);
            }
            o if o == regs::IMC.offset => {
                let cur = self.get(regs::IMS.offset);
                self.set(regs::IMS.offset, cur & !v);
            }
            o if o == regs::PBA.offset => {
                let rx = v & 0xFFFF;
                let tx = PBA_TOTAL_KB.saturating_sub(rx);
                self.set(off, Pba(0).with(Pba::RXA, rx).with(Pba::TXA, tx).0);
            }
            o if o == regs::tdt(0).offset => {
                if self.tdt_dropped_pending {
                    self.tdt_dropped_pending = false;
                    return;
                }
                self.set(off, v);
                self.process_tx(cx);
            }
            o if o == regs::rdt(0).offset => {
                if self.tdt_dropped_pending {
                    self.tdt_dropped_pending = false;
                    return;
                }
                self.set(off, v);
                self.deliver_pending(cx);
            }
            o if o == regs::TCTL.offset => {
                self.set(off, v);
                self.process_tx(cx);
            }
            o if o == regs::RCTL.offset => {
                self.set(off, v);
                self.deliver_pending(cx);
            }
            o if (regs::stats::CRCERRS..=regs::stats::ICRXOC).contains(&o) => {}
            _ => self.set(off, v),
        }
    }

    fn read_dword(&mut self, off: usize) -> u32 {
        match off {
            o if o == regs::STATUS.offset => self.status().0,
            o if o == regs::ICR.offset => {
                let icr = self.get(off);
                let ims = self.get(regs::IMS.offset);
                let asserted = icr & ims != 0;
                let v = if asserted {
                    icr | Icr(0).with(Icr::INT_ASSERTED, 1).0
                } else {
                    icr
                };
                // read-to-clear; IAME: mask IMS with IAM
                self.set(off, 0);
                if CtrlExt(self.get(regs::CTRL_EXT.offset)).is_set(CtrlExt::IAME) && asserted {
                    let iam = self.get(regs::IAM.offset);
                    self.set(regs::IMS.offset, ims & !iam);
                }
                v
            }
            o if o == regs::SWSM.offset => {
                let s = Swsm(self.get(off));
                if !s.is_set(Swsm::SMBI) {
                    // Read-to-set: the reader now owns SMBI.
                    self.set(off, s.with(Swsm::SMBI, 1).0);
                }
                s.0
            }
            o if (regs::stats::CRCERRS..=regs::stats::ICRXOC).contains(&o) => {
                self.stats.remove(&o).unwrap_or(0)
            }
            _ => self.get(off),
        }
    }

    fn deliver_pending(&mut self, bus: &mut Bus) {
        while let Some(f) = self.pending_rx.pop_front() {
            if !self.inject_frame(bus, &f) {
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
            self.update_link_status();
        }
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

impl DwordRegs for E1000eModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        Self::read_dword(self, offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        Self::write_dword(self, cx, offset, value);
    }
}

impl Device for E1000eModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        // Narrow writes merge into the dword (flash registers are 16-bit on
        // real ICH parts; the 82574L has none, so this is for completeness).
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now);
        self.process_tx(cx);
        self.deliver_pending(cx);
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        self.get(regs::ICR.offset) & self.get(regs::IMS.offset) != 0
    }

    /// The vector of each cause set in `ICR & IMS` per `IVAR` (`other` for
    /// everything not a queue cause).
    fn asserted_vectors(&self) -> Vec<u16> {
        let icr = Icr(self.get(regs::ICR.offset) & self.get(regs::IMS.offset));
        let ivar = Ivar(self.get(regs::IVAR.offset));
        let mut v = Vec::new();
        if icr.is_set(Icr::RXQ0)
            && let Some(x) = ivar_vector(ivar, Ivar::RXQ0)
        {
            v.push(u16::from(x));
        }
        if icr.is_set(Icr::TXQ0)
            && let Some(x) = ivar_vector(ivar, Ivar::TXQ0)
        {
            v.push(u16::from(x));
        }
        if icr.0 & !(Icr(0).with(Icr::RXQ0, 1).with(Icr::TXQ0, 1).0) != 0
            && let Some(x) = ivar_vector(ivar, Ivar::OTHER)
        {
            v.push(u16::from(x));
        }
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// A 64-word EEPROM image for `mac` with a valid checksum
/// (`e1000e_validate_nvm_checksum_generic()`): MAC in words 0..3, init
/// control word 2 (0x0F) requesting full flow control, no alternate MAC
/// address pointer, no manageability.
#[must_use]
pub fn eeprom_image(mac: [u8; 6]) -> [u16; 64] {
    let mut w = [0u16; 64];
    w[0] = u16::from_le_bytes([mac[0], mac[1]]);
    w[1] = u16::from_le_bytes([mac[2], mac[3]]);
    w[2] = u16::from_le_bytes([mac[4], mac[5]]);
    w[0x03] = 0x0000; // COMPAT
    w[0x04] = 0x0000; // ID LED settings: reserved -> family default
    w[0x0F] = 0x3000; // INIT_CONTROL2: PAUSE | ASM_DIR -> full; MNGM = 0
    w[0x12] = 0x0000; // CFG
    w[0x37] = 0xFFFF; // ALT_MAC_ADDR_PTR: none
    w[0x3F] = checksum_word(&w[..0x3F]);
    w
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eeprom_checksum_valid() {
        let img = eeprom_image([1, 2, 3, 4, 5, 6]);
        assert_eq!(e1000e::nvm::checksum_of(&img), 0xBABA);
        assert_eq!(img[0], 0x0201);
    }

    #[test]
    fn phy_pages_and_wakeup() {
        let mut p = PhyModel::new(phy_id::BME1000_E_R2, true);
        assert_eq!(p.read(2), 0x0141);
        assert_eq!(p.read(3), 0x0CB1);
        p.write(22, 769);
        p.write(17, 0x1234);
        p.write(22, 0);
        assert_eq!(p.read(17), 0); // page 0 PSSR, link not negotiated
        p.write(31, 769 << 5);
        assert_eq!(p.read(17), 0x1234);
        p.write(31, 800 << 5);
        p.write(17, 5);
        p.write(18, 0xBEEF);
        assert_eq!(p.wakeup[&5], 0xBEEF);
        assert_eq!(p.read(18), 0xBEEF);
    }
}
