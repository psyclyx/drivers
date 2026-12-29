//! # halos-i2c-i801-model
//!
//! A software Intel ICH/PCH SMBus host controller, implementing
//! [`sim::Device`], in front of a [`i2c_model::TargetBus`].
//!
//! It is the controller of the ICH9 datasheet §18 ("SMBus Controller")
//! seen from the bus: each transaction type is run as the I2C byte
//! sequence the SMBus 2.0 specification gives it (START, address, command,
//! repeated START, count, data, PEC, STOP) against the targets, one byte
//! time per byte, and reported through the status register the way the
//! hardware does:
//!
//! * `SMBHSTSTS`: `HOST_BUSY` while running, `INTR` on success,
//!   `DEV_ERR` on a NAK or a PEC mismatch, `BUS_ERR` on lost arbitration
//!   (injected), `FAILED` after `KILL`, `BYTE_DONE` per byte in
//!   byte-by-byte mode (the controller stalls until it is cleared), and the
//!   `INUSE_STS` semaphore (a read sets it, a write of 1 clears it); every
//!   flag write-1-to-clear;
//! * `SMBHSTCNT`: `START` (write-only) runs the transaction type in bits
//!   4:2; `KILL` aborts; `LAST_BYTE` NAKs the next byte of an I2C block
//!   read; reading it resets the block buffer index;
//! * the 32-byte block buffer behind `SMBBLKDAT` with `SMBAUXCTL_E32B`,
//!   the one-byte holding register without it;
//! * hardware PEC with `SMBAUXCTL_CRC` (appended on writes, checked on
//!   reads, `SMBAUXSTS_CRCE`), computed with its own CRC-8;
//! * `SMBHSTCFG` in configuration space: `HST_EN` gates everything,
//!   `I2C_EN` drops the count byte of a block write (an I2C block write),
//!   `SPD_WD` refuses writes to `0x50..=0x57`;
//! * Host Notify: [`I801Model::host_notify`] latches `SMBSLVSTS` and
//!   `SMBNTFDADD`/`SMBNTFDDAT` and, with `SMBSLVCMD_HST_NTFY_INTREN`,
//!   asserts the interrupt line;
//! * faults ([`Fault`]) and [`I801Model::vanish`].
//!
//! The defaults are what QEMU's q35 presents (`hw/isa/lpc_ich9.c`,
//! `hw/i2c/smbus_ich9.c`, `hw/i2c/pm_smbus.c`): 8086:2930 at 00:1f.3 with
//! eight SPD EEPROMs at `0x50..=0x57` ([`ModelConfig::q35`]).
//!
//! The model decodes registers with the driver's `regs` module; its
//! behaviour is written here from the datasheet and the SMBus
//! specification, independently of the driver.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::time::Duration;

use hw::{Instant, PciConfig, PciId};
use i2c::Addr;
use i2c_i801::regs::pci::{HstCfg, SMBHSTCFG, bar_offset};
use i2c_i801::regs::{
    AuxCtl, AuxSts, HstCnt, HstSts, I801_BLOCK_DATA, I801_BLOCK_PROC_CALL, I801_BYTE,
    I801_BYTE_DATA, I801_I2C_BLOCK_DATA, I801_PROC_CALL, I801_QUICK, I801_WORD_DATA, SMB_IOSIZE,
    SMBAUXCTL, SMBAUXSTS, SMBBLKDAT, SMBHSTADD, SMBHSTCMD, SMBHSTCNT, SMBHSTDAT0, SMBHSTDAT1,
    SMBHSTSTS, SMBNTFDADD, SMBNTFDDAT_HIGH, SMBNTFDDAT_LOW, SMBPEC, SMBSLVCMD, SMBSLVSTS, SlvCmd,
    SlvSts,
};
use i2c_model::{Eeprom, TargetBus, crc8};
use sim::{Ctx, Device, Presence, Sim, Width};

/// ICH9 SMBus (`PCI_DEVICE_ID_INTEL_ICH9_6`), what q35 presents.
pub const ICH9_SMBUS: PciId = PciId::new(0x8086, 0x2930);

/// What the controller is and how fast its bus runs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The function's id in configuration space.
    pub pci_id: PciId,
    /// `SMBBAR` (BAR 4), the I/O base firmware assigned.
    pub io_base: u16,
    /// `SMBHSTCFG` as firmware left it.
    pub hstcfg: u8,
    /// Time per byte on the wire (address and data alike): 9 bit times at
    /// 100 kHz is 90 µs.
    pub byte_time: Duration,
    /// Reproduce QEMU `pm_smbus`'s I2C block read instead of the
    /// hardware's: `LAST_BYTE` is ignored at `START`, and clearing
    /// `BYTE_DONE` with `LAST_BYTE` set reads the final byte and ends with
    /// `INTR` and no `BYTE_DONE`.
    pub qemu_last_byte: bool,
}

impl ModelConfig {
    /// q35's ICH9 SMBus after SeaBIOS: I/O at `0xb100`, host enabled.
    #[must_use]
    pub fn q35() -> Self {
        Self {
            pci_id: ICH9_SMBUS,
            io_base: 0xb100,
            hstcfg: HstCfg(0).with(HstCfg::HST_EN, 1).0,
            byte_time: Duration::from_micros(90),
            qemu_last_byte: false,
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::q35()
    }
}

/// A fault to inject. Each stays until [`I801Model::clear_faults`] unless
/// it says otherwise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Transactions start but never finish; `KILL` ends them with `FAILED`.
    Hang,
    /// Transactions never finish and `KILL` does nothing either.
    HangThroughKill,
    /// The next `n` transactions lose arbitration (`BUS_ERR`).
    LoseArbitration(u32),
    /// `HOST_BUSY` reads set while idle (firmware owns the bus).
    BusyIdle,
    /// The next SMBus block read's count byte reads as this.
    BlockCount(u8),
    /// Read PECs are corrupted (`DEV_ERR` + `CRCE`).
    CorruptPec,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Transactions started.
    pub started: u64,
    /// Transactions killed.
    pub killed: u64,
    /// `SMBHSTCFG_I2C_EN` was set when a transaction started.
    pub i2c_en_starts: u64,
    /// The highest number of bytes the E32B buffer held for one transaction.
    pub max_buffer_bytes: u64,
}

/// The wire, with a running PEC.
struct Wire<'a> {
    bus: &'a mut TargetBus,
    crc: u8,
}

impl Wire<'_> {
    fn start(&mut self, addr: u8, read: bool) -> bool {
        self.crc = crc8(self.crc, (addr << 1) | u8::from(read));
        self.bus.start(Addr::new(addr), read)
    }
    fn write(&mut self, b: u8) -> bool {
        self.crc = crc8(self.crc, b);
        self.bus.write(b)
    }
    fn read(&mut self) -> u8 {
        let b = self.bus.read();
        self.crc = crc8(self.crc, b);
        b
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Outcome {
    Ok,
    Nak,
    Pec,
    Arbitration,
}

/// A byte-by-byte transaction in progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Bbb {
    read: bool,
    /// Bytes still to move after the one in `SMBBLKDAT` (SMBus block);
    /// `None` for an I2C block read (ends at `LAST_BYTE`).
    remaining: Option<usize>,
    /// The byte just delivered was the last.
    last: bool,
    /// Waiting for the host to clear `BYTE_DONE`.
    waiting: bool,
    pec: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Run {
    Idle,
    /// Finishes with `outcome` at `at`.
    Done {
        at: Instant,
        outcome: Outcome,
    },
    /// Byte-by-byte, next event at `at` (a `BYTE_DONE` or the end).
    Bytes {
        at: Instant,
        st: Bbb,
    },
    /// Never finishes (`Hang`).
    Hung,
}

/// The ICH SMBus host controller model.
pub struct I801Model {
    cfg: ModelConfig,
    config: [u8; 256],
    bus: TargetBus,
    sts: u8,
    cnt: u8,
    cmd: u8,
    add: u8,
    dat0: u8,
    dat1: u8,
    blk: [u8; 32],
    blk_idx: usize,
    blkdat: u8,
    pec: u8,
    auxsts: u8,
    auxctl: u8,
    slvsts: u8,
    slvcmd: u8,
    ntfdadd: u8,
    ntfddat: u16,
    run: Run,
    now: Instant,
    faults: Vec<Fault>,
    presence: Presence,
    stats: Stats,
    wire_crc: u8,
}

impl core::fmt::Debug for I801Model {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("I801Model")
            .field("sts", &self.sts)
            .field("cnt", &self.cnt)
            .field("run", &self.run)
            .field("bus", &self.bus)
            .finish_non_exhaustive()
    }
}

impl I801Model {
    /// A controller with an empty bus.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut config = [0u8; 256];
        config[0..2].copy_from_slice(&cfg.pci_id.vendor.to_le_bytes());
        config[2..4].copy_from_slice(&cfg.pci_id.device.to_le_bytes());
        config[0x0a] = 0x05; // SMBus
        config[0x0b] = 0x0c; // serial bus controller
        config[0x0e] = 0x00;
        let bar4 = u32::from(cfg.io_base) | 1;
        let o = usize::from(bar_offset(4));
        config[o..o + 4].copy_from_slice(&bar4.to_le_bytes());
        config[usize::from(SMBHSTCFG)] = cfg.hstcfg;
        Self {
            cfg,
            config,
            bus: TargetBus::new(),
            sts: 0,
            cnt: 0,
            cmd: 0,
            add: 0,
            dat0: 0,
            dat1: 0,
            blk: [0; 32],
            blk_idx: 0,
            blkdat: 0,
            pec: 0,
            auxsts: 0,
            auxctl: 0,
            slvsts: 0,
            slvcmd: 0,
            ntfdadd: 0,
            ntfddat: 0,
            run: Run::Idle,
            now: Instant::ZERO,
            faults: Vec::new(),
            presence: Presence::new(SMB_IOSIZE),
            stats: Stats::default(),
            wire_crc: 0,
        }
    }

    /// q35's SMBus: the controller with eight zeroed 256-byte SPD EEPROMs
    /// at `0x50..=0x57` (`smbus_eeprom_init(smbus, 8, NULL, 0)`).
    #[must_use]
    pub fn q35() -> Self {
        let mut m = Self::new(ModelConfig::q35());
        for a in 0x50..=0x57 {
            m.bus.attach(Addr::new(a), Eeprom::default());
        }
        m
    }

    /// The configuration it was built with.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// The targets on the bus.
    #[must_use]
    pub fn bus(&self) -> &TargetBus {
        &self.bus
    }

    /// The targets on the bus, to attach or inspect them.
    pub fn bus_mut(&mut self) -> &mut TargetBus {
        &mut self.bus
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }

    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }

    /// The controller leaves the bus: every register reads all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// A target sends Host Notify: `addr` and its data word.
    pub fn host_notify(&mut self, addr: u8, data: u16) {
        self.slvsts |= SlvSts(0).with(SlvSts::HST_NTFY_STS, 1).0;
        self.ntfdadd = addr << 1;
        self.ntfddat = data;
    }

    /// Raw `SMBHSTSTS` without the read side effect.
    #[must_use]
    pub fn status(&self) -> u8 {
        self.sts
    }

    /// Raw `SMBAUXCTL`.
    #[must_use]
    pub fn auxctl(&self) -> u8 {
        self.auxctl
    }

    /// Raw `SMBSLVCMD`.
    #[must_use]
    pub fn slvcmd(&self) -> u8 {
        self.slvcmd
    }

    /// Raw `SMBHSTCNT` as last written (with `START`/`KILL` as written).
    #[must_use]
    pub fn hstcnt(&self) -> u8 {
        self.cnt
    }

    /// `SMBHSTCFG` in configuration space.
    #[must_use]
    pub fn hstcfg(&self) -> HstCfg {
        HstCfg(self.config[usize::from(SMBHSTCFG)])
    }

    /// Read configuration space (the PCI function's).
    #[must_use]
    pub fn config_read32(&self, offset: u16) -> u32 {
        if !self.presence.is_present() {
            return u32::MAX;
        }
        let o = usize::from(offset & 0xfc);
        u32::from_le_bytes(self.config[o..o + 4].try_into().unwrap())
    }

    /// Write configuration space: BARs (sizing), command, `SMBHSTCFG`.
    pub fn config_write32(&mut self, offset: u16, value: u32) {
        if !self.presence.is_present() {
            return;
        }
        let o = usize::from(offset & 0xfc);
        let mut v = value;
        if o == usize::from(bar_offset(4)) {
            // 32-byte I/O BAR.
            v = (v & !0x1f) | 1;
        } else if (0x10..0x28).contains(&o) || o < 4 || o == 8 {
            return; // other BARs unimplemented; ids read-only
        }
        self.config[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }

    fn hang_fault(&self) -> Option<Fault> {
        self.faults
            .iter()
            .copied()
            .find(|f| matches!(f, Fault::Hang | Fault::HangThroughKill))
    }

    fn take_arbitration(&mut self) -> bool {
        for f in &mut self.faults {
            if let Fault::LoseArbitration(n) = f
                && *n > 0
            {
                *n -= 1;
                return true;
            }
        }
        false
    }

    fn take_block_count(&mut self) -> Option<u8> {
        let i = self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::BlockCount(_)))?;
        match self.faults.remove(i) {
            Fault::BlockCount(n) => Some(n),
            _ => None,
        }
    }

    fn busy(&self) -> bool {
        self.run != Run::Idle
    }

    fn byte_done(&mut self) {
        self.sts |= HstSts(0).with(HstSts::BYTE_DONE, 1).0;
    }

    /// End a transaction: STOP, then the flag for `outcome`.
    fn finish(&mut self, outcome: Outcome) {
        self.bus.stop();
        self.run = Run::Idle;
        self.sts &= !HstSts(0).with(HstSts::HOST_BUSY, 1).0;
        let s = HstSts(self.sts);
        self.sts = match outcome {
            Outcome::Ok => s.with(HstSts::INTR, 1),
            Outcome::Nak => s.with(HstSts::DEV_ERR, 1),
            Outcome::Pec => {
                self.auxsts |= AuxSts(0).with(AuxSts::CRCE, 1).0;
                s.with(HstSts::DEV_ERR, 1)
            }
            Outcome::Arbitration => s.with(HstSts::BUS_ERR, 1),
        }
        .0;
    }

    fn pec_on(&self, xact: u8) -> bool {
        AuxCtl(self.auxctl).is_set(AuxCtl::CRC) && xact != I801_QUICK && xact != I801_I2C_BLOCK_DATA
    }

    fn spd_protected(&self, addr: u8) -> bool {
        self.hstcfg().is_set(HstCfg::SPD_WD) && (0x50..=0x57).contains(&addr)
    }

    /// Run a whole non-byte-by-byte transaction on the wire now; returns
    /// its outcome and the bytes it put on the wire (for timing).
    fn run_now(&mut self, xact: u8) -> (Outcome, usize) {
        let addr = self.add >> 1;
        let rd = self.add & 1 != 0;
        let pec = self.pec_on(xact);
        let e32b = AuxCtl(self.auxctl).is_set(AuxCtl::E32B);
        let i2c_en = self.hstcfg().is_set(HstCfg::I2C_EN);
        let spd = self.spd_protected(addr);
        let block = matches!(xact, I801_BLOCK_DATA | I801_BLOCK_PROC_CALL);
        let count_override = if block && e32b && (rd || xact == I801_BLOCK_PROC_CALL) {
            self.take_block_count()
        } else {
            None
        };
        let corrupt = self.faults.contains(&Fault::CorruptPec);
        let mut w = Wire {
            bus: &mut self.bus,
            crc: 0,
        };
        let mut n = 0usize;
        macro_rules! wr {
            ($b:expr) => {{
                n += 1;
                if !w.write($b) {
                    return (Outcome::Nak, n);
                }
            }};
        }
        macro_rules! start {
            ($read:expr) => {{
                n += 1;
                if !w.start(addr, $read) {
                    return (Outcome::Nak, n);
                }
            }};
        }
        // Write-direction transactions to a protected SPD are refused.
        let writes = !rd || matches!(xact, I801_PROC_CALL | I801_BLOCK_PROC_CALL);
        if spd && writes && xact != I801_QUICK {
            return (Outcome::Nak, 1);
        }
        let read_pec = |w: &mut Wire<'_>, n: &mut usize, corrupt: bool| -> Outcome {
            if !pec {
                return Outcome::Ok;
            }
            let want = w.crc;
            *n += 1;
            let got = w.bus.read() ^ u8::from(corrupt);
            if got == want {
                Outcome::Ok
            } else {
                Outcome::Pec
            }
        };
        let outcome = match xact {
            I801_QUICK => {
                start!(rd);
                Outcome::Ok
            }
            I801_BYTE => {
                if rd {
                    start!(true);
                    n += 1;
                    self.dat0 = w.read();
                    read_pec(&mut w, &mut n, corrupt)
                } else {
                    start!(false);
                    wr!(self.cmd);
                    if pec {
                        wr!(w.crc);
                    }
                    Outcome::Ok
                }
            }
            I801_BYTE_DATA | I801_WORD_DATA => {
                let word = xact == I801_WORD_DATA;
                start!(false);
                wr!(self.cmd);
                if rd {
                    start!(true);
                    n += 1;
                    self.dat0 = w.read();
                    if word {
                        n += 1;
                        self.dat1 = w.read();
                    }
                    read_pec(&mut w, &mut n, corrupt)
                } else {
                    wr!(self.dat0);
                    if word {
                        wr!(self.dat1);
                    }
                    if pec {
                        wr!(w.crc);
                    }
                    Outcome::Ok
                }
            }
            I801_PROC_CALL => {
                start!(false);
                wr!(self.cmd);
                wr!(self.dat0);
                wr!(self.dat1);
                start!(true);
                n += 2;
                self.dat0 = w.read();
                self.dat1 = w.read();
                read_pec(&mut w, &mut n, corrupt)
            }
            I801_BLOCK_DATA | I801_BLOCK_PROC_CALL if e32b => {
                let proc_call = xact == I801_BLOCK_PROC_CALL;
                start!(false);
                wr!(self.cmd);
                if !rd || proc_call {
                    let len = usize::from(self.dat0).min(32);
                    if !i2c_en {
                        wr!(self.dat0);
                    }
                    for &b in &self.blk[..len] {
                        wr!(b);
                    }
                    self.stats.max_buffer_bytes = self.stats.max_buffer_bytes.max(len as u64);
                }
                if rd || proc_call {
                    start!(true);
                    n += 1;
                    let raw = w.read();
                    let count = count_override.unwrap_or(raw);
                    self.dat0 = count;
                    let len = usize::from(count).min(32);
                    for slot in &mut self.blk[..len] {
                        n += 1;
                        *slot = w.read();
                    }
                    read_pec(&mut w, &mut n, corrupt)
                } else {
                    if pec {
                        wr!(w.crc);
                    }
                    Outcome::Ok
                }
            }
            _ => Outcome::Nak,
        };
        self.wire_crc = 0;
        (outcome, n)
    }

    /// `START`: run (or begin) the transaction in `SMB_CMD`.
    fn start(&mut self) {
        if self.busy() || !self.hstcfg().is_set(HstCfg::HST_EN) {
            return;
        }
        self.stats.started += 1;
        if self.hstcfg().is_set(HstCfg::I2C_EN) {
            self.stats.i2c_en_starts += 1;
        }
        self.sts |= HstSts(0).with(HstSts::HOST_BUSY, 1).0;
        if self.hang_fault().is_some() {
            self.run = Run::Hung;
            return;
        }
        let xact = self.cnt & 0x1c;
        let bt = self.cfg.byte_time;
        if self.take_arbitration() {
            self.run = Run::Done {
                at: self.now + bt,
                outcome: Outcome::Arbitration,
            };
            return;
        }
        let e32b = AuxCtl(self.auxctl).is_set(AuxCtl::E32B);
        let byte_mode = match xact {
            I801_I2C_BLOCK_DATA => true,
            I801_BLOCK_DATA => !e32b,
            _ => false,
        };
        if byte_mode {
            self.start_bytes(xact);
            return;
        }
        let (outcome, n) = self.run_now(xact);
        self.run = Run::Done {
            at: self.now + bt * u32::try_from(n.max(1)).unwrap_or(u32::MAX),
            outcome,
        };
    }

    /// Begin a byte-by-byte block: address phase, command, count, first
    /// byte; `BYTE_DONE` after it.
    fn start_bytes(&mut self, xact: u8) {
        let addr = self.add >> 1;
        let i2c_read = xact == I801_I2C_BLOCK_DATA;
        // I2C block read sends the command from DAT1 and always reads.
        let rd = i2c_read || self.add & 1 != 0;
        let i2c_en = self.hstcfg().is_set(HstCfg::I2C_EN);
        let pec = self.pec_on(xact);
        let bt = self.cfg.byte_time;
        let spd = self.spd_protected(addr);
        let count_override = if rd && !i2c_read {
            self.take_block_count()
        } else {
            None
        };
        let mut w = Wire {
            bus: &mut self.bus,
            crc: 0,
        };
        let nak = |m: &mut Self, n: u32| {
            m.run = Run::Done {
                at: m.now + bt * n,
                outcome: Outcome::Nak,
            };
        };
        if !w.start(addr, false) || (!rd && spd) {
            self.wire_crc = 0;
            nak(self, 1);
            return;
        }
        let cmd = if i2c_read { self.dat1 } else { self.cmd };
        if !w.write(cmd) {
            self.wire_crc = 0;
            nak(self, 2);
            return;
        }
        let mut st = Bbb {
            read: rd,
            remaining: None,
            last: false,
            waiting: true,
            pec,
        };
        if rd {
            if !w.start(addr, true) {
                self.wire_crc = 0;
                nak(self, 3);
                return;
            }
            if i2c_read {
                st.last = HstCnt(self.cnt).is_set(HstCnt::LAST_BYTE) && !self.cfg.qemu_last_byte;
                self.blkdat = w.read();
            } else {
                let raw = w.read();
                let count = count_override.unwrap_or(raw);
                self.dat0 = count;
                if count == 0 {
                    st.last = true;
                    st.remaining = Some(0);
                } else {
                    self.blkdat = w.read();
                    let left = usize::from(count) - 1;
                    st.remaining = Some(left);
                    st.last = left == 0;
                }
            }
        } else {
            let count = usize::from(self.dat0);
            if !i2c_en && !w.write(self.dat0) {
                self.wire_crc = 0;
                nak(self, 3);
                return;
            }
            if !w.write(self.blkdat) {
                self.wire_crc = 0;
                nak(self, 4);
                return;
            }
            let left = count.saturating_sub(1);
            st.remaining = Some(left);
            st.last = left == 0;
        }
        self.wire_crc = w.crc;
        self.run = Run::Bytes {
            at: self.now + bt * 4,
            st,
        };
    }

    /// The host cleared `BYTE_DONE`: move the next byte or finish.
    fn next_byte(&mut self, mut st: Bbb) {
        let bt = self.cfg.byte_time;
        if self.cfg.qemu_last_byte
            && st.read
            && st.remaining.is_none()
            && HstCnt(self.cnt).is_set(HstCnt::LAST_BYTE)
        {
            // pm_smbus: the final byte, NAK, STOP, INTR; no BYTE_DONE.
            self.blkdat = self.bus.read();
            self.wire_crc = 0;
            self.run = Run::Done {
                at: self.now + bt,
                outcome: Outcome::Ok,
            };
            return;
        }
        if st.last {
            // Finish: PEC, STOP, flag.
            let mut outcome = Outcome::Ok;
            if st.pec {
                let want = self.wire_crc;
                if st.read {
                    let got = self.bus.read() ^ u8::from(self.has(Fault::CorruptPec));
                    if got != want {
                        outcome = Outcome::Pec;
                    }
                } else if !self.bus.write(want) {
                    outcome = Outcome::Nak;
                }
            }
            self.wire_crc = 0;
            self.run = Run::Done {
                at: self.now + bt,
                outcome,
            };
            return;
        }
        let mut w = Wire {
            bus: &mut self.bus,
            crc: self.wire_crc,
        };
        if st.read {
            self.blkdat = w.read();
            match &mut st.remaining {
                Some(r) => {
                    *r -= 1;
                    st.last = *r == 0;
                }
                None => st.last = HstCnt(self.cnt).is_set(HstCnt::LAST_BYTE),
            }
        } else {
            if !w.write(self.blkdat) {
                self.wire_crc = 0;
                self.run = Run::Done {
                    at: self.now + bt,
                    outcome: Outcome::Nak,
                };
                return;
            }
            if let Some(r) = &mut st.remaining {
                *r = r.saturating_sub(1);
                st.last = *r == 0;
            }
        }
        self.wire_crc = w.crc;
        st.waiting = true;
        self.run = Run::Bytes {
            at: self.now + bt,
            st,
        };
    }

    fn kill(&mut self) {
        if !self.busy() || self.has(Fault::HangThroughKill) {
            return;
        }
        self.stats.killed += 1;
        self.bus.stop();
        self.wire_crc = 0;
        self.run = Run::Idle;
        self.sts = HstSts(self.sts)
            .without(HstSts::HOST_BUSY)
            .with(HstSts::FAILED, 1)
            .0;
    }

    fn reg_read(&mut self, off: usize) -> u8 {
        match off {
            o if o == SMBHSTSTS.offset => {
                let mut v = self.sts;
                if self.has(Fault::BusyIdle) {
                    v |= 1;
                }
                // INUSE_STS: the read that finds it clear sets it.
                self.sts |= HstSts(0).with(HstSts::INUSE_STS, 1).0;
                v
            }
            o if o == SMBHSTCNT.offset => {
                self.blk_idx = 0;
                HstCnt(self.cnt).without(HstCnt::START).0
            }
            o if o == SMBHSTCMD.offset => self.cmd,
            o if o == SMBHSTADD.offset => self.add,
            o if o == SMBHSTDAT0.offset => self.dat0,
            o if o == SMBHSTDAT1.offset => self.dat1,
            o if o == SMBBLKDAT.offset => {
                if AuxCtl(self.auxctl).is_set(AuxCtl::E32B) {
                    let v = self.blk[self.blk_idx % 32];
                    self.blk_idx = (self.blk_idx + 1) % 32;
                    v
                } else {
                    self.blkdat
                }
            }
            o if o == SMBPEC.offset => self.pec,
            o if o == SMBAUXSTS.offset => self.auxsts,
            o if o == SMBAUXCTL.offset => self.auxctl,
            o if o == SMBSLVSTS.offset => self.slvsts,
            o if o == SMBSLVCMD.offset => self.slvcmd,
            o if o == SMBNTFDADD.offset => self.ntfdadd,
            o if o == SMBNTFDDAT_LOW.offset => self.ntfddat as u8,
            o if o == SMBNTFDDAT_HIGH.offset => (self.ntfddat >> 8) as u8,
            _ => 0,
        }
    }

    fn reg_write(&mut self, off: usize, v: u8) {
        match off {
            o if o == SMBHSTSTS.offset => {
                let was_waiting = matches!(self.run, Run::Bytes { st, .. } if st.waiting)
                    && HstSts(self.sts).is_set(HstSts::BYTE_DONE);
                // Write 1 to clear every flag but HOST_BUSY.
                self.sts &= !(v & 0xfe);
                if was_waiting
                    && HstSts(v).is_set(HstSts::BYTE_DONE)
                    && let Run::Bytes { st, .. } = self.run
                {
                    let mut st = st;
                    st.waiting = false;
                    self.next_byte(st);
                }
            }
            o if o == SMBHSTCNT.offset => {
                let c = HstCnt(v);
                self.cnt = c.without(HstCnt::START).0;
                if c.is_set(HstCnt::KILL) {
                    self.kill();
                } else if c.is_set(HstCnt::START) {
                    self.start();
                }
            }
            o if o == SMBHSTCMD.offset => self.cmd = v,
            o if o == SMBHSTADD.offset => self.add = v,
            o if o == SMBHSTDAT0.offset => self.dat0 = v,
            o if o == SMBHSTDAT1.offset => self.dat1 = v,
            o if o == SMBBLKDAT.offset => {
                if AuxCtl(self.auxctl).is_set(AuxCtl::E32B) {
                    self.blk[self.blk_idx % 32] = v;
                    self.blk_idx = (self.blk_idx + 1) % 32;
                } else {
                    self.blkdat = v;
                }
            }
            o if o == SMBPEC.offset => self.pec = v,
            o if o == SMBAUXSTS.offset => self.auxsts &= !(v & 0x01),
            o if o == SMBAUXCTL.offset => self.auxctl = v & 0x03,
            o if o == SMBSLVSTS.offset => self.slvsts &= !(v & 0x01),
            o if o == SMBSLVCMD.offset => self.slvcmd = v & 0x07,
            _ => {}
        }
    }

    fn advance(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        loop {
            match self.run {
                Run::Done { at, outcome } if at <= now => self.finish(outcome),
                Run::Bytes { at, st } if at <= now && st.waiting => {
                    if HstSts(self.sts).is_set(HstSts::BYTE_DONE) {
                        // Still waiting for the host to clear it.
                        return None;
                    }
                    self.byte_done();
                    return None;
                }
                Run::Done { at, .. } | Run::Bytes { at, .. } => return Some(at),
                Run::Idle | Run::Hung => return None,
            }
        }
    }
}

impl Device for I801Model {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        assert_eq!(
            width,
            Width::W8,
            "i801 registers are bytes (offset {offset:#x})"
        );
        u64::from(self.reg_read(offset))
    }

    fn mmio_write(&mut self, _cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        assert_eq!(
            width,
            Width::W8,
            "i801 registers are bytes (offset {offset:#x})"
        );
        self.reg_write(offset, value as u8);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        let a = self.advance(now);
        let b = self.bus.tick(now);
        match (a, b) {
            (Some(x), Some(y)) => Some(x.min(y)),
            (x, y) => x.or(y),
        }
    }

    fn irq_asserted(&self) -> bool {
        let notify = SlvSts(self.slvsts).is_set(SlvSts::HST_NTFY_STS)
            && SlvCmd(self.slvcmd).is_set(SlvCmd::HST_NTFY_INTREN);
        let done = HstCnt(self.cnt).is_set(HstCnt::INTREN) && self.sts & 0x9e != 0;
        notify || done
    }
}

/// The model's configuration space as a [`PciConfig`], for the driver's
/// `Controller` (which owns one) and `Config::for_pci_config`.
#[derive(Clone)]
pub struct SimPci(pub Sim<I801Model>);

impl PciConfig for SimPci {
    fn read32(&self, offset: u16) -> u32 {
        self.0.with_device(|d, _| d.config_read32(offset))
    }
    fn write32(&self, offset: u16, value: u32) {
        self.0.with_device(|d, _| d.config_write32(offset, value));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc8_matches_the_smbus_check_value() {
        let c = b"123456789".iter().fold(0, |c, &b| crc8(c, b));
        assert_eq!(c, 0xf4);
    }

    #[test]
    fn byte_data_read_over_the_wire() {
        let mut m = I801Model::q35();
        m.bus_mut()
            .target_mut::<Eeprom>(Addr::new(0x50))
            .unwrap()
            .data[0x10] = 0x5a;
        let mut bus = Ctx::default();
        m.mmio_write(&mut bus, SMBHSTADD.offset, Width::W8, 0xa1);
        m.mmio_write(&mut bus, SMBHSTCMD.offset, Width::W8, 0x10);
        m.mmio_write(&mut bus, SMBHSTCNT.offset, Width::W8, 0x48);
        assert_eq!(m.status() & 1, 1);
        let next = m.tick(bus.at(Instant::ZERO)).unwrap();
        m.tick(bus.at(next));
        assert_eq!(m.status() & 0x03, 0x02);
        assert_eq!(m.mmio_read(&mut bus, SMBHSTDAT0.offset, Width::W8), 0x5a);
    }
}
