//! # halos-i2c-designware-model
//!
//! A Synopsys DesignWare `DW_apb_i2c` controller in master mode,
//! implementing [`sim::Device`], with a [`i2c_model::TargetBus`]
//! behind it:
//!
//! * the register file of the databook as Linux names it (decoded with
//!   `i2c_designware::regs`): `IC_CON`/`IC_TAR`/the SCL counts
//!   writable only while disabled, `IC_ENABLE` with `ABORT` and
//!   `SDA_STUCK_RECOVERY_ENABLE`, `IC_ENABLE_STATUS`, `IC_STATUS`, the
//!   FIFO levels, `IC_COMP_PARAM_1`/`VERSION`/`TYPE`;
//! * TX and RX FIFOs of the configured depths: `DATA_CMD` writes push
//!   commands (`TX_OVER` when full, dropped while an abort is
//!   uncleared), reads pop bytes (`RX_UNDER` when empty);
//! * the master state machine executing the TX FIFO on the target bus,
//!   one bus action per byte time (computed from the programmed SCL
//!   counts and the input clock): START + address with the first
//!   command's direction, a repeated START on a `RESTART` bit or a
//!   direction change, data bytes written or read, STOP on a `STOP` bit;
//!   with an empty FIFO and no STOP it holds the bus (`MST_ON_HOLD`,
//!   `MASTER_HOLD_TX_FIFO_EMPTY`) when `emptyfifo_hold_master`, else it
//!   sends STOP;
//! * `TX_ABRT` with the right `IC_TX_ABRT_SOURCE` bits (7-bit/10-bit
//!   address NOACK, data NOACK, arbitration lost, user abort, SDA stuck
//!   at low) and the flushed-command count, the TX FIFO held flushed
//!   until `IC_CLR_TX_ABRT`, a STOP after every abort;
//! * level interrupts `RX_FULL` (RX level above `IC_RX_TL`) and
//!   `TX_EMPTY` (TX level at or below `IC_TX_TL`), latched `STOP_DET`,
//!   `START_DET`, `TX_ABRT`, `RX_OVER`, `RX_UNDER`, `TX_OVER`,
//!   `ACTIVITY`, each cleared by reading its `IC_CLR_*` register (and all
//!   of them by `IC_CLR_INTR`); `INTR_STAT = RAW_INTR_STAT & INTR_MASK`
//!   and the interrupt line;
//! * a controller that cannot be disabled while it holds the bus (the
//!   reason Linux's `__i2c_dw_disable` aborts first).
//!
//! Faults ([`Fault`]): a NAK on the next address or after `n` data bytes,
//! arbitration lost `n` times, SDA stuck low (recoverable by the
//! controller's bus clear or not), clock stretching on every byte, a
//! target that holds SCL forever (until [`DesignWareModel::release_scl`],
//! the caller's GPIO recovery), a master that stays active after STOP,
//! another master keeping the bus busy, and [`DesignWareModel::vanish`].
//!
//! The bus is exposed ([`DesignWareModel::bus_mut`], [`DesignWareModel::with`])
//! so any [`i2c_model::Target`] (an EEPROM, an I2C-HID device model)
//! can sit behind the controller.
//!
//! Behaviour is written here from the databook, independently of the
//! driver; only the register layout is shared.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;
use std::time::Duration;

use hw::Instant;
use i2c::Addr;
use i2c_designware::regs::{
    self, ABRT_7B_ADDR_NOACK, ABRT_10ADDR1_NOACK, ABRT_SDA_STUCK_AT_LOW, ABRT_TXDATA_NOACK,
    ABRT_USER_ABRT, ARB_LOST, COMP_TYPE_VALUE, Con, DataCmd, Enable, TX_FLUSH_CNT_SHIFT, Tar,
};
use i2c_model::{Target, TargetBus};
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// What the controller is and how it was synthesised.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `IC_TX_BUFFER_DEPTH` (2..=256).
    pub tx_fifo_depth: u32,
    /// `IC_RX_BUFFER_DEPTH` (2..=256).
    pub rx_fifo_depth: u32,
    /// The input clock `ic_clk` in kHz (sets the byte time with the
    /// programmed counts).
    pub ic_clk_khz: u32,
    /// `IC_COMP_VERSION`.
    pub comp_version: u32,
    /// `IC_COMP_TYPE` (set to a byte-swapped or 16-bit value to exercise
    /// the driver's access-mode detection).
    pub comp_type: u32,
    /// `IC_MAX_SPEED_MODE`: 1 standard, 2 fast, 3 high.
    pub max_speed_mode: u32,
    /// Is `IC_COMP_PARAM_1` implemented (`ADD_ENCODED_PARAMS`)? If not it
    /// reads 0.
    pub comp_param_1: bool,
    /// The firmware left `IC_CON.BUS_CLEAR_CTRL` set, and the controller
    /// has the SDA-stuck recovery.
    pub bus_clear: bool,
    /// `IC_EMPTYFIFO_HOLD_MASTER_EN`: hold the bus on an empty TX FIFO.
    pub emptyfifo_hold_master: bool,
    /// Is `IC_ENABLE_STATUS` implemented? If not it reads 0.
    pub enable_status: bool,
    /// Reset value of `IC_SDA_HOLD`.
    pub sda_hold_reset: u32,
    /// Reset values of SS/FS/HS HCNT/LCNT (the databook's defaults).
    pub counts_reset: [u32; 6],
    /// Firmware left the controller enabled at handoff.
    pub enabled_at_reset: bool,
}

impl Default for ModelConfig {
    /// An Intel LPSS-like instance: 64-entry FIFOs, 133 MHz, version
    /// 2.01a, high speed capable, IC_ENABLE_STATUS implemented, holds the
    /// bus on an empty FIFO.
    fn default() -> Self {
        Self {
            tx_fifo_depth: 64,
            rx_fifo_depth: 64,
            ic_clk_khz: 133_000,
            comp_version: 0x3230_312a,
            comp_type: COMP_TYPE_VALUE,
            max_speed_mode: 3,
            comp_param_1: true,
            bus_clear: false,
            emptyfifo_hold_master: true,
            enable_status: true,
            sda_hold_reset: 0x1,
            counts_reset: [0x190, 0x1d6, 0x3c, 0x82, 0x6, 0x10],
            enabled_at_reset: false,
        }
    }
}

impl ModelConfig {
    /// `IC_COMP_PARAM_1` for this configuration.
    #[must_use]
    pub fn param1(&self) -> u32 {
        if !self.comp_param_1 {
            return 0;
        }
        ((self.tx_fifo_depth - 1) << 16)
            | ((self.rx_fifo_depth - 1) << 8)
            | (1 << 7)
            | (self.max_speed_mode << 2)
            | 2
    }
}

/// A fault to inject. One-shot faults clear themselves when they fire;
/// the rest stay until [`DesignWareModel::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next address phase is not acknowledged, whatever is there.
    NakAddress,
    /// The addressed target NAKs the data byte that follows `after` ACKed
    /// ones (one-shot).
    NakData {
        /// Data bytes ACKed first.
        after: u32,
    },
    /// The next `times` START conditions lose arbitration to another master.
    ArbitrationLost {
        /// How many STARTs lose.
        times: u32,
    },
    /// SDA held low: every START fails (`ABRT_SDA_STUCK_AT_LOW` with
    /// `BUS_CLEAR_CTRL`, arbitration lost without) until a bus clear
    /// releases it, if `recoverable`.
    SdaStuck {
        /// Does `SDA_STUCK_RECOVERY_ENABLE` release it?
        recoverable: bool,
    },
    /// Every byte takes this much longer (clock stretching).
    Stretch(Duration),
    /// The next START's target holds SCL low forever: the master stays
    /// active and makes no progress until `ABORT` (one-shot).
    Hang,
    /// `MASTER_ACTIVITY` stays set after every STOP (the "controller
    /// active after xfer" erratum).
    StuckActive,
    /// Another master keeps the bus busy: `IC_STATUS.ACTIVITY` stays set.
    BusBusy,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// START conditions (including repeated).
    pub starts: u64,
    /// STOP conditions.
    pub stops: u64,
    /// Data bytes written to targets.
    pub bytes_written: u64,
    /// Data bytes read from targets.
    pub bytes_read: u64,
    /// `TX_ABRT`s raised.
    pub aborts: u64,
    /// Writes to `DATA_CMD` past the TX FIFO depth (`TX_OVER`).
    pub tx_overflows: u64,
    /// Bytes lost to a full RX FIFO (`RX_OVER`).
    pub rx_overflows: u64,
    /// Reads of an empty RX FIFO (`RX_UNDER`).
    pub rx_underflows: u64,
    /// Writes to a register that is read-only while enabled, made while enabled.
    pub ignored_writes: u64,
    /// Highest TX FIFO level seen.
    pub max_tx_level: u32,
    /// SDA-stuck recoveries run.
    pub bus_clears: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Master {
    Idle,
    /// On the bus, last address phase in direction `read`.
    Active {
        read: bool,
    },
    /// Holding SCL low with an empty TX FIFO.
    Hold {
        read: bool,
    },
}

/// Latched interrupt bits (cleared by `IC_CLR_*`).
const LATCHED: u32 = regs::INTR_RX_UNDER
    | regs::INTR_RX_OVER
    | regs::INTR_TX_OVER
    | regs::INTR_TX_ABRT
    | regs::INTR_ACTIVITY
    | regs::INTR_STOP_DET
    | regs::INTR_START_DET
    | regs::INTR_RESTART_DET;

/// The controller model.
#[derive(Debug)]
pub struct DesignWareModel {
    cfg: ModelConfig,
    bus: TargetBus,
    con: Con,
    tar: Tar,
    sar: u32,
    counts: [u32; 6],
    intr_mask: u32,
    rx_tl: u32,
    tx_tl: u32,
    sda_hold: u32,
    smbus_mask: u32,
    /// `IC_ENABLE[0]` as written.
    enable_reg: bool,
    /// `IC_ENABLE_STATUS.IC_EN`: what the controller actually is.
    ic_en: bool,
    tx: VecDeque<u32>,
    rx: VecDeque<u8>,
    latched: u32,
    abort_source: u32,
    tx_flush_hold: bool,
    master: Master,
    hung: bool,
    stuck_active: bool,
    step_due: Option<Instant>,
    presence: Presence,
    faults: Vec<Fault>,
    sda_stuck: Option<bool>,
    sda_not_recovered: bool,
    data_acked: u32,
    stats: Stats,
}

impl DesignWareModel {
    /// A controller at reset with an empty bus.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut con = Con(0)
            .with(Con::MASTER, 1)
            .with(Con::SPEED, 2)
            .with(Con::RESTART_EN, 1)
            .with(Con::SLAVE_DISABLE, 1);
        if cfg.bus_clear {
            con = con.with(Con::BUS_CLEAR_CTRL, 1);
        }
        let en = cfg.enabled_at_reset;
        Self {
            counts: cfg.counts_reset,
            sda_hold: cfg.sda_hold_reset,
            bus: TargetBus::new(),
            con,
            tar: Tar(0x55),
            sar: 0x55,
            intr_mask: 0x8ff,
            rx_tl: 0,
            tx_tl: 0,
            smbus_mask: 0,
            enable_reg: en,
            ic_en: en,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            latched: 0,
            abort_source: 0,
            tx_flush_hold: false,
            master: Master::Idle,
            hung: false,
            stuck_active: false,
            step_due: None,
            presence: Presence::new(regs::REGS_LEN),
            faults: Vec::new(),
            sda_stuck: None,
            sda_not_recovered: false,
            data_acked: 0,
            stats: Stats::default(),
            cfg,
        }
    }

    /// With `target` at `addr` on the bus.
    #[must_use]
    pub fn with(mut self, addr: Addr, target: impl Target) -> Self {
        self.bus.attach(addr, target);
        self
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// The bus behind the controller (attach targets, read events).
    #[must_use]
    pub fn bus(&self) -> &TargetBus {
        &self.bus
    }

    /// The bus, mutably.
    pub fn bus_mut(&mut self) -> &mut TargetBus {
        &mut self.bus
    }

    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        if let Fault::SdaStuck { recoverable } = f {
            self.sda_stuck = Some(recoverable);
        } else {
            self.faults.push(f);
        }
    }

    /// Drop every fault (an SDA still stuck stays stuck).
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }

    /// The hung target lets SCL go (what the caller's GPIO recovery,
    /// nine clocks and a STOP, achieves): the master abandons the transfer.
    pub fn release_scl(&mut self) {
        if self.hung {
            self.hung = false;
            self.tx.clear();
            self.stop();
            self.settle_enable();
        }
    }

    /// Release a stuck SDA (what a GPIO recovery would do).
    pub fn release_sda(&mut self) {
        self.sda_stuck = None;
        self.sda_not_recovered = false;
    }

    /// Leave the bus: every register reads all ones, writes are dropped.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Is the controller enabled (`IC_ENABLE_STATUS.IC_EN`)?
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.ic_en
    }

    /// Is the master on the bus (between START and STOP)?
    #[must_use]
    pub fn is_master_active(&self) -> bool {
        self.master != Master::Idle
    }

    /// The SCL frequency the programmed counts give at the current speed,
    /// in Hz: `ic_clk / ((HCNT + 3) + (LCNT + 1))` ignoring the fall
    /// times the counts already absorb.
    #[must_use]
    pub fn scl_hz(&self) -> u64 {
        let (h, l) = match self.con.get(Con::SPEED) {
            1 => (self.counts[0], self.counts[1]),
            3 => (self.counts[4], self.counts[5]),
            _ => (self.counts[2], self.counts[3]),
        };
        let cycles = u64::from(h & 0xffff) + 3 + u64::from(l & 0xffff) + 1;
        u64::from(self.cfg.ic_clk_khz) * 1000 / cycles.max(1)
    }

    /// Time for one bus action (nine SCL periods), plus stretching.
    fn byte_time(&self) -> Duration {
        let hz = self.scl_hz().clamp(10_000, 5_000_000);
        let mut d = Duration::from_nanos(9 * 1_000_000_000 / hz);
        for f in &self.faults {
            if let Fault::Stretch(s) = f {
                d += *s;
            }
        }
        d
    }

    fn take_fault(&mut self, pred: impl Fn(&Fault) -> bool) -> Option<Fault> {
        let i = self.faults.iter().position(pred)?;
        Some(self.faults.remove(i))
    }

    fn addr(&self) -> Addr {
        let raw = self.tar.get(Tar::ADDR);
        if self.tar.is_set(Tar::TENBITADDR_MASTER) || self.con.is_set(Con::TENBITADDR_MASTER) {
            Addr::ten(raw as u16).expect("10 bits")
        } else {
            Addr::seven((raw & 0x7f) as u8).expect("7 bits")
        }
    }

    fn ten_bit(&self) -> bool {
        self.tar.is_set(Tar::TENBITADDR_MASTER) || self.con.is_set(Con::TENBITADDR_MASTER)
    }

    fn status(&self) -> u32 {
        let depth = self.cfg.tx_fifo_depth as usize;
        let mut s = 0;
        let mst = self.master != Master::Idle || self.stuck_active;
        if mst || (self.ic_en && !self.tx.is_empty()) || self.faults.contains(&Fault::BusBusy) {
            s |= 1;
        }
        if self.tx.len() < depth {
            s |= 1 << 1;
        }
        if self.tx.is_empty() {
            s |= 1 << 2;
        }
        if !self.rx.is_empty() {
            s |= 1 << 3;
        }
        if self.rx.len() == self.cfg.rx_fifo_depth as usize {
            s |= 1 << 4;
        }
        if mst {
            s |= 1 << 5;
        }
        if matches!(self.master, Master::Hold { .. }) {
            s |= 1 << 7;
        }
        if self.sda_not_recovered {
            s |= 1 << 11;
        }
        s
    }

    /// `IC_RAW_INTR_STAT`.
    #[must_use]
    pub fn raw_intr(&self) -> u32 {
        let mut r = self.latched;
        if self.ic_en {
            if self.rx.len() as u32 > self.rx_tl {
                r |= regs::INTR_RX_FULL;
            }
            if self.tx.len() as u32 <= self.tx_tl {
                r |= regs::INTR_TX_EMPTY;
            }
        }
        if matches!(self.master, Master::Hold { .. }) {
            r |= regs::INTR_MST_ON_HOLD;
        }
        r
    }

    /// Raise `TX_ABRT` with `source`, flush the TX FIFO and hold it
    /// flushed, send STOP if on the bus.
    fn abort(&mut self, source: u32) {
        let flushed = self.tx.len() as u32;
        self.tx.clear();
        self.abort_source |= (1 << source) | (flushed << TX_FLUSH_CNT_SHIFT);
        self.latched |= regs::INTR_TX_ABRT;
        self.tx_flush_hold = true;
        self.stats.aborts += 1;
        self.hung = false;
        self.stop();
    }

    fn stop(&mut self) {
        if self.master != Master::Idle {
            self.bus.stop();
            self.stats.stops += 1;
            self.latched |= regs::INTR_STOP_DET;
            if self.faults.contains(&Fault::StuckActive) {
                self.stuck_active = true;
            }
        }
        self.master = Master::Idle;
    }

    /// An address phase (START or repeated START) in direction `read`.
    /// Returns false if the transfer aborted.
    fn address(&mut self, read: bool) -> bool {
        self.stats.starts += 1;
        self.latched |= regs::INTR_START_DET | regs::INTR_ACTIVITY;
        if self.sda_stuck.is_some() {
            self.master = Master::Active { read };
            self.abort(if self.con.is_set(Con::BUS_CLEAR_CTRL) {
                ABRT_SDA_STUCK_AT_LOW
            } else {
                ARB_LOST
            });
            return false;
        }
        if let Some(i) = self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::ArbitrationLost { .. }))
        {
            if let Fault::ArbitrationLost { times } = &mut self.faults[i] {
                *times -= 1;
                if *times == 0 {
                    self.faults.remove(i);
                }
            }
            // Another master won: nothing of ours reaches the targets.
            self.master = Master::Idle;
            self.abort(ARB_LOST);
            return false;
        }
        if self.take_fault(|f| *f == Fault::Hang).is_some() {
            self.master = Master::Active { read };
            self.hung = true;
            return false;
        }
        let nak = self.take_fault(|f| *f == Fault::NakAddress).is_some();
        let ack = !nak && self.bus.start(self.addr(), read);
        self.master = Master::Active { read };
        self.data_acked = 0;
        if !ack {
            self.abort(if self.ten_bit() {
                ABRT_10ADDR1_NOACK
            } else {
                ABRT_7B_ADDR_NOACK
            });
            return false;
        }
        true
    }

    /// One bus action, if there is one to take.
    fn step(&mut self) {
        if !self.ic_en || self.hung {
            return;
        }
        match self.master {
            Master::Idle => {
                let Some(&cmd) = self.tx.front() else { return };
                let read = DataCmd(cmd).is_set(DataCmd::CMD);
                if self.address(read) {
                    // The RESTART bit of a first command is satisfied by the START.
                    if let Some(c) = self.tx.front_mut() {
                        *c &= !regs::DATA_CMD_RESTART;
                    }
                }
            }
            Master::Active { read } | Master::Hold { read } => {
                let Some(&cmd) = self.tx.front() else {
                    if self.cfg.emptyfifo_hold_master {
                        self.master = Master::Hold { read };
                    } else {
                        self.stop();
                    }
                    return;
                };
                let c = DataCmd(cmd);
                let cmd_read = c.is_set(DataCmd::CMD);
                if c.is_set(DataCmd::RESTART) || cmd_read != read {
                    self.latched |= regs::INTR_RESTART_DET;
                    if self.address(cmd_read)
                        && let Some(f) = self.tx.front_mut()
                    {
                        *f &= !regs::DATA_CMD_RESTART;
                    }
                    return;
                }
                self.tx.pop_front();
                self.master = Master::Active { read };
                if cmd_read {
                    let b = self.bus.read();
                    self.stats.bytes_read += 1;
                    if self.rx.len() >= self.cfg.rx_fifo_depth as usize {
                        self.latched |= regs::INTR_RX_OVER;
                        self.stats.rx_overflows += 1;
                    } else {
                        self.rx.push_back(b);
                    }
                } else {
                    let byte = c.get(DataCmd::DAT) as u8;
                    let nak = match self
                        .faults
                        .iter()
                        .position(|f| matches!(f, Fault::NakData { .. }))
                    {
                        Some(i) => {
                            let Fault::NakData { after } = self.faults[i] else {
                                unreachable!()
                            };
                            if self.data_acked >= after {
                                self.faults.remove(i);
                                true
                            } else {
                                false
                            }
                        }
                        None => false,
                    };
                    // An injected NAK: the target refuses the byte.
                    let ack = !nak && self.bus.write(byte);
                    self.stats.bytes_written += 1;
                    if !ack {
                        self.abort(ABRT_TXDATA_NOACK);
                        return;
                    }
                    self.data_acked += 1;
                }
                if c.is_set(DataCmd::STOP) {
                    self.stop();
                } else if self.tx.is_empty() {
                    if self.cfg.emptyfifo_hold_master {
                        self.master = Master::Hold { read };
                    } else {
                        self.stop();
                    }
                }
            }
        }
    }

    /// Is there a bus action to take?
    fn has_work(&self) -> bool {
        self.ic_en && !self.hung && self.presence.is_present() && !self.tx.is_empty()
    }

    /// `IC_ENABLE` written.
    fn write_enable(&mut self, v: Enable) {
        if v.is_set(Enable::ENABLE) && v.is_set(Enable::ABORT) && self.ic_en {
            // User abort: always completes (the target lets go).
            if self.master != Master::Idle || !self.tx.is_empty() {
                self.abort(ABRT_USER_ABRT);
            }
            self.hung = false;
            self.master = Master::Idle;
        }
        if v.is_set(Enable::SDA_STUCK_RECOVERY_ENABLE) && self.con.is_set(Con::BUS_CLEAR_CTRL) {
            self.stats.bus_clears += 1;
            match self.sda_stuck {
                Some(true) => {
                    self.sda_stuck = None;
                    self.sda_not_recovered = false;
                }
                Some(false) => self.sda_not_recovered = true,
                None => self.sda_not_recovered = false,
            }
        }
        self.enable_reg = v.is_set(Enable::ENABLE);
        self.settle_enable();
    }

    /// Follow `IC_ENABLE[0]` unless the master holds the bus.
    fn settle_enable(&mut self) {
        if self.enable_reg == self.ic_en {
            return;
        }
        if self.enable_reg {
            self.ic_en = true;
            self.stuck_active = false;
            return;
        }
        match self.master {
            // A held or hung bus keeps the controller enabled until aborted.
            Master::Hold { .. } => {}
            Master::Active { .. } if self.hung => {}
            _ => {
                self.stop();
                self.tx.clear();
                self.rx.clear();
                self.tx_flush_hold = false;
                self.ic_en = false;
                self.stuck_active = false;
            }
        }
    }

    fn clear(&mut self, bits: u32) -> u32 {
        let was = u32::from(self.latched & bits != 0);
        self.latched &= !bits;
        was
    }
}

impl DwordRegs for DesignWareModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        if let Some(v) = self.presence.guard(offset, Width::W32) {
            return v as u32;
        }
        match offset {
            o if o == regs::IC_CON.offset => self.con.0,
            o if o == regs::IC_TAR.offset => self.tar.0,
            o if o == regs::IC_SAR.offset => self.sar,
            o if o == regs::IC_DATA_CMD.offset => {
                if let Some(b) = self.rx.pop_front() {
                    u32::from(b)
                } else {
                    self.latched |= regs::INTR_RX_UNDER;
                    self.stats.rx_underflows += 1;
                    0
                }
            }
            0x14..=0x28 => self.counts[(offset - 0x14) / 4],
            o if o == regs::IC_INTR_STAT.offset => self.raw_intr() & self.intr_mask,
            o if o == regs::IC_INTR_MASK.offset => self.intr_mask,
            o if o == regs::IC_RAW_INTR_STAT.offset => self.raw_intr(),
            o if o == regs::IC_RX_TL.offset => self.rx_tl,
            o if o == regs::IC_TX_TL.offset => self.tx_tl,
            o if o == regs::IC_CLR_INTR.offset => {
                self.abort_source = 0;
                self.tx_flush_hold = false;
                self.clear(LATCHED)
            }
            o if o == regs::IC_CLR_RX_UNDER.offset => self.clear(regs::INTR_RX_UNDER),
            o if o == regs::IC_CLR_RX_OVER.offset => self.clear(regs::INTR_RX_OVER),
            o if o == regs::IC_CLR_TX_OVER.offset => self.clear(regs::INTR_TX_OVER),
            o if o == regs::IC_CLR_RD_REQ.offset => 0,
            o if o == regs::IC_CLR_TX_ABRT.offset => {
                self.abort_source = 0;
                self.tx_flush_hold = false;
                self.clear(regs::INTR_TX_ABRT)
            }
            o if o == regs::IC_CLR_RX_DONE.offset => 0,
            o if o == regs::IC_CLR_ACTIVITY.offset => self.clear(regs::INTR_ACTIVITY),
            o if o == regs::IC_CLR_STOP_DET.offset => self.clear(regs::INTR_STOP_DET),
            o if o == regs::IC_CLR_START_DET.offset => self.clear(regs::INTR_START_DET),
            o if o == regs::IC_CLR_GEN_CALL.offset => 0,
            o if o == regs::IC_CLR_RESTART_DET.offset => self.clear(regs::INTR_RESTART_DET),
            o if o == regs::IC_ENABLE.offset => u32::from(self.enable_reg),
            o if o == regs::IC_STATUS.offset => self.status(),
            o if o == regs::IC_TXFLR.offset => self.tx.len() as u32,
            o if o == regs::IC_RXFLR.offset => self.rx.len() as u32,
            o if o == regs::IC_SDA_HOLD.offset => self.sda_hold,
            o if o == regs::IC_TX_ABRT_SOURCE.offset => self.abort_source,
            o if o == regs::IC_ENABLE_STATUS.offset => {
                u32::from(self.cfg.enable_status && self.ic_en)
            }
            o if o == regs::IC_SMBUS_INTR_MASK.offset => self.smbus_mask,
            o if o == regs::IC_COMP_PARAM_1.offset => self.cfg.param1(),
            o if o == regs::IC_COMP_VERSION.offset => self.cfg.comp_version,
            o if o == regs::IC_COMP_TYPE.offset => self.cfg.comp_type,
            _ => 0,
        }
    }

    fn write_dword(&mut self, _cx: &mut Ctx, offset: usize, value: u32) {
        if !self.presence.accepts(offset, Width::W32) {
            return;
        }
        let locked = self.ic_en;
        match offset {
            o if o == regs::IC_CON.offset
                || o == regs::IC_TAR.offset
                || o == regs::IC_SAR.offset
                || (0x14..=0x28).contains(&o) =>
            {
                if locked {
                    self.stats.ignored_writes += 1;
                    return;
                }
                match o {
                    0x00 => self.con = Con(value & 0xfff),
                    0x04 => self.tar = Tar(value & 0x1fff),
                    0x08 => self.sar = value & 0x3ff,
                    _ => self.counts[(o - 0x14) / 4] = value & 0xffff,
                }
            }
            o if o == regs::IC_DATA_CMD.offset => {
                if !self.ic_en || self.tx_flush_hold {
                    return;
                }
                if self.tx.len() >= self.cfg.tx_fifo_depth as usize {
                    self.latched |= regs::INTR_TX_OVER;
                    self.stats.tx_overflows += 1;
                    return;
                }
                self.tx.push_back(value & 0x7ff);
                self.stats.max_tx_level = self.stats.max_tx_level.max(self.tx.len() as u32);
                if let Master::Hold { read } = self.master {
                    self.master = Master::Active { read };
                }
            }
            o if o == regs::IC_INTR_MASK.offset => self.intr_mask = value & 0x7fff,
            o if o == regs::IC_RX_TL.offset => {
                self.rx_tl = value.min(self.cfg.rx_fifo_depth - 1);
            }
            o if o == regs::IC_TX_TL.offset => {
                self.tx_tl = value.min(self.cfg.tx_fifo_depth - 1);
            }
            o if o == regs::IC_ENABLE.offset => self.write_enable(Enable(value)),
            o if o == regs::IC_SDA_HOLD.offset => self.sda_hold = value & 0x00ff_ffff,
            o if o == regs::IC_SMBUS_INTR_MASK.offset => self.smbus_mask = value,
            _ => {}
        }
    }
}

impl Device for DesignWareModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        let targets = self.bus.tick(now);
        loop {
            if !self.has_work() {
                // An idle master with an empty FIFO decides to hold or stop
                // right away; nothing timed is pending.
                if self.ic_en
                    && !self.hung
                    && matches!(self.master, Master::Active { .. })
                    && self.tx.is_empty()
                {
                    self.step();
                }
                self.step_due = None;
                break;
            }
            let due = *self.step_due.get_or_insert(now + self.byte_time());
            if due > now {
                break;
            }
            self.step();
            self.step_due = self.has_work().then(|| due + self.byte_time());
        }
        match (self.step_due, targets) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.ic_en && self.raw_intr() & self.intr_mask != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use i2c_model::Eeprom;

    fn mem() -> Ctx {
        Ctx::new(BusAddr(0))
    }

    #[test]
    fn executes_a_write_and_a_read() {
        let a = Addr::new(0x50);
        let mut m = DesignWareModel::new(ModelConfig::default()).with(a, Eeprom::from_fn(|i| i));
        let mut b = mem();
        assert_eq!(m.read_dword(&mut b, 0xfc), COMP_TYPE_VALUE);
        assert_eq!(m.read_dword(&mut b, 0xf4) >> 16 & 0xff, 63);
        m.write_dword(&mut b, 0x04, 0x50);
        m.write_dword(&mut b, 0x6c, 1);
        m.write_dword(&mut b, 0x10, 0x05);
        m.write_dword(&mut b, 0x10, 0x100);
        m.write_dword(&mut b, 0x10, 0x100 | 0x200);
        let mut now = Instant::ZERO;
        for _ in 0..10 {
            now = m.tick(b.at(now)).unwrap_or(now);
        }
        assert_eq!(m.read_dword(&mut b, 0x78), 2);
        assert_eq!(m.read_dword(&mut b, 0x10), 5);
        assert_eq!(m.read_dword(&mut b, 0x10), 6);
        assert_ne!(m.raw_intr() & regs::INTR_STOP_DET, 0);
        assert_eq!(m.stats().starts, 2);
        assert!(!m.is_master_active());
        // Nothing at 0x51: 7-bit address NOACK.
        m.write_dword(&mut b, 0x6c, 0);
        m.write_dword(&mut b, 0x04, 0x51);
        m.write_dword(&mut b, 0x6c, 1);
        m.write_dword(&mut b, 0x10, 0x200);
        for _ in 0..4 {
            now = m.tick(b.at(now)).unwrap_or(now);
        }
        assert_eq!(m.read_dword(&mut b, 0x80), 1 | (1 << TX_FLUSH_CNT_SHIFT));
        assert_eq!(m.read_dword(&mut b, 0x54), 1);
        assert_eq!(m.read_dword(&mut b, 0x80), 0);
    }

    #[test]
    fn hold_blocks_disable_until_abort() {
        let a = Addr::new(0x50);
        let mut m = DesignWareModel::new(ModelConfig::default()).with(a, Eeprom::default());
        let mut b = mem();
        m.write_dword(&mut b, 0x04, 0x50);
        m.write_dword(&mut b, 0x6c, 1);
        m.write_dword(&mut b, 0x10, 0x01);
        let mut now = Instant::ZERO;
        for _ in 0..4 {
            now = m.tick(b.at(now)).unwrap_or(now);
        }
        assert_ne!(m.raw_intr() & regs::INTR_MST_ON_HOLD, 0);
        m.write_dword(&mut b, 0x6c, 0);
        assert_eq!(m.read_dword(&mut b, 0x9c), 1);
        m.write_dword(&mut b, 0x6c, 1);
        m.write_dword(&mut b, 0x6c, 3);
        assert_eq!(m.read_dword(&mut b, 0x80), 1 << ABRT_USER_ABRT);
        m.write_dword(&mut b, 0x6c, 0);
        assert_eq!(m.read_dword(&mut b, 0x9c), 0);
        m.vanish();
        assert_eq!(m.read_dword(&mut b, 0x70), u32::MAX);
    }
}
