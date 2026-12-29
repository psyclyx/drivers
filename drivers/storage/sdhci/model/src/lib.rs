//! # halos-sdhci-model
//!
//! A software SD Host Controller (SD Host Controller Simplified
//! Specification v4.20, one slot) with an SD card or an eMMC device behind
//! it, implementing [`sim::Device`] for testing `halos-sdhci`.
//!
//! [`MsmModel`] wraps this standard slot with an SDCC v5 register bank,
//! external power and clock requests, training, DDR calibration and an
//! optional inline engine on the [`cqhci`] queue.
//!
//! The standard register file is byte addressed as the spec defines it (8-, 16- and
//! 32-bit registers packed into dwords, `COMMAND` sharing a dword with
//! `TRANSFER_MODE`, `SOFTWARE_RESET` with `CLOCK_CONTROL`), so a narrow
//! write touches exactly the byte lanes it names: the model receives the
//! bytes, applies write-1-to-clear and read-only rules per lane, and fires
//! a command when the `COMMAND` index byte is written. It does not use
//! `DwordRegs`, whose read-merge-write would replay the shared bytes.
//!
//! Behaviour:
//!
//! * a command issued by a `COMMAND` write executes on the next tick (plus
//!   [`ModelConfig::cmd_latency`]); `CMD_INHIBIT` / `DATA_INHIBIT` are set
//!   until then, and the response, `CMD_COMPLETE` and (for data or R1b)
//!   `XFER_COMPLETE` follow;
//! * data moves by SDMA (pausing at the programmed boundary with `DMA_INT`
//!   until the address is rewritten) or ADMA2 (32-bit, 64-bit v3 and v4
//!   descriptor layouts, with `ADMA_ERROR` on an invalid descriptor or a
//!   short table); PIO is not modelled;
//! * Auto CMD12 and Auto CMD23 run on the card around the transfer;
//! * the status registers latch only what `INT_ENABLE` allows, the
//!   interrupt line is `INT_STATUS & SIGNAL_ENABLE`, and bit 15 summarises
//!   the error half;
//! * the data lines must agree: a host bus width different from the
//!   card's (or beyond the wires of the slot) is a data CRC error;
//! * `SOFTWARE_RESET` bits clear on the next tick; `INT_STABLE` follows
//!   `INT_EN`.
//!
//! Faults: [`SdhciModel::inject`] (command timeout / CRC, data timeout /
//! CRC, ADMA error, a lost interrupt), [`SdhciModel::set_reset_hangs`],
//! [`SdhciModel::set_clock_never_stable`], [`SdhciModel::remove_card`] /
//! [`SdhciModel::insert_card`] with the card-detect interrupts, and
//! [`SdhciModel::vanish`] (every read all ones).

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod card;
pub mod cqhci;
pub mod msm;
pub use msm::MsmModel;

use std::time::Duration;

use sdhci::wire::adma::{AdmaDesc, AdmaLayout};
use sim::Ctx;
use sim::{Bus, BusAddr, Device, Instant, Presence, Width};

pub use card::{Card, CardConfig, CardType, State};

/// Register offsets (spec §2.2): the driver's `sdhci::regs` map, as byte
/// indices into the model's register file.
pub mod reg {
    use sdhci::regs;
    /// SDMA System Address / Argument 2.
    pub const SDMA: usize = regs::DMA_ADDRESS.offset;
    /// Block Size.
    pub const BLOCK_SIZE: usize = regs::BLOCK_SIZE.offset;
    /// Block Count.
    pub const BLOCK_COUNT: usize = regs::BLOCK_COUNT.offset;
    /// Argument.
    pub const ARGUMENT: usize = regs::ARGUMENT.offset;
    /// Transfer Mode.
    pub const TRANSFER_MODE: usize = regs::TRANSFER_MODE.offset;
    /// Command.
    pub const COMMAND: usize = regs::COMMAND.offset;
    /// Response 0..3.
    pub const RESPONSE: usize = regs::RESPONSE.offset;
    /// Present State.
    pub const PRESENT_STATE: usize = regs::PRESENT_STATE.offset;
    /// Host Control 1.
    pub const HOST_CONTROL: usize = regs::HOST_CONTROL.offset;
    /// Power Control.
    pub const POWER_CONTROL: usize = regs::POWER_CONTROL.offset;
    /// Clock Control.
    pub const CLOCK_CONTROL: usize = regs::CLOCK_CONTROL.offset;
    /// Software Reset.
    pub const SOFTWARE_RESET: usize = regs::SOFTWARE_RESET.offset;
    /// Normal + Error Interrupt Status.
    pub const INT_STATUS: usize = regs::INT_STATUS.offset;
    /// Interrupt Status Enable.
    pub const INT_ENABLE: usize = regs::INT_ENABLE.offset;
    /// Interrupt Signal Enable.
    pub const SIGNAL_ENABLE: usize = regs::SIGNAL_ENABLE.offset;
    /// Auto CMD Error Status.
    pub const AUTO_CMD_STATUS: usize = regs::AUTO_CMD_STATUS.offset;
    /// Host Control 2.
    pub const HOST_CONTROL2: usize = regs::HOST_CONTROL2.offset;
    /// Capabilities (64 bits).
    pub const CAPABILITIES: usize = regs::CAPABILITIES.offset;
    /// Maximum Current Capabilities.
    pub const MAX_CURRENT: usize = regs::MAX_CURRENT.offset;
    /// ADMA Error Status.
    pub const ADMA_ERROR: usize = regs::ADMA_ERROR.offset;
    /// ADMA System Address (64 bits).
    pub const ADMA_ADDRESS: usize = regs::ADMA_ADDRESS.offset;
    /// Slot Interrupt Status.
    pub const SLOT_INT_STATUS: usize = regs::SLOT_INT_STATUS.offset;
    /// Host Controller Version.
    pub const HOST_VERSION: usize = regs::HOST_VERSION.offset;
    /// The register file's size.
    pub const SIZE: usize = regs::SLOT_REGS_SIZE;
}

/// Interrupt status bits.
pub mod int {
    /// Command Complete.
    pub const CMD_COMPLETE: u32 = 1 << 0;
    /// Transfer Complete.
    pub const XFER_COMPLETE: u32 = 1 << 1;
    /// DMA Interrupt (SDMA boundary).
    pub const DMA: u32 = 1 << 3;
    /// Card Insertion.
    pub const CARD_INSERT: u32 = 1 << 6;
    /// Card Removal.
    pub const CARD_REMOVE: u32 = 1 << 7;
    /// Error Interrupt summary (read only).
    pub const ERROR: u32 = 1 << 15;
    /// Command Timeout Error.
    pub const CMD_TIMEOUT: u32 = 1 << 16;
    /// Command CRC Error.
    pub const CMD_CRC: u32 = 1 << 17;
    /// Command Index Error.
    pub const CMD_INDEX: u32 = 1 << 19;
    /// Data Timeout Error.
    pub const DATA_TIMEOUT: u32 = 1 << 20;
    /// Data CRC Error.
    pub const DATA_CRC: u32 = 1 << 21;
    /// ADMA Error.
    pub const ADMA: u32 = 1 << 25;
    /// The error half.
    pub const ERROR_MASK: u32 = 0xffff_0000;
}

/// Spec versions (`HOST_VERSION` low byte).
pub mod spec {
    /// 2.00.
    pub const V200: u8 = 1;
    /// 3.00.
    pub const V300: u8 = 2;
    /// 4.10.
    pub const V410: u8 = 4;
}

/// Capability bits used by the presets.
pub mod cap {
    /// Timeout clock 52 in MHz units.
    pub const TIMEOUT_52MHZ: u64 = 0x34 | (1 << 7);
    /// 8-bit bus support (embedded).
    pub const BIT8: u64 = 1 << 18;
    /// ADMA2.
    pub const ADMA2: u64 = 1 << 19;
    /// High speed.
    pub const HISPD: u64 = 1 << 21;
    /// SDMA.
    pub const SDMA: u64 = 1 << 22;
    /// 3.3 V.
    pub const VDD_330: u64 = 1 << 24;
    /// 1.8 V.
    pub const VDD_180: u64 = 1 << 26;
    /// 64-bit addressing (v4).
    pub const BIT64_V4: u64 = 1 << 27;
    /// 64-bit system bus (v3).
    pub const BIT64: u64 = 1 << 28;
    /// Base clock in MHz at bits 15:8.
    #[must_use]
    pub const fn base_mhz(m: u64) -> u64 {
        (m & 0xff) << 8
    }
}

/// A fault the model applies to matching commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The command gets no response (`CMD_TIMEOUT`).
    CmdTimeout,
    /// The response fails its CRC (`CMD_CRC`).
    CmdCrc,
    /// The data phase times out (`DATA_TIMEOUT`); nothing is moved.
    DataTimeout,
    /// The data phase fails its CRC (`DATA_CRC`); nothing is stored.
    DataCrc,
    /// The ADMA engine reports an error (`ADMA_ERROR`, state ST_TFR).
    Adma,
    /// The command executes on the card but no interrupt is ever raised
    /// and the inhibit bits stay set until a reset.
    LostInterrupt,
    /// The command works, and its R1 has these bits as well.
    CardStatus(u32),
}

/// When a [`Fault`] applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultRule {
    /// The fault.
    pub fault: Fault,
    /// Only for this command index (`None`: any).
    pub opcode: Option<u8>,
    /// How many matching commands it hits.
    pub times: u32,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Stats {
    /// Commands issued.
    pub commands: u32,
    /// Data transfers completed.
    pub transfers: u32,
    /// Bytes moved by DMA.
    pub bytes: u64,
    /// ADMA descriptors walked.
    pub adma_descs: u32,
    /// SDMA boundary pauses.
    pub sdma_pauses: u32,
    /// Auto CMD12s sent.
    pub auto_cmd12: u32,
    /// Auto CMD23s sent.
    pub auto_cmd23: u32,
    /// Software resets by mask (all, cmd, data).
    pub resets: [u32; 3],
}

/// How the controller and slot are built.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `HOST_VERSION.SPEC_VER`.
    pub version: u8,
    /// `HOST_VERSION.VENDOR_VER`.
    pub vendor_version: u8,
    /// `CAPABILITIES` (low dword) and `CAPABILITIES_1` (high dword).
    pub caps: u64,
    /// `MAX_CURRENT`.
    pub max_current: u32,
    /// The card in the slot.
    pub card: Option<CardConfig>,
    /// Data lines wired between the slot and the card.
    pub slot_lines: u8,
    /// Time from `COMMAND` write to the response.
    pub cmd_latency: Duration,
}

impl Default for ModelConfig {
    /// A v3.00 controller (SDMA, ADMA2, 64-bit, high speed, 8-bit, 3.3
    /// and 1.8 V, 200 MHz base clock) with a 32 MiB SDHC card.
    fn default() -> Self {
        Self {
            version: spec::V300,
            vendor_version: 0x10,
            caps: cap::TIMEOUT_52MHZ
                | cap::base_mhz(200)
                | cap::BIT8
                | cap::ADMA2
                | cap::HISPD
                | cap::SDMA
                | cap::VDD_330
                | cap::VDD_180
                | cap::BIT64,
            max_current: 0x0040_4040,
            card: Some(CardConfig::sdhc(1 << 16)),
            slot_lines: 8,
            cmd_latency: Duration::ZERO,
        }
    }
}

impl ModelConfig {
    /// QEMU's `sdhci-pci` (spec 2.00, `SDHC_CAPAB_REG_DEFAULT`): SDMA and
    /// ADMA2 (32-bit), high speed, 3.3 V, 52 MHz base and timeout clocks.
    #[must_use]
    pub fn qemu_v2() -> Self {
        Self {
            version: spec::V200,
            caps: 0x0578_34b4,
            max_current: 0,
            slot_lines: 4,
            ..Self::default()
        }
    }
    /// A v4.10 controller with 64-bit v4 addressing.
    #[must_use]
    pub fn v4() -> Self {
        let d = Self::default();
        Self {
            version: spec::V410,
            caps: d.caps | cap::BIT64_V4,
            ..d
        }
    }
    /// With this card.
    #[must_use]
    pub fn with_card(self, card: CardConfig) -> Self {
        Self {
            card: Some(card),
            ..self
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    due: Option<Instant>,
}

#[derive(Debug, Clone)]
struct Xfer {
    read: bool,
    /// Bytes for a read; received bytes for a write.
    buf: Vec<u8>,
    done: usize,
    sdma_addr: u64,
    /// Card storage offset for a write (`None`: register write, dropped).
    dest: Option<u64>,
    auto_cmd12: bool,
    paused: bool,
    /// DAT0 busy after a write.
    busy: Duration,
}

/// The controller model.
#[derive(Debug, Clone)]
pub struct SdhciModel {
    cfg: ModelConfig,
    r: [u8; reg::SIZE],
    int_status: u32,
    card: Option<Card>,
    cmd_inhibit: bool,
    dat_inhibit: bool,
    pending: Option<Pending>,
    xfer: Option<Xfer>,
    /// DAT0 busy until, then raise `XFER_COMPLETE`.
    busy_until: Option<Instant>,
    reset_bits: u8,
    reset_hangs: bool,
    clock_never_stable: bool,
    now: Instant,
    presence: Presence,
    faults: Vec<FaultRule>,
    stats: Stats,
}

impl SdhciModel {
    /// A controller in its power-on state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let card = cfg.card.clone().map(Card::new);
        let mut m = Self {
            cfg,
            r: [0; reg::SIZE],
            int_status: 0,
            card,
            cmd_inhibit: false,
            dat_inhibit: false,
            pending: None,
            xfer: None,
            busy_until: None,
            reset_bits: 0,
            reset_hangs: false,
            clock_never_stable: false,
            now: Instant::from_nanos(0),
            presence: Presence::new(reg::SIZE),
            faults: Vec::new(),
            stats: Stats::default(),
        };
        m.load_ro();
        m
    }

    fn load_ro(&mut self) {
        let caps = self.cfg.caps.to_le_bytes();
        self.r[reg::CAPABILITIES..reg::CAPABILITIES + 8].copy_from_slice(&caps);
        self.r[reg::MAX_CURRENT..reg::MAX_CURRENT + 4]
            .copy_from_slice(&self.cfg.max_current.to_le_bytes());
        self.r[reg::HOST_VERSION] = self.cfg.version;
        self.r[reg::HOST_VERSION + 1] = self.cfg.vendor_version;
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The card, if one is in the slot.
    #[must_use]
    pub const fn card(&self) -> Option<&Card> {
        self.card.as_ref()
    }
    /// The card, mutably (preload storage, inspect).
    pub fn card_mut(&mut self) -> Option<&mut Card> {
        self.card.as_mut()
    }
    /// Counters.
    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }
    /// Add a fault rule.
    pub fn inject(&mut self, rule: FaultRule) {
        self.faults.push(rule);
    }
    /// `SOFTWARE_RESET` bits never clear.
    pub fn set_reset_hangs(&mut self, hangs: bool) {
        self.reset_hangs = hangs;
    }
    /// `INT_STABLE` never sets.
    pub fn set_clock_never_stable(&mut self, never: bool) {
        self.clock_never_stable = never;
    }
    /// The controller leaves the bus: every read is all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Pull the card: `CARD_PRESENT` drops and Card Removal is raised.
    pub fn remove_card(&mut self) {
        if self.card.take().is_some() {
            self.raise(int::CARD_REMOVE);
            // A command in flight times out when it executes; a transfer
            // in flight stops with a data timeout.
            if self.xfer.take().is_some() {
                self.dat_inhibit = false;
                self.raise(int::DATA_TIMEOUT);
            }
        }
    }
    /// Insert a card: Card Insertion is raised.
    pub fn insert_card(&mut self, cfg: CardConfig) {
        self.card = Some(Card::new(cfg));
        self.raise(int::CARD_INSERT);
    }
    /// The raw interrupt status.
    #[must_use]
    pub const fn int_status(&self) -> u32 {
        self.int_status
    }
    /// Data lines the host is driving (`HOST_CONTROL` width bits).
    #[must_use]
    pub const fn host_width(&self) -> u8 {
        let hc = self.r[reg::HOST_CONTROL];
        if hc & (1 << 5) != 0 {
            8
        } else if hc & (1 << 1) != 0 {
            4
        } else {
            1
        }
    }
    /// The SD clock is running and VDD is on.
    #[must_use]
    pub const fn bus_on(&self) -> bool {
        self.r[reg::CLOCK_CONTROL] & 0b101 == 0b101 && self.r[reg::POWER_CONTROL] & 1 != 0
    }
    /// The card clock divider programmed (10-bit, 0 = base clock).
    #[must_use]
    pub const fn clock_divider(&self) -> u16 {
        let lo = self.r[reg::CLOCK_CONTROL];
        let hi = self.r[reg::CLOCK_CONTROL + 1];
        (hi as u16) | (((lo as u16) >> 6) << 8)
    }

    fn u16_at(&self, o: usize) -> u16 {
        u16::from_le_bytes([self.r[o], self.r[o + 1]])
    }
    fn u32_at(&self, o: usize) -> u32 {
        u32::from_le_bytes([self.r[o], self.r[o + 1], self.r[o + 2], self.r[o + 3]])
    }
    fn int_enable(&self) -> u32 {
        self.u32_at(reg::INT_ENABLE)
    }

    fn raise(&mut self, bits: u32) {
        self.int_status |= bits & self.int_enable();
    }

    fn present_state(&self) -> u32 {
        let mut ps = 0u32;
        if self.cmd_inhibit {
            ps |= 1;
        }
        if self.dat_inhibit {
            ps |= 1 << 1 | 1 << 2;
        }
        if let Some(c) = &self.card {
            ps |= 1 << 16 | 1 << 17 | 1 << 18;
            if !c.write_protected() {
                ps |= 1 << 19;
            }
        } else {
            ps |= 1 << 17;
        }
        // DAT[3:0] high unless the card holds DAT0 busy.
        if self.card.as_ref().is_some_and(|c| c.switching) {
            return ps | 1 << 24;
        }
        ps |= 0xe << 20;
        if self.busy_until.is_none() {
            ps |= 1 << 20;
        }
        ps |= 1 << 24; // CMD line high
        ps
    }

    fn take_fault(&mut self, op: u8) -> Option<Fault> {
        let i = self
            .faults
            .iter()
            .position(|r| r.times > 0 && r.opcode.is_none_or(|o| o == op))?;
        let f = self.faults[i].fault;
        self.faults[i].times -= 1;
        if self.faults[i].times == 0 {
            self.faults.remove(i);
        }
        Some(f)
    }

    fn read_byte(&self, o: usize) -> u8 {
        match o {
            _ if within(o, reg::PRESENT_STATE, 4) => {
                self.present_state().to_le_bytes()[o - reg::PRESENT_STATE]
            }
            _ if within(o, reg::INT_STATUS, 4) => {
                let mut s = self.int_status;
                if s & int::ERROR_MASK != 0 {
                    s |= int::ERROR;
                }
                s.to_le_bytes()[o - reg::INT_STATUS]
            }
            reg::SOFTWARE_RESET => self.reset_bits,
            _ => self.r[o],
        }
    }

    fn write_bytes(&mut self, offset: usize, bytes: &[u8]) {
        let mut fire = false;
        let mut sdma_written = false;
        let mut clock = false;
        let mut power = false;
        let mut reset = 0u8;
        let mut enables = false;
        for (i, &b) in bytes.iter().enumerate() {
            let o = offset + i;
            // Read-only: responses, present state, Auto CMD status,
            // capabilities and max current, ADMA error, the common area.
            let read_only = within(o, reg::RESPONSE, 16)
                || within(o, reg::PRESENT_STATE, 4)
                || within(o, reg::AUTO_CMD_STATUS, 2)
                || within(o, reg::CAPABILITIES, 16)
                || within(o, reg::ADMA_ERROR, 4)
                || within(o, reg::SLOT_INT_STATUS, 4);
            if read_only {
                continue;
            }
            if within(o, reg::INT_STATUS, 4) {
                let sh = (o - reg::INT_STATUS) * 8;
                self.int_status &= !(u32::from(b) << sh);
            } else if o == reg::SOFTWARE_RESET {
                reset |= b & 7;
            } else {
                self.r[o] = b;
                sdma_written |= within(o, reg::SDMA, 4) || within(o, reg::ADMA_ADDRESS, 8);
                fire |= o == reg::COMMAND + 1;
                clock |= within(o, reg::CLOCK_CONTROL, 2);
                power |= o == reg::POWER_CONTROL;
                enables |= within(o, reg::INT_ENABLE, 8);
            }
        }
        if enables {
            // A status whose enable is cleared is cleared too.
            self.int_status &= self.int_enable();
        }
        if clock {
            let c = self.r[reg::CLOCK_CONTROL];
            let stable = c & 1 != 0 && !self.clock_never_stable;
            self.r[reg::CLOCK_CONTROL] = (c & !2) | (u8::from(stable) << 1);
        }
        if power
            && self.r[reg::POWER_CONTROL] & 1 == 0
            && let Some(c) = &mut self.card
        {
            c.power_off();
        }
        if reset != 0 {
            self.software_reset(reset);
        }
        if sdma_written
            && let Some(x) = &mut self.xfer
            && x.paused
        {
            x.sdma_addr = Self::sdma_address_of(&self.r);
            x.paused = false;
        }
        if fire {
            self.issue();
        }
    }

    fn software_reset(&mut self, bits: u8) {
        self.reset_bits |= bits;
        if bits & 1 != 0 {
            self.stats.resets[0] += 1;
            self.r[..reg::SOFTWARE_RESET].fill(0);
            self.r[reg::SOFTWARE_RESET + 1..0x40].fill(0);
            self.r[reg::HOST_CONTROL2] = 0;
            self.r[reg::HOST_CONTROL2 + 1] = 0;
            self.r[reg::ADMA_ERROR..reg::ADMA_ADDRESS + 8].fill(0);
            self.int_status = 0;
            self.pending = None;
            self.xfer = None;
            self.busy_until = None;
            self.cmd_inhibit = false;
            self.dat_inhibit = false;
            // "Reset-all turns off SD Bus Power."
            if let Some(c) = &mut self.card {
                c.power_off();
            }
        }
        if bits & 2 != 0 {
            self.stats.resets[1] += 1;
            self.cmd_inhibit = false;
            if self.pending.is_some() {
                self.pending = None;
                self.dat_inhibit = false;
            }
            self.int_status &= !(int::CMD_COMPLETE | 0x000f_0000);
        }
        if bits & 4 != 0 {
            self.stats.resets[2] += 1;
            self.dat_inhibit = false;
            self.xfer = None;
            self.busy_until = None;
            self.int_status &= !(int::XFER_COMPLETE | int::DMA | 0x0670_0000);
        }
    }

    fn issue(&mut self) {
        self.stats.commands += 1;
        let cmdreg = self.u16_at(reg::COMMAND);
        let data = cmdreg & (1 << 5) != 0;
        let busy = cmdreg & 3 == 3;
        self.cmd_inhibit = true;
        if data || busy {
            self.dat_inhibit = true;
        }
        self.pending = Some(Pending { due: None });
    }

    fn sdma_address_of(r: &[u8; reg::SIZE]) -> u64 {
        let v4 = r[reg::HOST_CONTROL2 + 1] & (1 << 4) != 0;
        if v4 {
            u64::from_le_bytes(
                r[reg::ADMA_ADDRESS..reg::ADMA_ADDRESS + 8]
                    .try_into()
                    .expect("8 bytes"),
            )
        } else {
            u64::from(u32::from_le_bytes(r[0..4].try_into().expect("4 bytes")))
        }
    }

    fn set_response(&mut self, resp: card::Resp) {
        match resp {
            card::Resp::None => {}
            card::Resp::Short(v) => {
                self.r[reg::RESPONSE..reg::RESPONSE + 4].copy_from_slice(&v.to_le_bytes());
            }
            card::Resp::Long(v) => {
                // The controller strips CRC7 and the end bit: R[119:0] holds
                // the register's bits 127:8.
                let x = v >> 8;
                self.r[reg::RESPONSE..reg::RESPONSE + 16].copy_from_slice(&x.to_le_bytes());
            }
        }
    }

    fn fail_cmd(&mut self, bits: u32) {
        self.raise(bits);
        self.cmd_inhibit = false;
        self.dat_inhibit = false;
    }

    fn execute(&mut self, bus: &mut Bus) {
        let cmdreg = self.u16_at(reg::COMMAND);
        let op = (cmdreg >> 8) as u8 & 0x3f;
        let data = cmdreg & (1 << 5) != 0;
        let busy = cmdreg & 3 == 3;
        let arg = self.u32_at(reg::ARGUMENT);
        let fault = self.take_fault(op);
        if matches!(fault, Some(Fault::CmdTimeout)) || !self.bus_on() {
            return self.fail_cmd(int::CMD_TIMEOUT);
        }
        let tm = self.u16_at(reg::TRANSFER_MODE);
        let hc2 = self.u16_at(reg::HOST_CONTROL2);
        let auto = (tm >> 2) & 3;
        let multi = tm & (1 << 5) != 0;
        let auto23 = data && multi && (auto == 2 || (auto == 3 && hc2 & (1 << 11) != 0));
        let auto12 = data && multi && (auto == 1 || (auto == 3 && hc2 & (1 << 11) == 0));
        let Some(card) = self.card.as_mut() else {
            return self.fail_cmd(int::CMD_TIMEOUT);
        };
        if auto23 {
            let a2 = u32::from_le_bytes(self.r[0..4].try_into().expect("4 bytes"));
            card.command(23, a2);
            self.stats.auto_cmd23 += 1;
        }
        let Some(reply) = card.command(op, arg) else {
            return self.fail_cmd(int::CMD_TIMEOUT);
        };
        if reply.resp == card::Resp::None && cmdreg & 3 != 0 {
            return self.fail_cmd(int::CMD_TIMEOUT);
        }
        if matches!(fault, Some(Fault::LostInterrupt)) {
            // Executed, never reported.
            return;
        }
        if matches!(fault, Some(Fault::CmdCrc)) {
            return self.fail_cmd(int::CMD_CRC);
        }
        self.set_response(match (reply.resp, fault) {
            (card::Resp::Short(st), Some(Fault::CardStatus(bits))) => card::Resp::Short(st | bits),
            (resp, _) => resp,
        });
        self.raise(int::CMD_COMPLETE);
        self.cmd_inhibit = false;
        if !data {
            if busy {
                if reply.busy.is_zero() {
                    self.dat_inhibit = false;
                    self.raise(int::XFER_COMPLETE);
                } else {
                    self.busy_until = Some(self.now + reply.busy);
                }
            } else {
                self.dat_inhibit = false;
                // A card may signal busy even when software chose R1
                // because the host cannot time an R1b of this length.
                if !reply.busy.is_zero() {
                    self.busy_until = Some(self.now + reply.busy);
                }
            }
            return;
        }
        self.start_data(bus, &reply, fault, auto12);
    }

    fn start_data(
        &mut self,
        bus: &mut Bus,
        reply: &card::Reply,
        fault: Option<Fault>,
        auto12: bool,
    ) {
        let tm = self.u16_at(reg::TRANSFER_MODE);
        let read = tm & (1 << 4) != 0;
        let multi = tm & (1 << 5) != 0;
        let blksz = usize::from(self.u16_at(reg::BLOCK_SIZE) & 0xfff);
        let blocks = if multi {
            usize::from(self.u16_at(reg::BLOCK_COUNT))
        } else {
            1
        };
        let len = blksz * blocks;
        let card_width = self.card.as_ref().map_or(1, Card::width);
        let wired = card_width <= self.cfg.slot_lines
            && self
                .card
                .as_ref()
                .is_none_or(|c| c.cfg_width_ok(card_width));
        let mismatch = self.host_width() != card_width || !wired;
        let data_err = match fault {
            Some(Fault::DataTimeout) => Some(int::DATA_TIMEOUT),
            Some(Fault::DataCrc) => Some(int::DATA_CRC),
            _ if mismatch => Some(int::DATA_CRC),
            _ => None,
        };
        let card_ok = matches!(
            (&reply.data, read),
            (card::DataOp::Send(_) | card::DataOp::Read(_), true) | (card::DataOp::Write(_), false)
        );
        if let Some(e) = data_err.or(if card_ok {
            None
        } else {
            Some(int::DATA_TIMEOUT)
        }) {
            self.raise(e);
            self.dat_inhibit = false;
            return;
        }
        if tm & 1 == 0 {
            // PIO is not modelled.
            self.raise(int::DATA_TIMEOUT);
            self.dat_inhibit = false;
            return;
        }
        let buf = match &reply.data {
            card::DataOp::Send(v) => {
                let mut v = v.clone();
                v.resize(len, 0);
                v
            }
            card::DataOp::Read(off) => self
                .card
                .as_ref()
                .map_or(vec![0; len], |c| c.read(*off, len)),
            _ => vec![0; len],
        };
        let dest = match reply.data {
            card::DataOp::Write(off) => Some(off),
            _ => None,
        };
        let dma_sel = (self.r[reg::HOST_CONTROL] >> 3) & 3;
        if dma_sel >= 2 {
            if matches!(fault, Some(Fault::Adma)) {
                self.r[reg::ADMA_ERROR] = 1;
                self.raise(int::ADMA);
                self.dat_inhibit = false;
                return;
            }
            if let Ok(buf) = self.adma(bus, read, buf, dma_sel) {
                self.finish_data(read, &buf, dest, auto12, reply.busy);
            } else {
                self.raise(int::ADMA);
                self.dat_inhibit = false;
            }
        } else {
            self.xfer = Some(Xfer {
                read,
                buf,
                done: 0,
                sdma_addr: Self::sdma_address_of(&self.r),
                dest,
                auto_cmd12: auto12,
                paused: false,
                busy: reply.busy,
            });
            self.sdma_step(bus);
        }
    }

    fn sdma_step(&mut self, bus: &mut Bus) {
        let Some(mut x) = self.xfer.take() else {
            return;
        };
        if x.paused {
            self.xfer = Some(x);
            return;
        }
        let boundary = 4096u64 << ((self.u16_at(reg::BLOCK_SIZE) >> 12) & 7);
        while x.done < x.buf.len() {
            let room = boundary - (x.sdma_addr % boundary);
            let n = (x.buf.len() - x.done).min(usize::try_from(room).unwrap_or(usize::MAX));
            let a = BusAddr(x.sdma_addr);
            if x.read {
                bus.write(a, &x.buf[x.done..x.done + n]);
            } else {
                let mut tmp = vec![0; n];
                bus.read(a, &mut tmp);
                x.buf[x.done..x.done + n].copy_from_slice(&tmp);
            }
            x.done += n;
            x.sdma_addr += n as u64;
            self.stats.bytes += n as u64;
            if x.done < x.buf.len() && x.sdma_addr.is_multiple_of(boundary) {
                // Stop at the boundary until the host writes the next address.
                self.r[0..4].copy_from_slice(&(x.sdma_addr as u32).to_le_bytes());
                x.paused = true;
                self.stats.sdma_pauses += 1;
                self.raise(int::DMA);
                self.xfer = Some(x);
                return;
            }
        }
        let buf = std::mem::take(&mut x.buf);
        self.finish_data(x.read, &buf, x.dest, x.auto_cmd12, x.busy);
    }

    fn adma(
        &mut self,
        bus: &mut Bus,
        read: bool,
        mut buf: Vec<u8>,
        dma_sel: u8,
    ) -> Result<Vec<u8>, ()> {
        let hc2 = self.u16_at(reg::HOST_CONTROL2);
        let v4 = hc2 & (1 << 12) != 0;
        let a64 = if v4 {
            hc2 & (1 << 13) != 0
        } else {
            dma_sel == 3
        };
        let layout = match (a64, v4) {
            (false, _) => AdmaLayout::Addr32,
            (true, false) => AdmaLayout::Addr64,
            (true, true) => AdmaLayout::Addr64V4,
        };
        let dsz = layout.desc_size() as u64;
        let mut at = u64::from_le_bytes(
            self.r[reg::ADMA_ADDRESS..reg::ADMA_ADDRESS + 8]
                .try_into()
                .expect("8 bytes"),
        );
        if !a64 {
            at &= 0xffff_ffff;
        }
        let mut done = 0usize;
        for _ in 0..4096 {
            let mut d = [0u8; 16];
            bus.read(BusAddr(at), &mut d[..layout.desc_size()]);
            self.stats.adma_descs += 1;
            // Decoded with the driver's wire codec; the walk is the model's.
            let desc = AdmaDesc::from_le_bytes(d, layout);
            let (attr, len, addr) = (desc.attr, desc.len, desc.addr);
            if !desc.valid() {
                self.r[reg::ADMA_ERROR] = 1; // ST_FDS
                self.r[reg::ADMA_ADDRESS..reg::ADMA_ADDRESS + 8].copy_from_slice(&at.to_le_bytes());
                return Err(());
            }
            let act = (attr >> 4) & 3;
            match act {
                2 => {
                    let n = if len == 0 { 65536 } else { usize::from(len) };
                    let n = n.min(buf.len() - done);
                    if read {
                        bus.write(BusAddr(addr), &buf[done..done + n]);
                    } else {
                        let mut tmp = vec![0; n];
                        bus.read(BusAddr(addr), &mut tmp);
                        buf[done..done + n].copy_from_slice(&tmp);
                    }
                    done += n;
                    self.stats.bytes += n as u64;
                }
                3 => {
                    at = addr;
                    continue;
                }
                _ => {}
            }
            if attr & 2 != 0 {
                if done < buf.len() {
                    self.r[reg::ADMA_ERROR] = 1 | (1 << 2); // length mismatch
                    return Err(());
                }
                return Ok(buf);
            }
            at += dsz;
        }
        self.r[reg::ADMA_ERROR] = 1;
        Err(())
    }

    fn finish_data(
        &mut self,
        read: bool,
        buf: &[u8],
        dest: Option<u64>,
        auto12: bool,
        busy: Duration,
    ) {
        if !read && let (Some(off), Some(c)) = (dest, self.card.as_mut()) {
            c.write(off, buf);
        }
        if auto12 {
            if let Some(c) = self.card.as_mut()
                && let Some(r) = c.command(12, 0)
                && let card::Resp::Short(v) = r.resp
            {
                self.r[reg::RESPONSE + 12..reg::RESPONSE + 16].copy_from_slice(&v.to_le_bytes());
            }
            self.stats.auto_cmd12 += 1;
        }
        self.stats.transfers += 1;
        if !read && !busy.is_zero() {
            self.busy_until = Some(self.now + busy);
            return;
        }
        self.dat_inhibit = false;
        self.raise(int::XFER_COMPLETE);
    }
}

impl Device for SdhciModel {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        (0..width.bytes()).fold(0, |v, i| {
            v | u64::from(self.read_byte(offset + i)) << (8 * i)
        })
    }

    fn mmio_write(&mut self, _cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) {
            self.write_bytes(offset, &value.to_le_bytes()[..width.bytes()]);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = now;
        if self.reset_bits != 0 && !self.reset_hangs {
            self.reset_bits = 0;
        }
        if let Some(t) = self.busy_until
            && now >= t
        {
            self.busy_until = None;
            if self.dat_inhibit {
                self.dat_inhibit = false;
                self.raise(int::XFER_COMPLETE);
            }
        }
        if let Some(p) = self.pending {
            let due = p.due.unwrap_or(now + self.cfg.cmd_latency);
            if now >= due {
                self.pending = None;
                self.execute(cx);
            } else {
                self.pending = Some(Pending { due: Some(due) });
            }
        }
        if self.xfer.as_ref().is_some_and(|x| !x.paused) {
            self.sdma_step(cx);
        }
        let mut next: Option<Instant> = None;
        for t in [self.pending.and_then(|p| p.due), self.busy_until]
            .into_iter()
            .flatten()
        {
            next = Some(next.map_or(t, |n: Instant| n.min(t)));
        }
        if self.reset_bits != 0 && !self.reset_hangs {
            next = Some(now);
        }
        next
    }

    fn irq_asserted(&self) -> bool {
        let sig = self.u32_at(reg::SIGNAL_ENABLE);
        let mut s = self.int_status;
        if s & int::ERROR_MASK != 0 {
            s |= int::ERROR;
        }
        s & sig != 0
    }
}

/// Does byte `o` fall in the `len` bytes at `base`?
const fn within(o: usize, base: usize, len: usize) -> bool {
    o >= base && o < base + len
}
