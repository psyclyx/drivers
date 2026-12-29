//! # halos-tpm-model
//!
//! A software TPM 2.0 behind either register interface a PC presents,
//! implementing [`sim::Device`], for exercising `halos-tpm` against
//! something that behaves like a chip:
//!
//! * [`tis::TisModel`]: the TIS/PTP FIFO register set with five
//!   localities, `TPM_ACCESS` arbitration, the `TPM_STS` state machine
//!   (Idle/Ready/Reception/Execution/Completion), a burst-counted byte
//!   FIFO, `responseRetry`, the interrupt registers;
//! * [`crb::CrbModel`]: the CRB locality head, control area and overlapping
//!   command/response buffers, `cmdReady`/`goIdle`, `CTRL_START`/`CANCEL`;
//! * [`responder::Responder`]: a tiny TPM 2.0 behind both, with the
//!   `TPM2_Startup` state machine (`TPM2_RC_INITIALIZE` until started),
//!   `SelfTest`, `GetCapability` (PCR banks, `TPM_PT_*` properties,
//!   commands), `GetRandom` from a deterministic xorshift, `PCR_Read`,
//!   `PCR_Extend` with real SHA-1 / SHA-256 ([`sha`]), `Shutdown`;
//! * fault injection: never ready, burst count zero, locality denied,
//!   oversize/undersize response lengths, `RETRY`/`TESTING` answers,
//!   failure and field-upgrade modes, `dataExpect` stuck, CRB error, the
//!   device vanished.
//!
//! The model decodes framing with `tpm::wire` and reads register
//! names from `tpm::regs`; everything about *behaviour* is written
//! here from the TCG specifications, independently of the driver, so the
//! two check each other. The driver also runs against QEMU's `tpm-tis`
//! backed by `swtpm` (`harness/boot-qemu-x86/src/scenarios/tpm.rs`); QEMU's
//! `tpm-crb` is not exercised there, so CRB is checked against this model
//! only.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod crb;
pub mod responder;
pub mod sha;
pub mod tis;

use std::time::Duration;

use hw::Instant;
use sim::{Ctx, Device, Presence, Width};
use tpm::wire::alg::Alg;

pub use crb::CrbConfig;
pub use responder::{Responder, ResponderFaults, StartupState};
pub use tis::TisConfig;

/// Which register interface the model presents.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterfaceKind {
    /// TIS / PTP FIFO at offset 0 (`TIS_MEM_LEN` bytes).
    Tis,
    /// CRB at offset 0 (head, control area, buffers).
    Crb,
}

/// Static model properties and timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Which interface.
    pub interface: InterfaceKind,
    /// TIS properties.
    pub tis: TisConfig,
    /// CRB properties.
    pub crb: CrbConfig,
    /// Firmware already ran `TPM2_Startup` (as a PC's BIOS does); `false`
    /// makes the driver start it manually.
    pub pre_started: bool,
    /// PCR banks, in allocation order (default SHA-1 and SHA-256).
    pub banks: [Option<Alg>; 4],
    /// RNG seed.
    pub seed: u64,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            interface: InterfaceKind::Tis,
            tis: TisConfig::default(),
            crb: CrbConfig::default(),
            pre_started: true,
            banks: [Some(Alg::SHA1), Some(Alg::SHA256), None, None],
            seed: 0x9e37_79b9_7f4a_7c15,
        }
    }
}

impl ModelConfig {
    /// A TIS model.
    #[must_use]
    pub fn tis() -> Self {
        Self::default()
    }
    /// A CRB model.
    #[must_use]
    pub fn crb() -> Self {
        Self {
            interface: InterfaceKind::Crb,
            ..Self::default()
        }
    }
    /// Immediate handshakes and execution (QEMU-like).
    #[must_use]
    pub fn instant(mut self) -> Self {
        self.tis.startup_latency = Duration::ZERO;
        self.tis.locality_latency = Duration::ZERO;
        self.tis.exec_latency = Duration::ZERO;
        self.crb.handshake_latency = Duration::ZERO;
        self.crb.exec_latency = Duration::ZERO;
        self
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// TIS: `commandReady` never sets after being written; CRB: `cmdReady`
    /// is never acknowledged.
    NeverReady,
    /// TIS: the burst count reads zero forever.
    BurstCountZero,
    /// Locality requests are never granted.
    LocalityDenied,
    /// The response header claims a length above `TPM_BUFSIZE`.
    OversizeResponse,
    /// The response header claims a length below the header size.
    UndersizeResponse,
    /// TIS: `dataExpect` stays set after the last command byte.
    DataExpectStuck,
    /// CRB: `CTRL_STS.tpmSts` (error) is set.
    CrbError,
    /// Answer the next `n` commands with `TPM2_RC_RETRY`.
    Retry(u32),
    /// Answer the next `n` commands (other than `SelfTest`) with
    /// `TPM2_RC_TESTING`.
    Testing(u32),
    /// `TPM2_Startup` answers `TPM2_RC_FAILURE`.
    FailureMode,
    /// Field-upgrade mode: `GetCapability(TPM_PROPERTIES)` answers an
    /// empty list.
    FieldUpgrade,
    /// Execution never completes (TIS: `dataAvail` never; CRB: `start`
    /// never clears).
    NeverCompletes,
    /// The TPM abandons every command it is given (TIS: execution ends
    /// back in Ready with no response, reading `stsValid | commandReady`;
    /// CRB: `CTRL_CANCEL.invoke` reads set, as after a cancel from another
    /// agent, and `start` never clears).
    Abort,
    /// CRB: `goIdle` is never acknowledged.
    NeverIdle,
    /// CRB: a locality relinquish is never acknowledged (`locAssigned`
    /// stays set).
    LocalityStuck,
}

/// The sticky faults in force.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Faults {
    bits: u32,
}

impl Faults {
    fn bit(f: Fault) -> u32 {
        match f {
            Fault::NeverReady => 1,
            Fault::BurstCountZero => 2,
            Fault::LocalityDenied => 4,
            Fault::OversizeResponse => 8,
            Fault::UndersizeResponse => 16,
            Fault::DataExpectStuck => 32,
            Fault::CrbError => 64,
            Fault::FailureMode => 128,
            Fault::FieldUpgrade => 256,
            Fault::NeverCompletes => 512,
            Fault::Abort => 1024,
            Fault::NeverIdle => 2048,
            Fault::LocalityStuck => 4096,
            Fault::Retry(_) | Fault::Testing(_) => 0,
        }
    }
    /// Is `f` in force?
    #[must_use]
    pub fn has(&self, f: Fault) -> bool {
        let b = Self::bit(f);
        b != 0 && self.bits & b != 0
    }
}

/// The model: one interface in front of the responder.
#[derive(Debug)]
pub struct TpmModel {
    cfg: ModelConfig,
    tis: tis::TisModel,
    crb: crb::CrbModel,
    tpm: Responder,
    faults: Faults,
    bus: Presence,
}

impl TpmModel {
    /// A model with `cfg`, as after power-on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let algs: Vec<Alg> = cfg.banks.iter().flatten().copied().collect();
        let mut tpm = Responder::new(&algs, cfg.seed);
        if cfg.pre_started {
            tpm = tpm.started();
        }
        let crb = crb::CrbModel::new(cfg.crb);
        let len = match cfg.interface {
            InterfaceKind::Tis => tpm::regs::TIS_MEM_LEN,
            InterfaceKind::Crb => crb.region_len(),
        };
        Self {
            cfg,
            tis: tis::TisModel::new(cfg.tis),
            crb,
            tpm,
            faults: Faults::default(),
            bus: Presence::new(len),
        }
    }
    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Retry(n) => self.tpm.faults.retry = n,
            Fault::Testing(n) => self.tpm.faults.testing = n,
            Fault::OversizeResponse => {
                self.tpm.faults.oversize_response = true;
                self.faults.bits |= Faults::bit(f);
            }
            Fault::UndersizeResponse => {
                self.tpm.faults.undersize_response = true;
                self.faults.bits |= Faults::bit(f);
            }
            Fault::FailureMode => {
                self.tpm.faults.failure_mode = true;
                self.faults.bits |= Faults::bit(f);
            }
            Fault::FieldUpgrade => {
                self.tpm.faults.field_upgrade = true;
                self.faults.bits |= Faults::bit(f);
            }
            other => self.faults.bits |= Faults::bit(other),
        }
    }
    /// Clear every sticky fault (a vanished device stays gone).
    pub fn clear_faults(&mut self) {
        self.faults = Faults::default();
        self.tpm.faults = ResponderFaults::default();
    }
    /// The device leaves the bus: every read returns all ones, writes are
    /// dropped.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// The responder (PCR values, executed commands, startup state).
    #[must_use]
    pub fn responder(&self) -> &Responder {
        &self.tpm
    }
    /// The responder, mutably (to pre-extend a PCR, change `max_random`).
    pub fn responder_mut(&mut self) -> &mut Responder {
        &mut self.tpm
    }
    /// The TIS register set.
    #[must_use]
    pub fn tis(&self) -> &tis::TisModel {
        &self.tis
    }
    /// The CRB register set.
    #[must_use]
    pub fn crb(&self) -> &crb::CrbModel {
        &self.crb
    }
    /// Region bytes the active interface occupies.
    #[must_use]
    pub fn region_len(&self) -> usize {
        match self.cfg.interface {
            InterfaceKind::Tis => tpm::regs::TIS_MEM_LEN,
            InterfaceKind::Crb => self.crb.region_len(),
        }
    }

    fn advance(&mut self, now: Instant) {
        match self.cfg.interface {
            InterfaceKind::Tis => self.tis.advance(now, &mut self.tpm, self.faults),
            InterfaceKind::Crb => self.crb.advance(now, &mut self.tpm, self.faults),
        }
    }
}

impl Device for TpmModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        // The state machines run between ticks: catch up to the access.
        sim::catch_up(self, cx);
        match self.cfg.interface {
            InterfaceKind::Tis => self.tis.read(offset, width, self.faults),
            InterfaceKind::Crb => self.crb.read(offset, width, self.faults),
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        match self.cfg.interface {
            InterfaceKind::Tis => self.tis.write(offset, width, value, self.faults),
            InterfaceKind::Crb => self.crb.write(offset, width, value, self.faults),
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.advance(now);
        match self.cfg.interface {
            InterfaceKind::Tis => self.tis.next_event(),
            InterfaceKind::Crb => self.crb.next_event(),
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Mmio;
    use sim::Sim;

    #[test]
    fn tis_registers_at_power_on() {
        let sim = Sim::new(TpmModel::new(ModelConfig::tis().instant()), sim::DMA_BASE);
        let m = sim.mmio();
        sim.tick();
        assert_eq!(m.read8(0x0000) & 0x80, 0x80, "tpmRegValidSts");
        assert_eq!(m.read32(0x0f00), 0x0001_1af4);
        assert_eq!(m.read8(0x0f04), 1);
        // Request locality 0, immediate grant.
        m.write8(0x0000, 0x02);
        sim.tick();
        assert_eq!(m.read8(0x0000), 0xa0);
        // STS from a non-active locality reads 0xff.
        assert_eq!(m.read8(0x1018), 0xff);
        m.write8(0x0018, 0x40);
        assert_eq!(m.read8(0x0018), 0xc0);
        assert_eq!(m.read32(0x0018) >> 8 & 0xffff, 64);
    }

    #[test]
    fn crb_registers_at_power_on() {
        let sim = Sim::new(TpmModel::new(ModelConfig::crb().instant()), sim::DMA_BASE);
        let m = sim.mmio();
        assert_eq!(m.read32(0x00), 0x80);
        assert_eq!(m.read32(0x44), 2, "idle");
        assert_eq!(m.read32(0x58), 0xf80);
        assert_eq!(m.read32(0x5c), 0xFED4_0080);
        assert_eq!(m.read64(0x68), 0xFED4_0080);
        m.write32(0x08, 1);
        sim.tick();
        assert_eq!(m.read32(0x00), 0x82);
        m.write32(0x40, 1);
        sim.tick();
        assert_eq!(m.read32(0x40), 0);
        assert_eq!(m.read32(0x44), 0);
    }
}
