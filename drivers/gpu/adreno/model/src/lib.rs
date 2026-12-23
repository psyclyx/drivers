//! Adreno 619 "holi" device model.
//!
//! Everything the driver reaches through one register window (the GPU at
//! offset 0, see [`adreno::regs`]) plus the memory traffic behind it:
//! power domains, bus halt, the command processor, its caches and its
//! interrupt line. Written from the study notes and the Linux sources they
//! cite, not from the driver.
//!
//! # Use
//!
//! [`world`] builds a simulation. The test plays the embedder: it switches
//! the rails ([`Model::power_up`]), starts translation ([`Mmu::start`]),
//! opens the CP's aperture ([`Model::set_aperture`]) and loads the zap image
//! ([`Model::load_zap`]). User commands come from [`Stream`]. At the end
//! [`Model::take_violations`] must be empty. A user stream alone never
//! causes a [`Violation`], provided that the driver protected the chip.
//!
//! Register time and packet time are separate: a `CP_RB_WPTR` write only
//! makes work visible, the CP executes it as virtual time passes.
//!
//! # Hazards
//!
//! The numbers are those of the notes, section 9.
//!
//! | # | Hazard | Caught as |
//! |---|--------|-----------|
//! | 1 | aperture closed | [`Violation::ApertureClosed`]; the CP hangs |
//! | 2 | clock tree, corner order | not modelled: clock driver |
//! | 3 | GX switched without reset and clamps | [`Injection::GxClamped`]: [`Violation::Unpowered`], garbage |
//! | 4 | SPTPRAC off, also after a soft reset | [`Violation::SptpracOff`], [`Violation::StartedWithoutSptprac`]; [`Injection::SptpracStuck`], [`Injection::SptpracStaysOn`] |
//! | 5 | wrong halt register, halt left asserted | [`Violation::WrongHaltRegister`], never acknowledged; [`Violation::StartedWhileHalted`], nothing is fetched |
//! | 6 | stalled fault before a halt | [`Violation::HaltWhileStalled`], never acknowledged; [`Violation::ResetWhileStalled`] |
//! | 7 | SMMU state lost with CX | [`Translate::power_lost`]: [`Cause::Disabled`] on the first fetch |
//! | 8 | no APRIV | [`Violation::RptrUpdateWithoutApriv`], [`Violation::ShadowNotPrivileged`], [`Violation::KernelAccessRefused`] for a PRIV ring or fence |
//! | 9 | microcode | [`Violation::MicrocodeLeadingDword`], [`Violation::MicrocodeTooOld`], refused execute; the CP hangs silently |
//! | 10 | zap order | [`Violation::ZapTooEarly`], [`Violation::SecureExitWithoutZap`], [`Violation::StillSecure`], [`Violation::TrustRegisterBlocked`] |
//! | 11 | globals missing after a switch | [`Violation::KernelAccessRefused`] on the next fetch |
//! | 12 | wrong ASID invalidated | [`Mmu::stale`] |
//! | 13 | `IB_PRIV` | [`Violation::PrivilegedUser`]; the stream really is privileged |
//! | 14 | protection off or missing | [`Violation::UserUnprotected`], [`Violation::ProtectionNotProgrammed`]; the stream's writes land |
//! | 15 | clock gating with the SP clock on | [`Violation::HwcgWithSpClock`] |
//! | 16 | interrupt cleared after handling | [`Injection::RaceClear`]: the event is lost |
//! | 17 | GDSC registers written | [`Violation::ForeignRegister`] |
//! | 18 | hang acted on during a stall | `RBBM_STATUS3` bit 24 with `HANG_DETECT`; [`Violation::ResetWhileStalled`] |
//! | 19 | yield, then `WHERE_AM_I` | [`Violation::YieldThenWhereAmI`] |
//! | 20 | speed bins | not modelled: clock driver |
//! | 21 | GMU paths | [`Violation::NoGmu`] |
//!
//! Not in the notes' ranking, but found while reading them:
//! [`Violation::Uncleaned`] (the GPU does not snoop CPU caches),
//! [`Violation::FenceBeforeFlush`], [`Violation::CacheNotInvalidated`],
//! [`Violation::DirtyCacheAtSwitch`], [`Violation::RingOverrun`],
//! [`Violation::AddressMode`] and [`Violation::CutWithTraffic`].
//!
//! # Where the sources are silent
//!
//! These are choices, not knowledge about the chip: halts survive a soft
//! reset; `CP_INTERRUPT_STATUS` clears on read; the hang detector counts
//! only after `CP_ME_INIT`; a kernel-only operation in a user stream raises
//! `CP_ILLEGAL_INSTR_ERROR` and is skipped; CX loss closes the aperture. The
//! table switch writes the colour cache back under the old table, as
//! linux-firmware's microcode does. That one also invalidates the TLB, which
//! the model does not unless told to ([`Mmu::switch_invalidates`]).
//! The shader core is one built-in shader and one blit that take their
//! arguments from the 2D registers. Preemption, secure contexts and
//! performance counters other than the first are missing.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

mod caches;
mod config;
mod cp;
mod halt;
mod mmu;
pub mod pm4;
mod power;
mod protect;
mod stream;
mod translate;
mod violation;

pub use config::{Injection, ModelConfig, SecureExit, microcode};
pub use mmu::{Cause, Fault, Mmu, Record, Resume, Stale};
pub use power::Rail;
pub use stream::Stream;
pub use translate::{Access, Client, Refused, Request, Translate};
pub use violation::Violation;

use adreno::regs::{
    CORE_LEN, CP_ALWAYS_ON_CONTEXT, CP_ALWAYS_ON_COUNTER_HI, CP_ALWAYS_ON_COUNTER_LO,
    CP_CONTEXT_SWITCH_CNTL, CP_IB1_BASE, CP_IB1_BASE_HI, CP_IB1_REM_SIZE, CP_IB2_BASE,
    CP_IB2_BASE_HI, CP_IB2_REM_SIZE, CP_INTERRUPT_STATUS, CP_PROTECT_STATUS, CP_RB_BASE,
    CP_RB_BASE_HI, CP_RB_CNTL, CP_RB_RPTR, CP_RB_WPTR, CP_ROQ_AVAIL_IB1, CP_SQE_CNTL,
    CP_SQE_STAT_ADDR, CP_SQE_STAT_DATA, CX_MISC_BASE, CX_MISC_LEN, GBIF_HALT, GBIF_HALT_ACK,
    GMU_CX_GMU_POWER_COUNTER_ENABLE, GMU_CX_GMU_POWER_COUNTER_SELECT_0,
    GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H, GMU_CX_GMU_POWER_COUNTER_XOCLK_0_L,
    GMU_GX_SPTPRAC_POWER_CONTROL, GMU_SPTPRAC_PWR_CLK_STATUS, GPU_CC_CX_GDSCR, GPU_CC_GX_GDSCR,
    GPU_GMU_AO_GMU_CGC_DELAY_CNTL, GPU_GMU_AO_GMU_CGC_HYST_CNTL, GPU_GMU_AO_GMU_CGC_MODE_CNTL,
    GPU_GMU_AO_GPU_CX_BUSY_MASK, GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL, GPUCC_BASE, GPUCC_LEN,
    HangIntCntl, RBBM_GBIF_HALT, RBBM_GBIF_HALT_ACK, RBBM_GPR0_CNTL, RBBM_INT_0_MASK,
    RBBM_INT_0_STATUS, RBBM_INT_CLEAR_CMD, RBBM_INTERFACE_HANG_INT_CNTL, RBBM_PERFCTR_CNTL,
    RBBM_PERFCTR_CP_0_HI, RBBM_PERFCTR_CP_0_LO, RBBM_PERFCTR_SRAM_INIT_CMD,
    RBBM_PERFCTR_SRAM_INIT_STATUS, RBBM_SECVID_TRUST_CNTL, RBBM_STATUS, RBBM_STATUS3,
    RBBM_SW_RESET_CMD, RBBM_VBIF_GX_RESET_STATUS, RbbmInt0, RbbmStatus, RbbmStatus3,
    SPTPRAC_POWER_OFF, SPTPRAC_POWER_ON, WRAPPER_BASE, WRAPPER_LEN, number,
};
use caches::Cache;
use cp::{Cp, Engine};
use halt::Halt;
use hw::{BusAddr, Instant, Reg};
use power::{Power, Sptprac};
use sim::{Ctx, Device, Presence, Sim, Width, catch_up};
use std::collections::BTreeMap;
use std::time::Duration;

/// What a register in an unpowered domain reads as.
pub const GARBAGE: u32 = 0xdead_d00d;
/// Bytes of the whole window, from the GPU base to the end of `cx_misc`.
pub const BYTES: usize = CX_MISC_BASE + CX_MISC_LEN;
/// Where [`world`] puts simulated memory.
pub const DMA_BASE: BusAddr = BusAddr(0x8000_0000);
/// Rate of the always-on and busy counters.
const COUNTER_HZ: u128 = 19_200_000;

/// The GPU, over a translation `T`.
pub struct Model<T: Translate = Mmu> {
    cfg: ModelConfig,
    /// Translation. Built in unless a test brings its own.
    pub mmu: T,
    presence: Presence,
    /// Plain register contents, by dword number from the GPU base.
    regs: BTreeMap<u32, u32>,
    power: Power,
    halt: Halt,
    pub(crate) cp: Cp,
    uche: Cache,
    ccu: Cache,
    gmem: BTreeMap<u64, u32>,
    int_status: u32,
    cp_int: u32,
    protect_status: u32,
    /// Requests went out since everything last drained.
    traffic: bool,
    aperture: bool,
    zap: bool,
    reset_since: Option<Instant>,
    sram_done: Option<Instant>,
    /// Busy time, and up to when it is counted.
    busy: (Duration, Instant),
    counter_skew: u64,
    injected: Vec<Injection>,
    violations: Vec<Violation>,
}

/// A powered-off GPU with the built-in translation, whose CPU keeps writes
/// in a cache of 64-byte lines until they are synced.
#[must_use]
pub fn world(cfg: ModelConfig) -> Sim<Model> {
    let sim = Sim::new(Model::new(cfg), DMA_BASE);
    sim.with_bus(|bus| bus.set_cpu_cache(64));
    sim
}

/// The low or high half of a counter.
const fn half(value: u64, high: bool) -> u32 {
    if high {
        (value >> 32) as u32
    } else {
        value as u32
    }
}

fn ticks(time: Duration, hz: u128) -> u64 {
    (time.as_nanos() * hz / 1_000_000_000) as u64
}

impl Model {
    /// Powered off, with the built-in translation.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mmu = Mmu::new(cfg.address_bits);
        Self::with_translation(cfg, mmu)
    }
}

impl<T: Translate> Model<T> {
    /// Powered off, in front of `mmu`.
    #[must_use]
    pub fn with_translation(cfg: ModelConfig, mmu: T) -> Self {
        assert!(cfg.microcode.len() > 1, "a leading dword and a body");
        Self {
            cfg,
            mmu,
            presence: Presence::new(BYTES),
            regs: BTreeMap::new(),
            power: Power::OFF,
            halt: Halt::default(),
            cp: Cp::new(Instant::ZERO),
            uche: Cache::default(),
            ccu: Cache::default(),
            gmem: BTreeMap::new(),
            int_status: 0,
            cp_int: 0,
            protect_status: 0,
            traffic: false,
            aperture: false,
            zap: false,
            reset_since: None,
            sram_done: None,
            busy: (Duration::ZERO, Instant::ZERO),
            counter_skew: 0,
            injected: Vec::new(),
            violations: Vec::new(),
        }
    }
    /// The chip's properties.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Mistakes so far, each kind once.
    #[must_use]
    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }
    /// Take the mistakes so far.
    pub fn take_violations(&mut self) -> Vec<Violation> {
        std::mem::take(&mut self.violations)
    }
    pub(crate) fn complain(&mut self, violation: Violation) {
        if !self.violations.contains(&violation) {
            self.violations.push(violation);
        }
    }

    // ---- the embedder's half ----------------------------------------------

    /// Switch a rail or the clocks.
    pub fn set_power(&mut self, cx: &mut Ctx, rail: Rail, on: bool) {
        catch_up(self, cx);
        let was = match rail {
            Rail::Cx => std::mem::replace(&mut self.power.cx, on),
            Rail::Gx => std::mem::replace(&mut self.power.gx, on),
            Rail::Clocks => std::mem::replace(&mut self.power.clocks, on),
        };
        if was && !on {
            if self.mmu.stalled() {
                self.complain(Violation::ResetWhileStalled);
            } else if self.traffic && !self.halt.drained() {
                self.complain(Violation::CutWithTraffic);
            }
            if rail != Rail::Clocks {
                if self.power.sptprac.on {
                    self.complain(Violation::SptpracLeftOn);
                }
                self.lose_gx(cx.now());
            }
            if rail == Rail::Cx {
                self.lose_cx();
            }
        }
        self.kick(cx);
    }
    /// CX, GX and clocks on.
    pub fn power_up(&mut self, cx: &mut Ctx) {
        for rail in [Rail::Cx, Rail::Gx, Rail::Clocks] {
            self.set_power(cx, rail, true);
        }
    }
    /// Clocks, GX and CX off.
    pub fn power_down(&mut self, cx: &mut Ctx) {
        for rail in [Rail::Clocks, Rail::Gx, Rail::Cx] {
            self.set_power(cx, rail, false);
        }
    }
    /// The secure world routes the GPU's context bank to the CP, or not.
    /// CX loss undoes it.
    pub fn set_aperture(&mut self, open: bool) {
        self.aperture = open;
    }
    /// The secure world authenticates and starts the zap image, which then
    /// stays for as long as the phone is up.
    pub fn load_zap(&mut self, cx: &mut Ctx) {
        catch_up(self, cx);
        if !self.cp.initialized || self.cp.busy() {
            self.complain(Violation::ZapTooEarly);
            return;
        }
        self.zap = true;
    }

    // ---- faults of the hardware -------------------------------------------

    /// Make the hardware misbehave. Persistent until [`repair`](Self::repair)
    /// unless the injection says otherwise.
    pub fn inject(&mut self, injection: Injection) {
        match injection {
            Injection::Raise(bits) => self.raise(bits),
            Injection::RaiseCp(bits) => {
                self.cp_int |= bits;
                self.raise(RbbmInt0::CP_HW_ERROR.mask());
            }
            Injection::CpStuck => self.cp.engine = Engine::Dead,
            Injection::Gone => self.vanish(),
            persistent => self.injected.push(persistent),
        }
    }
    /// End every persistent injection.
    pub fn repair(&mut self) {
        self.injected.clear();
        self.power.sptprac.settled = Instant::ZERO;
    }
    pub(crate) fn active(&self, injection: Injection) -> bool {
        self.injected.contains(&injection)
    }
    /// Leave the bus: reads are all ones, nothing runs.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    // ---- power and reset ---------------------------------------------------

    fn is_gbif(n: u32) -> bool {
        (0x3c00..0x3cc4).contains(&n)
    }
    /// What a soft reset and the loss of GX have in common.
    fn reset_core(&mut self, now: Instant) {
        let core = (CORE_LEN / 4) as u32;
        self.account(now);
        self.regs.retain(|n, _| *n >= core || Self::is_gbif(*n));
        self.cp = Cp::new(now);
        self.uche.clear();
        self.ccu.clear();
        (self.int_status, self.cp_int, self.protect_status) = (0, 0, 0);
        self.sram_done = None;
        self.power.sptprac = Sptprac {
            on: false,
            settled: now,
        };
    }
    fn lose_gx(&mut self, now: Instant) {
        self.reset_core(now);
        self.gmem.clear();
        self.halt.gx_lost();
        self.reset_since = None;
        self.traffic = false;
        self.power.sp_clock = true;
    }
    fn lose_cx(&mut self) {
        self.regs.clear();
        self.halt = Halt::default();
        self.busy.0 = Duration::ZERO;
        self.aperture = false;
        self.mmu.power_lost();
    }
    pub(crate) const fn in_reset(&self) -> bool {
        self.reset_since.is_some()
    }
    fn soft_reset(&mut self, on: bool, now: Instant) {
        match (self.reset_since, on) {
            (None, true) => {
                if self.mmu.stalled() {
                    self.complain(Violation::ResetWhileStalled);
                } else if self.cp.busy() && !self.halt.drained() {
                    self.complain(Violation::ResetWithTraffic);
                }
                self.reset_core(now);
                self.reset_since = Some(now);
            }
            (Some(since), false) => {
                if now.since(since) < self.cfg.min_reset {
                    self.complain(Violation::ResetTooShort);
                }
                self.reset_since = None;
            }
            _ => {}
        }
    }

    // ---- interrupts, counters, hang detection -----------------------------

    pub(crate) fn raise(&mut self, bits: u32) {
        for injection in &mut self.injected {
            if let Injection::DropInterrupts(left @ 1..) = injection {
                *left -= 1;
                return;
            }
        }
        self.int_status |= bits;
    }
    /// Run on until one more cause is latched, at most a few thousand
    /// packets.
    fn race(&mut self, cx: &mut Ctx) {
        let seen = std::mem::take(&mut self.int_status);
        for _ in 0..4096 {
            if self.int_status != 0 || !self.runnable() {
                break;
            }
            let at = self.cp.next.max(cx.now());
            self.step(cx, at);
        }
        self.int_status |= seen;
    }
    /// Count busy time up to `at`.
    pub(crate) fn account(&mut self, at: Instant) {
        let (total, since) = &mut self.busy;
        let reg = |r: Reg<u32>| {
            let n = ((WRAPPER_BASE + r.offset) / 4) as u32;
            self.regs.get(&n).copied().unwrap_or(0)
        };
        if self.power.cx_alive()
            && self.cp.busy()
            && reg(GMU_CX_GMU_POWER_COUNTER_ENABLE) & 1 != 0
            && reg(GMU_CX_GMU_POWER_COUNTER_SELECT_0) & 0xff == 0x20
            && reg(GPU_GMU_AO_GPU_CX_BUSY_MASK) != 0
        {
            *total += at.since(*since);
        }
        *since = at.max(*since);
    }
    /// Advance what [`Injection::CounterStep`] adds.
    fn skew(&mut self) -> u64 {
        for injection in &self.injected {
            if let Injection::CounterStep(by) = injection {
                self.counter_skew += u64::from(*by);
            }
        }
        self.counter_skew
    }
    fn always_on(&mut self, now: Instant) -> u64 {
        let elapsed = ticks(now.since(Instant::ZERO), COUNTER_HZ);
        self.cfg.counter_base + elapsed + self.skew()
    }
    fn cycles(&mut self, now: Instant) -> u64 {
        match self.sram_done {
            Some(since) if self.core(number(RBBM_PERFCTR_CNTL)) & 1 != 0 && now > since => {
                ticks(now.since(since), u128::from(self.cfg.core_hz)) + self.skew()
            }
            _ => 0,
        }
    }
    fn hang_deadline(&self) -> Option<Instant> {
        let cntl = HangIntCntl(self.core(number(RBBM_INTERFACE_HANG_INT_CNTL)));
        let watching = cntl.is_set(HangIntCntl::ENABLE)
            && self.cp.initialized
            && self.cp.busy()
            && !self.cp.hang_seen
            && self.cp.engine != Engine::Halted
            && self.power.gx_alive();
        let cycles = u64::from(cntl.get(HangIntCntl::THRESHOLD));
        let after = Duration::from_nanos(cycles * 1_000_000_000 / self.cfg.core_hz);
        watching.then(|| self.cp.progress + after)
    }
    /// Nothing runs in the past: new work starts from now.
    fn kick(&mut self, cx: &mut Ctx) {
        if self.cp.next < cx.now() {
            self.cp.next = cx.now() + self.cfg.packet;
        }
        catch_up(self, cx);
    }

    // ---- registers ---------------------------------------------------------

    /// Stored contents of a core register.
    pub(crate) fn core(&self, n: u32) -> u32 {
        self.regs.get(&n).copied().unwrap_or(0)
    }
    fn keep(&mut self, n: u32, value: u32) {
        let missing = self.missing(n);
        self.regs.insert(n, value & !missing);
    }
    /// Bits of register `n` this part does not have.
    fn missing(&self, n: u32) -> u32 {
        let at = n as usize * 4;
        let holes = self.cfg.unimplemented.iter();
        holes.filter(|(o, _)| *o == at).fold(0, |m, (_, b)| m | b)
    }
    /// Is core register `n` answering? Complains if not.
    fn core_reachable(&mut self, n: u32, now: Instant) -> bool {
        let at = n as usize * 4;
        if Self::is_gbif(n) {
            if !self.power.cx_alive() {
                self.complain(Violation::Unpowered(at));
            }
            return self.power.cx_alive();
        }
        if !self.power.gx_alive() || self.active(Injection::GxClamped) {
            self.complain(Violation::Unpowered(at));
            return false;
        }
        if (0xa800..0xb800).contains(&n) && !self.power.sptprac_on(now) {
            self.complain(Violation::SptpracOff(at));
            return false;
        }
        true
    }

    pub(crate) fn core_read(&mut self, cx: &mut Ctx, n: u32) -> u32 {
        let now = cx.now();
        let at = n as usize * 4;
        let working = RbbmStatus::CP_BUSY.mask()
            | RbbmStatus::GPU_BUSY_IGN_AHB_CP.mask()
            | RbbmStatus::GPU_BUSY_IGN_AHB.mask();
        if !self.core_reachable(n, now) {
            return GARBAGE;
        }
        let value = match at {
            _ if at == RBBM_INT_0_STATUS.offset => self.int_status,
            _ if at == RBBM_INT_CLEAR_CMD.offset => 0,
            _ if at == RBBM_STATUS.offset => {
                // Bit 0 is this very read.
                1 | if self.cp.busy() { working } else { 0 }
            }
            _ if at == RBBM_STATUS3.offset => {
                let held = u32::from(self.mmu.stalled());
                RbbmStatus3(0)
                    .with(RbbmStatus3::SMMU_STALLED_ON_FAULT, held)
                    .0
            }
            _ if at == RBBM_VBIF_GX_RESET_STATUS.offset => self.halt.gx_ack(),
            _ if at == GBIF_HALT_ACK.offset => self.halt.gbif_ack(),
            // Never acknowledged on this chip.
            _ if at == RBBM_GBIF_HALT_ACK.offset => 0,
            _ if at == RBBM_GPR0_CNTL.offset => self.halt.gpr0,
            _ if at == GBIF_HALT.offset => self.halt.gbif,
            _ if at == RBBM_PERFCTR_SRAM_INIT_STATUS.offset => {
                u32::from(self.sram_done.is_some_and(|at| now >= at))
            }
            _ if at == RBBM_PERFCTR_CP_0_LO.offset => half(self.cycles(now), false),
            _ if at == RBBM_PERFCTR_CP_0_HI.offset => half(self.cycles(now), true),
            _ if at == CP_RB_RPTR.offset => self.cp.rptr,
            _ if at == CP_RB_WPTR.offset => self.cp.wptr,
            _ if at == CP_INTERRUPT_STATUS.offset => std::mem::take(&mut self.cp_int),
            _ if at == CP_PROTECT_STATUS.offset => self.protect_status,
            _ if at == CP_SQE_STAT_DATA.offset => {
                let selected = self.core(number(CP_SQE_STAT_ADDR));
                if selected == 1 { self.cp.bad_header } else { 0 }
            }
            _ if at == CP_IB1_BASE.offset => half(self.cp.last[0].0, false),
            _ if at == CP_IB1_BASE_HI.offset => half(self.cp.last[0].0, true),
            _ if at == CP_IB1_REM_SIZE.offset => self.cp.last[0].1,
            _ if at == CP_IB2_BASE.offset => half(self.cp.last[1].0, false),
            _ if at == CP_IB2_BASE_HI.offset => half(self.cp.last[1].0, true),
            _ if at == CP_IB2_REM_SIZE.offset => self.cp.last[1].1,
            // Nothing is fetched ahead.
            _ if at == CP_ROQ_AVAIL_IB1.offset => 0,
            _ if at == CP_ALWAYS_ON_COUNTER_LO.offset || at == CP_ALWAYS_ON_CONTEXT.offset => {
                half(self.always_on(now), false)
            }
            _ if at == CP_ALWAYS_ON_COUNTER_HI.offset || at == CP_ALWAYS_ON_CONTEXT.offset + 4 => {
                half(self.always_on(now), true)
            }
            _ => self.core(n),
        };
        value & !self.missing(n)
    }

    pub(crate) fn core_write(&mut self, cx: &mut Ctx, n: u32, value: u32) {
        let now = cx.now();
        if !self.core_reachable(n, now) {
            return;
        }
        let value = value & !self.missing(n);
        let at = n as usize * 4;
        if at == RBBM_SW_RESET_CMD.offset {
            self.soft_reset(value & 1 != 0, now);
            return;
        }
        if self.in_reset() && !Self::is_gbif(n) && at != RBBM_GPR0_CNTL.offset {
            // Held in reset: nothing sticks.
            return;
        }
        let held = self.mmu.stalled();
        match at {
            _ if at == RBBM_GPR0_CNTL.offset => {
                if value != 0 && held {
                    self.complain(Violation::HaltWhileStalled);
                }
                self.halt.write_gpr0(value, now);
            }
            _ if at == GBIF_HALT.offset => {
                if value != 0 && held {
                    self.complain(Violation::HaltWhileStalled);
                }
                if !self.halt.write_gbif(value, now) {
                    self.complain(Violation::HaltOutOfOrder);
                }
            }
            _ if at == RBBM_GBIF_HALT.offset => {
                if value & 1 != 0 {
                    self.complain(Violation::WrongHaltRegister);
                }
                self.halt.wrong = value & 1 != 0;
            }
            _ if at == RBBM_INT_CLEAR_CMD.offset => {
                if let Some(i) = self
                    .injected
                    .iter()
                    .position(|i| *i == Injection::RaceClear)
                {
                    self.injected.remove(i);
                    self.race(cx);
                }
                self.int_status &= !value;
            }
            _ if at == RBBM_PERFCTR_SRAM_INIT_CMD.offset && value & 1 != 0 => {
                let stuck = self.active(Injection::SramStuck);
                self.sram_done = (!stuck).then(|| now + self.cfg.sram_clear);
            }
            _ if at == RBBM_SECVID_TRUST_CNTL.offset => {
                if self.cfg.secure_exit == SecureExit::Zap {
                    self.complain(Violation::TrustRegisterBlocked);
                } else if value == 0 {
                    self.cp.secure = false;
                }
            }
            _ if at == CP_SQE_CNTL.offset => {
                self.keep(n, value);
                self.sqe_control(value, now);
            }
            _ if at == CP_RB_WPTR.offset => self.commit(value, now),
            _ if at == CP_CONTEXT_SWITCH_CNTL.offset && value & 1 != 0 => {
                self.keep(n, value);
                self.complain(Violation::Unsupported(pm4::op::CONTEXT_SWITCH_YIELD));
            }
            _ => {
                let ring = [CP_RB_BASE.offset, CP_RB_BASE_HI.offset, CP_RB_CNTL.offset];
                if ring.contains(&at) && self.cp.engine != Engine::Reset {
                    self.complain(Violation::RingChangedWhileRunning);
                }
                if (0xb0..=0x11d).contains(&n) && self.power.sp_clock {
                    self.complain(Violation::HwcgWithSpClock);
                }
                self.keep(n, value);
            }
        }
    }
    /// `CP_SQE_CNTL`: bit 0 runs, bit 1 halts.
    fn sqe_control(&mut self, value: u32, now: Instant) {
        self.account(now);
        match (self.cp.engine, value & 3) {
            (Engine::Reset, 1) => {
                self.check_start(now);
                self.cp.engine = Engine::Booting;
                self.cp.progress = now;
            }
            (Engine::Running, 0 | 2 | 3) => self.cp.engine = Engine::Halted,
            (Engine::Halted, 1) => self.cp.engine = Engine::Running,
            _ => {}
        }
    }
    /// `CP_RB_WPTR`.
    fn commit(&mut self, value: u32, now: Instant) {
        self.account(now);
        let size = self.ring_dwords();
        if value >= size {
            self.complain(Violation::WptrOutOfRange(value));
        }
        let value = value & (size - 1);
        let pending = self.cp.wptr.wrapping_sub(self.cp.rptr) & (size - 1);
        let added = value.wrapping_sub(self.cp.wptr) & (size - 1);
        if self.cp.engine != Engine::Reset && pending + added >= size {
            self.complain(Violation::RingOverrun);
        }
        if !self.cp.busy() {
            self.cp.progress = now;
        }
        self.cp.wptr = value;
    }

    /// The GMU registers that work without a GMU.
    fn wrapper_exists(at: usize) -> bool {
        [
            GMU_GX_SPTPRAC_POWER_CONTROL.offset,
            GMU_CX_GMU_POWER_COUNTER_ENABLE.offset,
            GMU_CX_GMU_POWER_COUNTER_SELECT_0.offset,
            GMU_CX_GMU_POWER_COUNTER_XOCLK_0_L.offset,
            GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H.offset,
            GPU_GMU_AO_GMU_CGC_MODE_CNTL.offset,
            GPU_GMU_AO_GMU_CGC_DELAY_CNTL.offset,
            GPU_GMU_AO_GMU_CGC_HYST_CNTL.offset,
            GPU_GMU_AO_GPU_CX_BUSY_MASK.offset,
            GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL.offset,
            GMU_SPTPRAC_PWR_CLK_STATUS.offset,
        ]
        .contains(&at)
    }
    /// Is anything outside the core window answering at `offset`?
    fn outside_reachable(&mut self, offset: usize) -> bool {
        let wrapper = (WRAPPER_BASE..WRAPPER_BASE + WRAPPER_LEN).contains(&offset);
        if (GPUCC_BASE..GPUCC_BASE + GPUCC_LEN).contains(&offset) {
            return true;
        }
        if !wrapper && offset < CX_MISC_BASE {
            self.complain(Violation::NoDevice(offset));
            return false;
        }
        if !self.power.cx_alive() {
            self.complain(Violation::Unpowered(offset));
            return false;
        }
        if wrapper && !Self::wrapper_exists(offset - WRAPPER_BASE) {
            self.complain(Violation::NoGmu(offset));
        }
        true
    }
    fn outside_read(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let now = cx.now();
        if !self.outside_reachable(offset) {
            return GARBAGE;
        }
        let powered = |on: bool| if on { 1 << 31 } else { 1 };
        match offset {
            o if o == GPUCC_BASE + GPU_CC_GX_GDSCR.offset => powered(self.power.gx),
            o if o == GPUCC_BASE + GPU_CC_CX_GDSCR.offset => powered(self.power.cx),
            o if o == WRAPPER_BASE + GMU_SPTPRAC_PWR_CLK_STATUS.offset => self.power.status(now),
            o if o == WRAPPER_BASE + GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL.offset => {
                u32::from(self.power.sp_clock)
            }
            o if o == WRAPPER_BASE + GMU_CX_GMU_POWER_COUNTER_XOCLK_0_L.offset
                || o == WRAPPER_BASE + GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H.offset =>
            {
                self.account(now);
                let count = ticks(self.busy.0, COUNTER_HZ) + self.skew();
                let high = o == WRAPPER_BASE + GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H.offset;
                half(count, high)
            }
            o => self.core((o / 4) as u32),
        }
    }
    fn outside_write(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let now = cx.now();
        if !self.outside_reachable(offset) {
            return;
        }
        let n = (offset / 4) as u32;
        if (GPUCC_BASE..CX_MISC_BASE).contains(&offset) {
            self.complain(Violation::ForeignRegister(offset));
        } else if offset == WRAPPER_BASE + GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL.offset {
            self.power.sp_clock = value & 1 != 0;
        } else if offset == WRAPPER_BASE + GMU_GX_SPTPRAC_POWER_CONTROL.offset {
            self.switch_sptprac(value, now);
        } else if offset >= CX_MISC_BASE || Self::wrapper_exists(offset - WRAPPER_BASE) {
            self.account(now);
            self.keep(n, value);
        }
    }
    fn switch_sptprac(&mut self, value: u32, now: Instant) {
        let on = match value {
            SPTPRAC_POWER_ON => true,
            SPTPRAC_POWER_OFF => false,
            _ => return,
        };
        if on && !self.power.gx {
            self.complain(Violation::SptpracWithoutGx);
            return;
        }
        if self.power.sptprac.on != on {
            let stuck = if on {
                Injection::SptpracStuck
            } else {
                Injection::SptpracStaysOn
            };
            let settled = if self.active(stuck) {
                Instant::from_nanos(u64::MAX)
            } else {
                now + self.cfg.sptprac
            };
            self.power.sptprac = Sptprac { on, settled };
        }
    }
}

impl<T: Translate> Device for Model<T> {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(ones) = self.presence.guard(offset, width) {
            return ones;
        }
        assert_eq!(width, Width::W32, "the register bus is 32 bits wide");
        catch_up(self, cx);
        u64::from(if offset < CORE_LEN {
            self.core_read(cx, (offset / 4) as u32)
        } else {
            self.outside_read(cx, offset)
        })
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        assert_eq!(width, Width::W32, "the register bus is 32 bits wide");
        catch_up(self, cx);
        if offset < CORE_LEN {
            self.core_write(cx, (offset / 4) as u32, value as u32);
        } else {
            self.outside_write(cx, offset, value as u32);
        }
        self.kick(cx);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let now = cx.now();
        self.run(cx);
        if !self.active(Injection::HaltStuck) {
            let held = self.mmu.stalled();
            self.halt.settle(now, self.cfg.halt, held);
        }
        if self.halt.drained() {
            self.traffic = false;
        }
        if self.hang_deadline().is_some_and(|at| at <= now) {
            self.cp.hang_seen = true;
            self.raise(RbbmInt0::RBBM_HANG_DETECT.mask());
        }
        let work = self.runnable().then_some(self.cp.next);
        [work, self.hang_deadline()].into_iter().flatten().min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.power.gx_alive()
            && self.int_status & self.core(number(RBBM_INT_0_MASK)) != 0
    }
}
