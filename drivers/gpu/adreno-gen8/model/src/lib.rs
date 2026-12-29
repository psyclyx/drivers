//! Adreno 840 device model.
//!
//! Everything the driver reaches through the GPU's registers plus the memory
//! traffic behind it: power, the GMU's firmware and its messages, the
//! resource controller, the bus halt, the two threads of the command
//! processor, and the interrupt lines. Written from the vendor and upstream
//! sources, not from the driver.
//!
//! # Use
//!
//! [`world`] builds a simulation. The test plays the embedder: it maps
//! memory (`maps.map` and `maps.map_gmu` of the [`Model`]), switches CX
//! ([`Model::power_up`]), opens the aperture ([`Model::set_aperture`]) and
//! loads the zap image ([`Model::load_zap`]). User commands come from
//! [`Stream`]. At the end [`Model::take_violations`] must be empty.
//!
//! # What it is for
//!
//! | Behaviour | Seen as |
//! |-----------|---------|
//! | the core collapses when idle; a write pointer is dropped and wakes it | the fence status, and work that never runs |
//! | BV runs ahead of BR, each with its own cache | data that is missing when the fence is seen |
//! | the table changes under both | [`Violation::SwitchWhileBinning`] |
//! | the firmware reads its image, the queues and the log through its own map | it does not boot |
//! | ring packets have privilege, streams do not | [`Fault`] of a stream that writes the fence |
//! | secure mode | [`Violation::StillSecure`], a guard register that did not stick |
//! | votes, bus and rails on the way down | [`Violation::VotesLeftOn`], [`Violation::CutWithTraffic`], [`Violation::CoreLeftOn`] |
//!
//! # Where the sources are silent
//!
//! These are choices, not knowledge about the chip: how long anything takes;
//! that the core does not collapse while an enabled interrupt is latched;
//! that registers keep their contents through a collapse (the list of what
//! to restore is compared instead); that `CP_WAIT_TIMESTAMP` compares with
//! wrap; that a refused register write is dropped and the stream goes on.
//! The firmware is an imitation that knows the messages the driver sends.
//! There is no shader core: [`Stream`] has packets that stand for draws.
//! Its scheduler is one too: it runs one submission at a time and can put one
//! aside for a more urgent one. Preemption by the host's own ring and secure
//! contexts are missing.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

mod cp;
mod fences;
mod gmu;
mod maps;
mod sched;
mod stream;
mod switch;
mod violation;

pub use fences::Fired;
pub use gmu::firmware;
pub use maps::{Client, Fault};
pub use stream::Stream;
pub use violation::{Injection, Violation};

use adreno_gen8::Chip;
use adreno_gen8::chip::CHIPS;
use adreno_gen8::regs::{self, RbbmInt0, number};
use cp::{Cp, Engine};
use gmu::Firmware;
use hw::time::{Instant, us};
use hw::{BusAddr, Reg};
use maps::Maps;
use sched::Granted;
use sim::{Ctx, Device, Presence, Sim, Width, catch_up};
use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;
use switch::is_switch;

/// What a register without power reads as.
pub const GARBAGE: u32 = 0xdead_d00d;
/// Bytes from the GPU's base to the end of its last window.
pub const BYTES: usize = regs::MISC_BASE + regs::MISC_LEN;
/// Where [`world`] puts simulated memory.
pub const DMA_BASE: BusAddr = BusAddr(0x8000_0000);

/// How the platform leaves secure mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SecureExit {
    /// With the zap image.
    Zap,
    /// Through the register.
    TrustRegister,
}

/// The part and its surroundings.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// The chip.
    pub chip: &'static Chip,
    /// Slices the fuses leave.
    pub slices: u32,
    /// `GPU_CX_MISC_SW_FUSE_VALUE`.
    pub fuses: u32,
    /// Secure mode.
    pub secure_exit: SecureExit,
    /// Minor version of the message protocol.
    pub protocol: u32,
    /// The firmware votes for average bandwidth.
    pub averages: bool,
    /// Core clock, for the hang detector.
    pub core_hz: u64,
    /// Time per packet of BR and of BV.
    pub packet: [Duration; 2],
    /// A page fault holds its transaction.
    pub stall: bool,
}

impl ModelConfig {
    /// The OnePlus 15's, with all slices and everything fused on.
    #[must_use]
    pub fn canoe() -> Self {
        let chip = &CHIPS[0];
        Self {
            chip,
            slices: 0b111,
            fuses: 7,
            secure_exit: SecureExit::Zap,
            protocol: 5,
            averages: true,
            core_hz: 1_200_000_000,
            packet: [Duration::from_nanos(50), Duration::from_nanos(20)],
            stall: true,
        }
    }
}

/// The first word of the microcode proper.
pub(crate) const MAGIC: u32 = 0x5351_4538;

/// What that file says of a context record. The real one is much larger.
const RECORD_KIB: u32 = 18 * 1024 + 4;

/// A microcode file.
#[must_use]
pub fn microcode() -> Vec<u8> {
    microcode_with(RECORD_KIB)
}

/// One whose context records take this many KiB, for tests that build many.
#[must_use]
pub fn microcode_with(record_kib: u32) -> Vec<u8> {
    // The last ones say how large a context record is, counted from the
    // second.
    let words = [
        0xffff_ffff,
        0x0840_01a3,
        MAGIC,
        0,
        0,
        0,
        0xc00a_dded,
        0xc000_0007,
        0x1001,
        1 << 16 | 3,
        0,
        0,
        0x8002_0000,
        record_kib,
        16,
    ];
    words.iter().flat_map(|w: &u32| w.to_le_bytes()).collect()
}

/// Something that happens later.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Event {
    Boot,
    TakeQueues,
    Messages,
    Hold,
    Wake,
    Collapse,
    RsccSleep,
    RsccWake,
    ClientHalt,
    ArbHalt,
    Reinit,
    Gating,
    CountersClear,
    /// The firmware has finished waking the core.
    Active,
    /// The command processor is in the other ring.
    Changed,
    /// The contexts of a level have work.
    Work(u8, bool),
    /// The firmware looks for fences to signal, and signalled ones.
    Look,
    /// It asks about those it waits for.
    Doubt,
    /// The firmware looks how long something has run.
    Patience,
}

/// The GPU.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    /// Page tables and what went wrong with them.
    pub maps: Maps,
    /// Contents by register number from the GPU's base, and by pipe for
    /// those that are banked.
    regs: BTreeMap<(u8, u32), u32>,
    cx: bool,
    gx: bool,
    gmu: Firmware,
    /// Memory the firmware has been given.
    granted: Granted,
    cp: Cp,
    events: Vec<(Instant, Event)>,
    int_status: u32,
    aperture: bool,
    zap: bool,
    /// Bus requests were made since it last drained.
    traffic: bool,
    halt_ack: u32,
    reinit: bool,
    busy: (Duration, Instant),
    injected: Vec<Injection>,
    violations: Vec<Violation>,
    /// Fences of the table that are signalled, and those of them that the
    /// firmware has not heard of.
    signalled: BTreeSet<u32>,
    unnoticed: BTreeSet<u32>,
    fired: Vec<Fired>,
}

/// A powered-off GPU whose CPU keeps each written word to itself until it is
/// synced.
#[must_use]
pub fn world(cfg: ModelConfig) -> Sim<Model> {
    let sim = coherent(cfg);
    // One word per line: the message queues have words of both sides next to
    // each other, for which real hardware needs uncached memory.
    sim.with_bus(|bus| bus.set_cpu_cache(4));
    sim
}

/// The same without a CPU cache, which costs most of the time of a test.
#[must_use]
pub fn coherent(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}

const fn at<T>(base: usize, reg: Reg<T>) -> usize {
    base + reg.offset
}
const fn g<T>(reg: Reg<T>) -> usize {
    at(regs::GMU_BASE, reg)
}
const fn m<T>(reg: Reg<T>) -> usize {
    at(regs::MISC_BASE, reg)
}
const fn r<T>(reg: Reg<T>) -> usize {
    at(regs::RSCC_BASE, reg)
}

impl Model {
    /// Powered off.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            maps: Maps::new(cfg.stall),
            cfg,
            presence: Presence::new(BYTES),
            regs: BTreeMap::new(),
            cx: false,
            gx: false,
            gmu: Firmware::default(),
            granted: Granted::new(),
            signalled: BTreeSet::new(),
            unnoticed: BTreeSet::new(),
            fired: Vec::new(),
            cp: Cp::default(),
            events: Vec::new(),
            int_status: 0,
            aperture: false,
            zap: false,
            traffic: false,
            halt_ack: 0,
            reinit: false,
            busy: (Duration::ZERO, Instant::ZERO),
            injected: Vec::new(),
            violations: Vec::new(),
        }
    }
    /// The part.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Mistakes since the last call, each once.
    pub fn take_violations(&mut self) -> Vec<Violation> {
        std::mem::take(&mut self.violations)
    }
    fn complain(&mut self, v: Violation) {
        if !self.violations.contains(&v) {
            self.violations.push(v);
        }
    }

    // ---- the embedder's half ----------------------------------------------

    /// CX, its clocks and the SMMU on, with `ttbr0` in the streams' bank.
    pub fn power_up(&mut self, cx: &mut Ctx, ttbr0: u64) {
        catch_up(self, cx);
        self.cx = true;
        self.maps.start(ttbr0);
    }
    /// CX off, and with it everything that is not already.
    pub fn power_down(&mut self, cx: &mut Ctx) {
        catch_up(self, cx);
        if self.gx {
            self.complain(Violation::CoreLeftOn);
        }
        if self.traffic && self.halt_ack & 2 == 0 && !self.active(Injection::HaltStuck) {
            self.complain(Violation::CutWithTraffic);
        }
        if self.gmu.votes && !self.active(Injection::RsccStuck) {
            self.complain(Violation::VotesLeftOn);
        }
        let asleep = self.gmu.rscc_asleep;
        self.lose_core(cx.now());
        self.cx = false;
        self.regs.clear();
        self.events.clear();
        self.gmu = Firmware::default();
        self.gmu.rscc_asleep = asleep;
        self.aperture = false;
        self.traffic = false;
        self.halt_ack = 0;
        self.reinit = false;
        self.busy.0 = Duration::ZERO;
        self.maps.power_lost();
    }
    /// The owner of the GX switch turns the core off.
    pub fn cut_core(&mut self, cx: &mut Ctx) {
        catch_up(self, cx);
        self.lose_core(cx.now());
    }
    /// Is GX on?
    #[must_use]
    pub const fn core_on(&self) -> bool {
        self.gx
    }
    /// The secure world lets the command processor change the table, or not.
    pub fn set_aperture(&mut self, open: bool) {
        self.aperture = open;
    }
    /// The secure world authenticates and starts the zap image.
    pub fn load_zap(&mut self, cx: &mut Ctx) {
        catch_up(self, cx);
        if !self.cp.initialized || self.cp.busy() {
            self.complain(Violation::ZapTooEarly);
            return;
        }
        self.zap = true;
    }
    /// The SMMU's owner ends the transaction that a fault holds.
    pub fn terminate(&mut self) {
        self.maps.stalled = false;
    }

    // ---- faults of the hardware -------------------------------------------

    /// Make the hardware misbehave.
    pub fn inject(&mut self, cx: &mut Ctx, what: Injection) {
        catch_up(self, cx);
        match what {
            Injection::Raise(bits) => self.raise(bits),
            Injection::CpStuck => self.cp.engine = Engine::Dead,
            Injection::Assert => self.gmu_asserts(),
            Injection::Trace(word) => self.gmu_trace(cx, word),
            Injection::Bad(error) => self.sched_fails(cx, error, &[(3, 1 << 12)]),
            other => self.injected.push(other),
        }
    }
    /// End every injection.
    pub fn repair(&mut self) {
        self.injected.clear();
    }
    fn active(&self, what: Injection) -> bool {
        self.injected.contains(&what)
    }
    /// Take an injection that works once.
    fn once<T>(&mut self, pick: impl Fn(&Injection) -> Option<T>) -> Option<T> {
        let i = self.injected.iter().position(|i| pick(i).is_some())?;
        pick(&self.injected.remove(i))
    }
    /// Leave the bus: reads are all ones, nothing runs.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    // ---- power -------------------------------------------------------------

    /// The core loses its contents.
    fn lose_core(&mut self, now: Instant) {
        self.account(now);
        self.gx = false;
        let core = (regs::CORE_LEN / 4) as u32;
        self.regs.retain(|(_, n), _| *n >= core || is_bus(*n));
        let changes = self.cp.changes;
        self.cp = Cp::default();
        self.cp.changes = changes;
        self.int_status = 0;
        let mine = |e: &Event| {
            use Event::{Active, Changed, Collapse, CountersClear, Gating};
            !matches!(e, Active | Changed | Collapse | CountersClear | Gating)
        };
        self.events.retain(|(_, e)| mine(e));
    }
    fn later(&mut self, now: Instant, after: Duration, what: Event) {
        self.events.retain(|(_, e)| *e != what);
        self.events.push((now + after, what));
    }
    fn account(&mut self, now: Instant) {
        let counting = self.get(g(regs::GMUCX_POWER_COUNTER_ENABLE)) & 1 != 0
            && self.get(g(regs::GMUCX_POWER_COUNTER_SELECT_XOCLK_0)) & 0xff == 0x20;
        if self.gx && self.cp.busy() && counting {
            self.busy.0 += now.since(self.busy.1);
        }
        self.busy.1 = now;
    }
    /// The core is idle and nobody keeps it.
    fn may_collapse(&self) -> bool {
        let wanted = self.int_status & self.get(regs::RBBM_INT_0_MASK.offset);
        self.gx
            && self.gmu.collapse.is_some()
            && self.gmu.started
            && !self.gmu.held
            && self.get(g(regs::GMUCX_PWR_COL_KEEPALIVE)) == 0
            && self.get(g(regs::GMUCX_PWR_COL_PREEMPTION_KEEPALIVE)) == 0
            && !self.switch_wanted()
            && !self.cp.busy()
            && (self.cp.idle_marked || self.gmu.sched.on)
            && self.cp.engine == Engine::Running
            && wanted == 0
            && !self.active(Injection::StaysOn)
    }
    /// See whether the wait for a collapse starts or ends.
    fn watch_idle(&mut self, now: Instant) {
        let waiting = self.events.iter().any(|(_, e)| *e == Event::Collapse);
        match (self.may_collapse(), waiting) {
            (true, false) => {
                let ticks = u64::from(self.gmu.collapse.unwrap_or(0) & 0xffff);
                let after = Duration::from_nanos(ticks * 1_000_000_000 / 19_200_000);
                self.later(now, after, Event::Collapse);
            }
            (false, true) => self.events.retain(|(_, e)| *e != Event::Collapse),
            _ => {}
        }
    }

    // ---- interrupts ---------------------------------------------------------

    fn raise(&mut self, bits: u32) {
        if self.sched_cause(bits) || self.lost_interrupt() {
            return;
        }
        self.int_status |= bits;
    }
    /// The line of the core.
    #[must_use]
    pub fn core_line(&self) -> bool {
        self.presence.is_present()
            && self.gx
            && self.int_status & self.get(regs::RBBM_INT_0_MASK.offset) != 0
    }
    /// The two lines of the GMU.
    #[must_use]
    pub fn gmu_line(&self) -> bool {
        let host = self.gmu.host_status & !self.get(g(regs::GMUCX_GMU2HOST_INTR_MASK));
        let always = self.gmu.ao_status & !self.get(g(regs::GMUAO_AO_HOST_INTERRUPT_MASK));
        self.presence.is_present() && self.cx && self.gmu.unmasked && (host | always) != 0
    }

    // ---- registers ----------------------------------------------------------

    /// Contents of the plain register at `offset`.
    fn get(&self, offset: usize) -> u32 {
        let key = (0, (offset / 4) as u32);
        self.regs.get(&key).copied().unwrap_or(0)
    }
    fn set(&mut self, offset: usize, value: u32) {
        self.regs.insert((0, (offset / 4) as u32), value);
    }
    /// The register's bank under the aperture the host has set.
    fn bank(&self, n: u32) -> u8 {
        if is_banked(self.cfg.chip, n) {
            (self.get(regs::CP_APERTURE_CNTL_HOST.offset) >> 12 & 0xf) as u8
        } else {
            0
        }
    }
    /// A banked register of a pipe.
    fn of_pipe<T>(&self, pipe: u8, reg: Reg<T>) -> u32 {
        let key = (pipe, number(reg));
        self.regs.get(&key).copied().unwrap_or(0)
    }
    /// What a test may want to see: the contents of a core register for a
    /// pipe, 0 for one that is not banked.
    #[must_use]
    pub fn peek(&self, pipe: u8, number: u32) -> u32 {
        self.regs.get(&(pipe, number)).copied().unwrap_or(0)
    }

    /// An access of the host that a collapse could cut in half.
    fn guarded_access(&mut self, n: u32) {
        if !is_bus(n) && self.may_collapse() {
            self.complain(Violation::Exposed(n as usize * 4));
        }
    }

    fn core_read(&mut self, now: Instant, offset: usize) -> u32 {
        let n = (offset / 4) as u32;
        if !is_bus(n) && !self.gx {
            self.complain(Violation::Unpowered(offset));
            return GARBAGE;
        }
        self.guarded_access(n);
        let [br, bv] = &self.cp.threads;
        let bank = self.bank(n);
        let thread = if bank == 2 { bv } else { br };
        let progress = |level: usize| {
            let (va, left) = thread.last.get(level).copied().unwrap_or((0, 0));
            // A loop is somewhere else each time.
            let turn = if thread.spins {
                now.as_nanos() as u32 & 0xff
            } else {
                0
            };
            (va, left ^ turn)
        };
        match offset {
            o if o == regs::RBBM_INT_0_STATUS.offset => self.int_status,
            o if o == regs::RBBM_STATUS.offset => u32::from(self.cp.busy()),
            o if o == regs::GBIF_HALT_ACK.offset => self.halt_ack,
            o if o == regs::GBIF_REINIT_DONE.offset => u32::from(self.reinit),
            o if o == regs::CP_RB_RPTR_BR.offset => br.read,
            o if o == regs::CP_RB_RPTR_BV.offset => bv.read,
            o if o == regs::CP_RB_WPTR_GC.offset => self.cp.write,
            o if o == regs::CP_IB1_BASE_LO_PIPE.offset => progress(0).0 as u32,
            o if o == regs::CP_IB1_BASE_HI_PIPE.offset => (progress(0).0 >> 32) as u32,
            o if o == regs::CP_IB1_REM_SIZE_PIPE.offset => progress(0).1,
            o if o == regs::CP_IB2_BASE_LO_PIPE.offset => progress(1).0 as u32,
            o if o == regs::CP_IB2_BASE_HI_PIPE.offset => (progress(1).0 >> 32) as u32,
            o if o == regs::CP_IB2_REM_SIZE_PIPE.offset => progress(1).1,
            _ => self.peek(bank, n),
        }
    }
    fn core_write(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let now = cx.now();
        let n = (offset / 4) as u32;
        let guarded = offset == regs::CP_RB_WPTR_GC.offset;
        let switches = is_switch(n);
        if (guarded || switches) && self.gmu.up {
            // The fence stands in front of the core.
            let open = self.gx && self.get(g(regs::GMUAO_AHB_FENCE_CTRL)) == 0;
            let dropped = u32::from(!open) << u32::from(switches);
            self.set(g(regs::GMUAO_AHB_FENCE_STATUS), dropped);
            if !open {
                if !self.events.iter().any(|(_, e)| *e == Event::Wake) && !self.gmu.dead {
                    self.later(now, us(60), Event::Wake);
                }
                return;
            }
        }
        if !is_bus(n) && !self.gx {
            self.complain(Violation::Unpowered(offset));
            return;
        }
        if !guarded {
            self.guarded_access(n);
        }
        match offset {
            o if o == regs::RBBM_INT_CLEAR_CMD.offset => self.int_status &= !value,
            o if o == regs::GBIF_HALT.offset => {
                if value & 3 != 0 && self.maps.stalled {
                    self.complain(Violation::HaltWhileStalled);
                }
                self.set(offset, value);
                self.halt_ack &= value;
                if !self.active(Injection::HaltStuck) && !self.maps.stalled {
                    if value & 1 != 0 {
                        self.later(now, us(2), Event::ClientHalt);
                    }
                    if value & 2 != 0 {
                        self.later(now, us(2), Event::ArbHalt);
                    }
                }
            }
            o if o == regs::GBIF_REINIT_DONE.offset => {
                self.reinit = false;
                let ready = self.get(regs::GBIF_REINIT_ENABLE.offset) == 1;
                if ready && !self.active(Injection::ReinitStuck) {
                    self.later(now, us(5), Event::Reinit);
                }
            }
            o if o == regs::RBBM_SECVID_TRUST_CNTL.offset => {
                if self.cfg.secure_exit == SecureExit::Zap {
                    self.complain(Violation::TrustRegisterBlocked);
                } else if value == 0 {
                    self.cp.secure = false;
                }
            }
            // Lost in secure mode.
            o if o == regs::RB_GC_GMEM_PROTECT.offset && self.cp.secure => {}
            o if o == regs::RBBM_CGC_P2S_TRIG_CMD.offset => {
                if self.get(regs::RBBM_CLOCK_CNTL_GLOBAL.offset) != 1 {
                    self.complain(Violation::GatingInUse);
                }
                if !self.active(Injection::GatingStuck) {
                    self.later(now, us(2), Event::Gating);
                }
            }
            o if o == regs::CP_SQE_CNTL.offset => {
                self.set(offset, value);
                self.sqe_control(cx, value);
            }
            _ if switches => self.switch_write(n, value),
            o if guarded && o == offset => self.commit(now, value),
            _ => {
                let bank = self.bank(n);
                self.regs.insert((bank, n), value);
            }
        }
    }
    fn commit(&mut self, now: Instant, value: u32) {
        self.account(now);
        if self.switch_wanted() {
            self.complain(Violation::SwitchWhileChanging);
        }
        let size = adreno_gen8::RING_WORDS;
        if value >= size {
            self.complain(Violation::WptrOutOfRange(value));
            return;
        }
        // The slowest reader decides what is free.
        let left = |read: u32| (self.cp.write + size - read) % size;
        let pending = self.cp.threads.iter().map(|t| left(t.read)).max();
        let added = (value + size - self.cp.write) % size;
        if pending.unwrap_or(0) + added >= size {
            self.complain(Violation::RingOverrun);
        }
        if !self.cp.busy() {
            self.cp.wake(now);
        }
        self.cp.write = value;
    }

    fn outside_read(&mut self, now: Instant, offset: usize) -> u32 {
        match offset {
            o if o == m(regs::GPU_CX_MISC_SLICE_ENABLE_FINAL) => self.cfg.slices,
            o if o == m(regs::GPU_CX_MISC_SW_FUSE_VALUE) => self.cfg.fuses,
            o if o == r(regs::RSCC_RSC_STATUS0_DRV0) => u32::from(self.gmu.rscc_asleep) << 30,
            o if o == r(regs::RSCC_SEQ_BUSY_DRV0) => u32::from(self.gmu.rscc_busy),
            o if is_votes(o) => u32::from(!self.active(Injection::VotesStuck)),
            o if o == g(regs::GMUCX_GFX_PWR_CLK_STATUS) => {
                if self.gx {
                    0
                } else {
                    3
                }
            }
            o if o == g(regs::GMUAO_GPU_CX_BUSY_STATUS) => {
                let busy = self.gx && self.cp.busy() || self.active(Injection::Busy);
                let awake = self.gmu.running() && !self.gmu.slumbering;
                u32::from(busy) << 23 | u32::from(busy || awake) << 30
            }
            o if o == g(regs::GMUCX_GMU2HOST_INTR_INFO) => self.gmu.host_status,
            o if o == g(regs::GMUAO_AO_HOST_INTERRUPT_STATUS) => self.gmu.ao_status,
            o if o == g(regs::GMUCX_POWER_COUNTER_XOCLK_L_0)
                || o == g(regs::GMUCX_POWER_COUNTER_XOCLK_H_0) =>
            {
                self.account(now);
                let ticks = (self.busy.0.as_nanos() * 19_200_000 / 1_000_000_000) as u64;
                if o == g(regs::GMUCX_POWER_COUNTER_XOCLK_L_0) {
                    ticks as u32
                } else {
                    (ticks >> 32) as u32
                }
            }
            o => self.get(o),
        }
    }
    fn outside_write(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let now = cx.now();
        match offset {
            o if o == g(regs::GMUCX_GMU2HOST_INTR_CLR) => self.gmu.host_status &= !value,
            o if o == g(regs::GMUAO_AO_HOST_INTERRUPT_CLR) => self.gmu.ao_status &= !value,
            o if o == g(regs::GMUAO_AHB_FENCE_STATUS_CLR) => {
                let status = self.get(g(regs::GMUAO_AHB_FENCE_STATUS));
                self.set(g(regs::GMUAO_AHB_FENCE_STATUS), status & !value);
            }
            o if o == g(regs::GMUCX_GMU2HOST_INTR_MASK) => {
                self.gmu.unmasked = true;
                self.set(o, value);
            }
            o if o == g(regs::GMUCX_HOST2GMU_INTR_SET) => self.gmu_doorbell(now, value),
            o if o == g(regs::GMUCX_HFI_CTRL_INIT) => {
                if value == 1 && self.gmu.up && !self.active(Injection::NoQueues) {
                    self.later(now, us(20), Event::TakeQueues);
                }
            }
            o if o == g(regs::GMUCX_CM3_SYSRESET) => self.gmu_reset(cx, value),
            o if o == g(regs::GMUAO_RSCC_CONTROL_REQ) => self.rscc_request(now, value),
            o if o == g(regs::GMUCX_POWER_COUNTER_ENABLE) => {
                self.account(now);
                self.set(o, value);
            }
            o => self.set(o, value),
        }
    }

    fn fire(&mut self, cx: &mut Ctx, what: Event) {
        let now = cx.now();
        match what {
            Event::Boot => self.gmu_boots(cx),
            Event::TakeQueues => self.gmu_takes_queues(cx),
            Event::Messages => self.gmu_messages(cx),
            Event::Hold => {
                self.core_on_again(now);
                if self.gx || self.active(Injection::CoreLies) {
                    self.gmu.host_status |= 1 << 31;
                }
            }
            Event::Wake => {
                let was = self.gx;
                self.core_on_again(now);
                if self.gx && !was {
                    self.set(g(regs::GMUCX_RPMH_POWER_STATE), regs::IDLE_IFPC);
                    self.later(now, us(4), Event::Active);
                }
            }
            Event::Active => self.set(g(regs::GMUCX_RPMH_POWER_STATE), regs::IDLE_ACTIVE),
            Event::Changed => self.switch_ends(cx),
            Event::Collapse => {
                if !self.restorable(cx) {
                    self.complain(Violation::RestoreList);
                }
                self.gx = false;
                self.events.retain(|(_, e)| *e != Event::Active);
                self.set(g(regs::GMUAO_AHB_FENCE_CTRL), 1);
                let level = if self.gmu.min_bandwidth {
                    regs::IDLE_MINBW
                } else {
                    regs::IDLE_IFPC
                };
                self.set(g(regs::GMUCX_RPMH_POWER_STATE), level);
            }
            Event::RsccSleep => {
                self.gmu.rscc_asleep = true;
                self.gmu.votes = false;
            }
            Event::RsccWake => {
                self.gmu.rscc_asleep = false;
                self.gmu.rscc_busy = false;
                self.set(g(regs::GMUAO_RSCC_CONTROL_ACK), 2);
            }
            Event::ClientHalt => self.halt_ack |= 1,
            Event::ArbHalt => {
                self.halt_ack |= 2;
                self.traffic = false;
            }
            Event::Reinit => self.reinit = true,
            Event::Gating => self.set(regs::RBBM_CGC_P2S_STATUS.offset, 1),
            Event::Look => self.fences_fire(cx),
            Event::Doubt => self.fences_doubt(cx),
            Event::Work(level, waits) => {
                self.sched_reads(cx, Some(usize::from(level)), waits);
            }
            // `tick` looks.
            Event::Patience => {}
            Event::CountersClear => {
                self.set(regs::RBBM_PERFCTR_SRAM_INIT_STATUS.offset, 1);
            }
        }
    }
    fn core_on_again(&mut self, now: Instant) {
        if self.active(Injection::CoreStuck) || self.active(Injection::CoreLies) {
            return;
        }
        self.gx = true;
        self.busy.1 = now;
        self.set(g(regs::GMUAO_AHB_FENCE_CTRL), 0);
        self.set(g(regs::GMUCX_RPMH_POWER_STATE), regs::IDLE_ACTIVE);
    }
    /// Does the list the driver left for the microcode say what the
    /// registers hold?
    fn restorable(&mut self, cx: &mut Ctx) -> bool {
        let Some(list) = self.cp.restore else {
            return false;
        };
        let table = self.maps.ttbr0;
        let word = |m: &mut Self, i: u32| {
            let va = list + u64::from(i) * 4;
            m.maps.kernel(table, va).map(|pa| cx.read_u32_le(pa))
        };
        let Some(lengths) = word(self, 3) else {
            return false;
        };
        let pairs = (lengths & 0xff) + (lengths >> 8 & 0xff);
        let banked = lengths >> 16;
        if pairs == 0 || banked == 0 {
            return false;
        }
        let mut same = true;
        for i in 0..pairs {
            let (reg, value) = (word(self, 4 + i * 2), word(self, 5 + i * 2));
            same &= matches!((reg, value), (Some(r), Some(v)) if self.peek(0, r) == v);
        }
        for i in 0..banked {
            let at = 4 + pairs * 2 + i * 3;
            let entry = [word(self, at), word(self, at + 1), word(self, at + 2)];
            same &= matches!(entry, [Some(p), Some(r), Some(v)]
                if self.peek((p >> 12) as u8, r) == v);
        }
        same
    }
}

/// Registers of the bus interface, which is in CX.
const fn is_bus(n: u32) -> bool {
    n >= 0x3c00 && n < 0x3cc4
}
fn is_votes(offset: usize) -> bool {
    (0..regs::TCS_COUNT).any(|i| offset == r(regs::RSCC_TCS_DRV0_STATUS.at(i, regs::TCS_STRIDE)))
}
fn is_banked(chip: &Chip, n: u32) -> bool {
    use regs::{
        CP_APRIV_CNTL_PIPE, CP_HW_FAULT_STATUS_MASK_PIPE, CP_IB1_BASE_LO_PIPE,
        CP_IB2_REM_SIZE_PIPE, CP_INTERRUPT_STATUS_MASK_PIPE, CP_INTERRUPT_STATUS_PIPE,
        CP_PROTECT_REG_PIPE, CP_PROTECT_STATUS_PIPE, CP_SQE_STAT_ADDR_PIPE, CP_SQE_STAT_DATA_PIPE,
        GRAS_TSEFE_DBG_ECO_CNTL, VFD_CB_LP_REQ_CNT, number,
    };
    let cp = [
        number(CP_APRIV_CNTL_PIPE)..=number(CP_PROTECT_STATUS_PIPE),
        number(CP_PROTECT_REG_PIPE)..=number(CP_HW_FAULT_STATUS_MASK_PIPE),
        number(CP_INTERRUPT_STATUS_PIPE)..=number(CP_INTERRUPT_STATUS_MASK_PIPE),
        number(CP_SQE_STAT_ADDR_PIPE)..=number(CP_SQE_STAT_DATA_PIPE),
        number(CP_IB1_BASE_LO_PIPE)..=number(CP_IB2_REM_SIZE_PIPE),
        // Rasteriser, render backend, primitive control, vertex fetch.
        number(GRAS_TSEFE_DBG_ECO_CNTL)..=number(VFD_CB_LP_REQ_CNT),
    ];
    cp.iter().any(|r| r.contains(&n)) || chip.restore_banked.iter().any(|(reg, _)| *reg == n)
}

impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(ones) = self.presence.guard(offset, width) {
            return ones;
        }
        assert_eq!(width, Width::W32, "the register bus is 32 bits wide");
        catch_up(self, cx);
        if !self.cx {
            self.complain(Violation::Unpowered(offset));
            return u64::from(GARBAGE);
        }
        let now = cx.now();
        u64::from(if offset < regs::CORE_LEN {
            self.core_read(now, offset)
        } else {
            self.outside_read(now, offset)
        })
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        assert_eq!(width, Width::W32, "the register bus is 32 bits wide");
        catch_up(self, cx);
        if !self.cx {
            self.complain(Violation::Unpowered(offset));
            return;
        }
        if offset < regs::CORE_LEN {
            self.core_write(cx, offset, value as u32);
        } else {
            self.outside_write(cx, offset, value as u32);
        }
        catch_up(self, cx);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let now = cx.now();
        self.account(now);
        while let Some(i) = self.events.iter().position(|(t, _)| *t <= now) {
            let (_, what) = self.events.swap_remove(i);
            self.fire(cx, what);
        }
        self.sched_drive(cx);
        if self.hang_deadline().is_some_and(|t| t <= now) {
            self.cp.hang_seen = true;
            self.raise(RbbmInt0::HANG_DETECT.mask());
        }
        self.sched_drive(cx);
        self.watch_idle(now);
        let event = self.events.iter().map(|(t, _)| *t).min();
        let next = [event, self.cp_next(), self.hang_deadline()];
        next.into_iter().flatten().min()
    }
    fn irq_asserted(&self) -> bool {
        self.core_line() || self.gmu_line()
    }
}
