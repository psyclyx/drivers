//! AArch64 counter model. Time drives cycle events and activity clocks.
//! The host injects additional events, each at its actual execution level.
//! The indirect DSU selector only takes effect at an ISB.
#![forbid(unsafe_code)]
pub mod bridge;
use arm_pmu::{
    Unit,
    regs::{
        AMCNTENSET0_EL0, CHAIN, CLUSTERPMCCNTR_EL1, CLUSTERPMCEID0_EL1, CLUSTERPMCEID1_EL1,
        CLUSTERPMCNTENCLR_EL1, CLUSTERPMCNTENSET_EL1, CLUSTERPMCR_EL1, CLUSTERPMINTENCLR_EL1,
        CLUSTERPMINTENSET_EL1, CLUSTERPMOVSCLR_EL1, CLUSTERPMSELR_EL1, CLUSTERPMXEVCNTR_EL1,
        CLUSTERPMXEVTYPER_EL1, CPU_CYCLES, EXCLUDE_EL0, EXCLUDE_EL1, ID_AA64DFR0_EL1,
        ID_AA64PFR0_EL1, INCLUDE_EL2, INST_RETIRED, PMCCFILTR_EL0, PMCCNTR_EL0, PMCEID0_EL0,
        PMCEID1_EL0, PMCNTENCLR_EL0, PMCNTENSET_EL0, PMCR_C, PMCR_E, PMCR_EL0, PMCR_LC, PMCR_LP,
        PMCR_P, PMINTENCLR_EL1, PMINTENSET_EL1, PMMIR_EL1, PMOVSCLR_EL0, PMSWINC_EL0,
        PMUSERENR_EL0, Register, STALL_BACKEND_MEM, SW_INCR,
    },
};
use arm_sysreg_model::{Exchange, ISB, WRITE};
pub use bridge::{MAP, Port};
use hw::{Instant, time::NSEC_PER_SEC};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Implemented features and clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Core or shared DSU.
    pub unit: Unit,
    /// Core PMUVer.
    pub version: u8,
    /// Programmable counters.
    pub counters: u8,
    /// Common selectors.
    pub common: u64,
    /// Extended selectors.
    pub extended: u64,
    /// Machine ID.
    pub pmmir: u32,
    /// Enabled activity counters.
    pub activity: u8,
    /// Cycles per second, zero for host-driven events only.
    pub cycle_hz: u32,
    /// AMU constant frequency.
    pub reference_hz: u32,
    /// 64-bit DSU event counters.
    pub dsu_long: bool,
    /// Dedicated DSU cycle counter.
    pub dsu_cycles: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            unit: Unit::Core,
            version: 6,
            counters: 6,
            common: 0xffff_ffff_ffff_ffff,
            extended: 0x3f,
            pmmir: 0x0082_0304,
            activity: 15,
            cycle_hz: 1_000_000,
            reference_hz: 24_000_000,
            dsu_long: false,
            dsu_cycles: true,
        }
    }
}
/// Hardware faults and asynchronous changes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject one operation targeting the selected register.
    Reject(Register),
    /// Trap the next write to this register, allowing reads.
    RejectWrite(Register),
    /// Roll over a selected 32-bit counter just after a low read.
    Roll {
        /// Low counter index.
        index: u8,
        /// Number of reads to disturb.
        remaining: u8,
    },
}
/// Origin of observed events.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// EL0.
    User,
    /// EL1.
    Kernel,
    /// EL2.
    Hypervisor,
}

/// One core or shared cluster.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Option<Injection>,
    ctrl: u64,
    mask: u32,
    interrupt: u32,
    flags: u32,
    user: u64,
    count: [u64; 32],
    types: [u64; 32],
    activity: [u64; 4],
    selector: u8,
    staged: Option<u8>,
    time: Instant,
    exchange: Exchange,
    /// Instruction synchronization points observed.
    pub barriers: usize,
    /// Unsupported access or missing selector barrier.
    pub invalid: usize,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a powered bank at time zero.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        assert!(cfg.counters <= 31);
        Self {
            cfg,
            presence: Presence::new(16),
            fault: None,
            ctrl: 0,
            mask: 0,
            interrupt: 0,
            flags: 0,
            user: 0,
            count: [0; 32],
            types: [0; 32],
            activity: [0; 4],
            selector: 0,
            staged: None,
            time: Instant::default(),
            exchange: Exchange::default(),
            barriers: 0,
            invalid: 0,
        }
    }
    /// Current simulated profile.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Arm or withdraw a transport fault.
    pub fn inject(&mut self, fault: Option<Injection>) {
        self.fault = fault;
    }
    /// Simulate loss of the CPU interface.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Simulate a powered-off bank losing counter state before resume.
    pub fn power_loss(&mut self, cfg: ModelConfig) {
        let now = self.time;
        *self = Self::new(cfg);
        self.time = now;
    }
    /// Physical counter contents.
    #[must_use]
    pub fn count(&self, i: u8) -> u64 {
        self.count[usize::from(i)]
    }
    /// Physical event type or cycle filter.
    #[must_use]
    pub fn event(&self, i: u8) -> u64 {
        self.types[usize::from(i)]
    }
    /// Physical counter enable mask.
    #[must_use]
    pub const fn enabled(&self) -> u32 {
        self.mask
    }
    /// Interrupt enables.
    #[must_use]
    pub const fn interrupts(&self) -> u32 {
        self.interrupt
    }
    /// Unacknowledged overflow mask.
    #[must_use]
    pub const fn pending(&self) -> u32 {
        self.flags
    }
    fn core(&self) -> bool {
        self.cfg.unit == Unit::Core
    }
    fn bits(&self) -> u32 {
        ((1u32 << self.cfg.counters) - 1) | (u32::from(self.core() || self.cfg.dsu_cycles) << 31)
    }
    fn wide(&self, i: usize) -> bool {
        if self.core() {
            if i == 31 {
                self.ctrl & PMCR_LC != 0
            } else {
                self.ctrl & PMCR_LP != 0
            }
        } else {
            i == 31 || self.cfg.dsu_long
        }
    }
    fn increment(&mut self, i: usize, n: u64) {
        if self.mask & (1 << i) == 0 || self.ctrl & PMCR_E == 0 {
            return;
        }
        let width = if self.wide(i) { 64 } else { 32 };
        let sum = u128::from(self.count[i]) + u128::from(n);
        self.count[i] = (sum & ((1u128 << width) - 1)) as u64;
        let carry = (sum >> width) as u64;
        if carry != 0 {
            self.flags |= 1 << i;
            if self.core()
                && i.is_multiple_of(2)
                && i + 1 < usize::from(self.cfg.counters)
                && self.types[i + 1] as u16 == CHAIN
            {
                self.increment(i + 1, carry);
            }
        }
    }
    fn allowed(&self, i: usize, level: Level) -> bool {
        !self.core()
            || match level {
                Level::User => self.types[i] & EXCLUDE_EL0 == 0,
                Level::Kernel => self.types[i] & EXCLUDE_EL1 == 0,
                Level::Hypervisor => self.types[i] & INCLUDE_EL2 != 0,
            }
    }
    fn amount(typ: u64, count: u64) -> u64 {
        let threshold = (typ >> 32) & 0xfff;
        if threshold == 0 {
            return count;
        }
        let mode = typ >> 61;
        let accept = match mode >> 1 {
            0 => count != threshold,
            1 => count == threshold,
            2 => count >= threshold,
            _ => count < threshold,
        };
        if !accept {
            0
        } else if mode & 1 != 0 {
            1
        } else {
            count
        }
    }
    /// Supply events for one cycle. With no threshold this may batch
    /// several cycles, up to a complete 64-bit count.
    pub fn emit(&mut self, event: u16, n: u64, level: Level) {
        self.deliver(event, n, level, 1);
    }
    fn deliver(&mut self, event: u16, n: u64, level: Level, repeat: u64) {
        if self.core() {
            let index = match event {
                CPU_CYCLES => Some(0),
                INST_RETIRED => Some(2),
                STALL_BACKEND_MEM => Some(3),
                _ => None,
            };
            if let Some(i) = index
                && self.cfg.activity & (1 << i) != 0
            {
                self.activity[i] = self.activity[i].wrapping_add(n * repeat);
            }
        }
        if event == CHAIN {
            return;
        }
        if event == CPU_CYCLES && self.allowed(31, level) {
            self.increment(31, n * repeat);
        }
        for i in 0..usize::from(self.cfg.counters) {
            if self.types[i] as u16 == event && self.allowed(i, level) {
                self.increment(i, Self::amount(self.types[i], n) * repeat);
            }
        }
    }

    fn ticks(t: Instant, hz: u32) -> u128 {
        u128::from(t.as_nanos()) * u128::from(hz) / u128::from(NSEC_PER_SEC)
    }
    fn advance(&mut self, now: Instant) {
        if now <= self.time {
            return;
        }
        let cycles =
            Self::ticks(now, self.cfg.cycle_hz) - Self::ticks(self.time, self.cfg.cycle_hz);
        self.deliver(CPU_CYCLES, 1, Level::Kernel, cycles as u64);
        if self.core() && self.cfg.activity & 2 != 0 {
            let constant = Self::ticks(now, self.cfg.reference_hz)
                - Self::ticks(self.time, self.cfg.reference_hz);
            self.activity[1] = self.activity[1].wrapping_add(constant as u64);
        }
        self.time = now;
    }
    fn next(&self) -> Option<Instant> {
        let hz = self.cfg.cycle_hz;
        if hz == 0 || self.ctrl & PMCR_E == 0 || !self.presence.is_present() {
            return None;
        }
        let now = Self::ticks(self.time, hz);
        (0..32)
            .filter_map(|i| {
                if self.mask & (1 << i) == 0
                    || !self.allowed(i, Level::Kernel)
                    || (i != 31
                        && (self.types[i] as u16 != CPU_CYCLES
                            || Self::amount(self.types[i], 1) == 0))
                {
                    return None;
                }
                let distance =
                    (1u128 << if self.wide(i) { 64 } else { 32 }) - u128::from(self.count[i]);
                let ns = ((now + distance) * u128::from(NSEC_PER_SEC)).div_ceil(u128::from(hz));
                u64::try_from(ns).ok().map(Instant::from_nanos)
            })
            .min()
    }
    fn access_counter(&mut self, i: usize, write: bool) -> bool {
        if i >= usize::from(self.cfg.counters) && i != 31 {
            return false;
        }
        if i == 31 && !self.core() && !self.cfg.dsu_cycles {
            self.exchange.data = 0;
            return true;
        }
        if write {
            self.count[i] = if self.wide(i) {
                self.exchange.data
            } else {
                self.exchange.data & 0xffff_ffff
            };
        } else {
            self.exchange.data = self.count[i];
            if let Some(Injection::Roll { index, remaining }) = &mut self.fault
                && usize::from(*index) == i
                && *remaining > 0
            {
                *remaining -= 1;
                self.count[i] = u64::from(u32::MAX);
                self.increment(i, 1);
            }
        }
        true
    }
    fn access(&mut self, reg: u16, write: bool) -> bool {
        let core = self.core();
        let val = self.exchange.data;
        let is =
            |cpu: Register, cluster: Register| reg == if core { cpu } else { cluster }.encoding();
        if is(PMCR_EL0, CLUSTERPMCR_EL1) {
            if write {
                if val & PMCR_C != 0 {
                    self.count[31] = 0;
                }
                if val & PMCR_P != 0 {
                    self.count[..31].fill(0);
                }
                self.ctrl = if core {
                    val & if self.cfg.version >= 6 { 0xf9 } else { 0x79 }
                } else {
                    (val & 1) | PMCR_LC
                };
            } else {
                self.exchange.data = 0x4134_0000 | (u64::from(self.cfg.counters) << 11) | self.ctrl;
            }
        } else if is(PMCNTENSET_EL0, CLUSTERPMCNTENSET_EL1) {
            if write {
                self.mask |= val as u32 & self.bits();
            } else {
                self.exchange.data = self.mask.into();
            }
        } else if is(PMCNTENCLR_EL0, CLUSTERPMCNTENCLR_EL1) {
            if write {
                self.mask &= !(val as u32);
            } else {
                self.exchange.data = self.mask.into();
            }
        } else if is(PMINTENSET_EL1, CLUSTERPMINTENSET_EL1) {
            if write {
                self.interrupt |= val as u32 & self.bits();
            } else {
                self.exchange.data = self.interrupt.into();
            }
        } else if is(PMINTENCLR_EL1, CLUSTERPMINTENCLR_EL1) {
            if write {
                self.interrupt &= !(val as u32);
            } else {
                self.exchange.data = self.interrupt.into();
            }
        } else if is(PMOVSCLR_EL0, CLUSTERPMOVSCLR_EL1) {
            if write {
                self.flags &= !(val as u32);
            } else {
                self.exchange.data = self.flags.into();
            }
        } else if is(PMCCNTR_EL0, CLUSTERPMCCNTR_EL1) {
            return self.access_counter(31, write);
        } else if is(PMCEID0_EL0, CLUSTERPMCEID0_EL1) && !write {
            self.exchange.data =
                (self.cfg.common & 0xffff_ffff) | (if core { self.cfg.extended << 32 } else { 0 });
        } else if is(PMCEID1_EL0, CLUSTERPMCEID1_EL1) && !write {
            self.exchange.data = (self.cfg.common >> 32)
                | (if core {
                    self.cfg.extended & 0xffff_ffff_0000_0000
                } else {
                    0
                });
        } else if core {
            return self.cpu(reg, write);
        } else {
            if reg == CLUSTERPMSELR_EL1.encoding() && write && val < u64::from(self.cfg.counters) {
                self.staged = Some(val as u8);
                return true;
            }
            if self.staged.is_some() || self.selector >= self.cfg.counters {
                return false;
            }
            let i = usize::from(self.selector);
            if reg == CLUSTERPMXEVTYPER_EL1.encoding() {
                if write {
                    self.types[i] = val;
                } else {
                    self.exchange.data = self.types[i];
                }
            } else if reg == CLUSTERPMXEVCNTR_EL1.encoding() {
                return self.access_counter(i, write);
            } else {
                return false;
            }
        }
        true
    }
    fn cpu(&mut self, reg: u16, write: bool) -> bool {
        let val = self.exchange.data;
        if reg == ID_AA64DFR0_EL1.encoding() && !write {
            self.exchange.data = u64::from(self.cfg.version) << 8;
        } else if reg == ID_AA64PFR0_EL1.encoding() && !write {
            self.exchange.data = u64::from(self.cfg.activity != 0) << 44;
        } else if reg == AMCNTENSET0_EL0.encoding() && !write {
            self.exchange.data = self.cfg.activity.into();
        } else if reg == PMMIR_EL1.encoding() && !write && self.cfg.version >= 5 {
            self.exchange.data = self.cfg.pmmir.into();
        } else if reg == PMUSERENR_EL0.encoding() {
            if write {
                self.user = val;
            } else {
                self.exchange.data = self.user;
            }
        } else if reg == PMCCFILTR_EL0.encoding() {
            if write {
                self.types[31] = val;
            } else {
                self.exchange.data = self.types[31];
            }
        } else if reg == PMSWINC_EL0.encoding() && write {
            for i in 0..usize::from(self.cfg.counters) {
                if val & (1 << i) != 0
                    && self.types[i] as u16 == SW_INCR
                    && self.allowed(i, Level::Kernel)
                {
                    self.increment(i, 1);
                }
            }
        } else if (0xdea0..=0xdea3).contains(&reg) && !write {
            let i = usize::from(reg & 3);
            if self.cfg.activity & (1 << i) == 0 {
                return false;
            }
            self.exchange.data = self.activity[i];
        } else if (0xdf40..0xdf5f).contains(&reg) {
            return self.access_counter(usize::from(reg - 0xdf40), write);
        } else if (0xdf60..0xdf7f).contains(&reg) {
            let i = usize::from(reg - 0xdf60);
            if i >= usize::from(self.cfg.counters) {
                return false;
            }
            if write {
                self.types[i] = val;
            } else {
                self.exchange.data = self.types[i];
            }
        } else {
            return false;
        }
        true
    }
    fn execute(&mut self, cmd: u32) {
        if cmd == ISB {
            self.barriers += 1;
            if let Some(i) = self.staged.take() {
                self.selector = i;
            }
        } else if matches!(self.fault, Some(Injection::Reject(r)) if r.encoding() == cmd as u16)
            || matches!(self.fault, Some(Injection::RejectWrite(r)) if cmd & WRITE != 0 && r.encoding() == cmd as u16)
        {
            self.exchange.status = 1;
            self.fault = None;
        } else if !self.access(cmd as u16, cmd & WRITE != 0) {
            self.invalid += 1;
            self.exchange.status = 2;
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.advance(cx.now());
        self.exchange.read(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.advance(cx.now());
        if let Some(cmd) = self.exchange.write(o, v) {
            self.execute(cmd);
        } else if o != bridge::DATA_LO.offset && o != bridge::DATA_HI.offset {
            self.invalid += 1;
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.flags & self.interrupt != 0)
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx.now());
        self.next()
    }
}
