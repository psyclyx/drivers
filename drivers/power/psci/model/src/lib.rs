//! Synthetic PSCI service. The first CPU starts online. Each CPU_ON
//! completes after a simulated delay. Statistics are unsigned payload.
//! Successful terminal calls record the action and deliberately return
//! to exercise the caller's unexpected-return path.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use psci::{Cpu, Entry, Format, Mode, Operation as Op, Residency, Version};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::Registers;
use smccc_model::{COMPLETE, ENTER, Endpoint};
pub use smccc_model::{CONDUIT, Conduit};
use std::collections::BTreeMap;
/// Synthetic firmware and topology.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// Available processors, boot processor first.
    pub cpus: Vec<Cpu>,
    /// CPU_ON execution delay.
    pub latency: Duration,
    /// StateID encoding.
    pub format: Format,
    /// OS coordination available.
    pub os: bool,
    /// PSCI revision.
    pub version: Version,
    /// Coordination at handoff.
    pub initial: Mode,
    /// Trusted OS at handoff.
    pub resident: Residency,
    /// Absent native functions.
    pub disabled: Vec<Op>,
    /// Cold-reset scrub coverage.
    pub ram: core::ops::RangeInclusive<u64>,
}

/// Synthetic boot processor.
pub const BOOT: Cpu = Cpu::new([0; 4]);
/// Secondary with a nonzero Aff3 to exercise X1.
pub const PEER: Cpu = Cpu::new([1, 2, 3, 4]);
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            cpus: vec![BOOT, PEER],
            latency: us(250),
            format: Format::Extended,
            os: true,
            version: Version::V1_1,
            initial: Mode::Platform,
            resident: Residency::Multiple,
            disabled: vec![],
            ram: 0x1000_0000..=0x17ff_ffff,
        }
    }
}
/// Interrupt a selected operation.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Reply with the given value without executing.
    Return(Op, u64),
    /// Execute but lose transport completion.
    Lose(Op),
    /// Inhibit asynchronous CPU state changes until released.
    Hold(bool),
}
#[derive(Clone, Copy)]
enum Logical {
    Off,
    Starting(Instant),
    On,
}
/// Power service behind an SMCCC conduit.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    input: Registers,
    output: Registers,
    complete: bool,
    /// Full call history.
    pub frames: Vec<Registers>,
    /// Frame validity, including reserved arguments.
    pub valid: bool,
    /// Current coordination mode.
    pub mode: Mode,
    /// Cold reboot memory scrubbing enabled.
    pub protected: bool,
    /// Most recent non-returning command accepted.
    pub left: Option<Op>,
    /// Most recent startup trampoline.
    pub started: Option<(Cpu, Entry)>,
    /// Current Trusted OS.
    pub resident: Residency,
    health: BTreeMap<Cpu, Logical>,
    stats: BTreeMap<(Cpu, u32), (u64, u64)>,
    caller: Cpu,
    fault: Option<Injection>,
    hold: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create the service with one online CPU.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let caller = cfg.cpus[0];
        let mut health: BTreeMap<_, _> = cfg.cpus.iter().map(|&cpu| (cpu, Logical::Off)).collect();
        health.insert(caller, Logical::On);
        Self {
            mode: cfg.initial,
            resident: cfg.resident,
            cfg,
            presence: Presence::new(8),
            input: [0; 8],
            output: [0; 8],
            complete: false,
            frames: vec![],
            valid: true,
            protected: false,
            left: None,
            started: None,
            health,
            stats: BTreeMap::new(),
            caller,
            fault: None,
            hold: false,
        }
    }
    /// Firmware settings.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Select the processor issuing subsequent calls.
    pub fn caller(&mut self, cpu: Cpu) {
        assert!(self.health.contains_key(&cpu));
        self.caller = cpu;
    }
    /// Initialize statistics in the specified power state.
    pub fn stats(&mut self, cpu: Cpu, state: u32, entries: u64, microseconds: u64) {
        self.stats.insert((cpu, state), (entries, microseconds));
    }
    /// Queue a fault.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Hold(on) => self.hold = on,
            e => self.fault = Some(e),
        }
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn supported(&self, op: Op) -> bool {
        let version = self.cfg.version;
        !self.cfg.disabled.contains(&op)
            && match op {
                Op::SetSuspendMode => self.cfg.os && version.major > 0,
                Op::MigrateInfoType => !matches!(self.resident, Residency::Unavailable),
                Op::MigrateInfoUpCpu | Op::Migrate => {
                    matches!(self.resident, Residency::Single { .. })
                }
                Op::SystemReset2 | Op::MemProtect | Op::MemProtectCheckRange => {
                    version >= Version::V1_1
                }
                _ => version.major > 0 || (op as u16) < 10,
            }
    }
    fn features(&self, id: u32) -> u64 {
        if id == 0x8000_0000 {
            return 0;
        }
        let Some(op) = Op::parse(id) else {
            return u64::MAX;
        };
        if !self.supported(op) {
            return u64::MAX;
        }
        if op == Op::CpuSuspend {
            u64::from(self.cfg.os) | (u64::from(self.cfg.format == Format::Extended) << 1)
        } else {
            0
        }
    }
    fn affinity(&self, cpu: Cpu, level: u64) -> u64 {
        let Some(&mask) = [u64::MAX, !0xff, !0xffff, !0x00ff_ffff].get(level as usize) else {
            return (-2i64).cast_unsigned();
        };
        let mut found = false;
        let mut pending = false;
        for (&c, state) in &self.health {
            if (c.affinity() ^ cpu.affinity()) & mask == 0 {
                found = true;
                match state {
                    Logical::On => return 0,
                    Logical::Starting(_) => pending = true,
                    Logical::Off => {}
                }
            }
        }
        if pending {
            2
        } else if found {
            1
        } else {
            (-2i64).cast_unsigned()
        }
    }
    fn execute(&mut self, now: Instant) -> u64 {
        const BAD: u64 = (-2i64).cast_unsigned();
        const DENIED: u64 = (-3i64).cast_unsigned();
        if !self.hold {
            for state in self.health.values_mut() {
                if matches!(state,Logical::Starting(t) if now>=*t) {
                    *state = Logical::On;
                }
            }
        }
        let [id, a, b, c, ..] = self.input;
        self.valid &= self.input[4..] == [0; 4];
        if id == 0x8000_0000 {
            return 0x0001_0002;
        }
        let Some(op) = Op::parse(id as u32) else {
            self.valid = false;
            return u64::MAX;
        };
        if !self.supported(op) {
            return u64::MAX;
        }
        match self.fault {
            Some(Injection::Return(which, v)) if which == op => {
                self.fault = None;
                return v;
            }
            Some(Injection::Lose(which)) if which == op => {
                self.fault = None;
                self.complete = false;
            }
            _ => {}
        }
        let cpu = Cpu::from_affinity(a);
        let reserved = match op {
            Op::CpuSuspend | Op::CpuOn => 0,
            Op::Features | Op::Migrate | Op::SetSuspendMode | Op::MemProtect => b | c,
            Op::CpuOff
            | Op::CpuFreeze
            | Op::Version
            | Op::MigrateInfoType
            | Op::MigrateInfoUpCpu
            | Op::SystemOff
            | Op::SystemReset => a | b | c,
            _ => c,
        };
        self.valid &= reserved == 0;
        match op {
            Op::Version => {
                (u64::from(self.cfg.version.major) << 16) | u64::from(self.cfg.version.minor)
            }
            Op::Features => self.features(a as u32),
            Op::CpuOn => {
                let Some(cpu) = cpu else {
                    return BAD;
                };
                let Some(entry) = Entry::new(b, c) else {
                    return (-9i64).cast_unsigned();
                };
                match self.health.get(&cpu) {
                    Some(Logical::Off) => {
                        self.health
                            .insert(cpu, Logical::Starting(now.saturating_add(self.cfg.latency)));
                        self.started = Some((cpu, entry));
                        0
                    }
                    Some(Logical::On) => (-4i64).cast_unsigned(),
                    Some(Logical::Starting(_)) => (-5i64).cast_unsigned(),
                    None => (-7i64).cast_unsigned(),
                }
            }
            Op::AffinityInfo => cpu.map_or(BAD, |p| self.affinity(p, b)),
            Op::NodeHwState => {
                if b != 0 {
                    BAD
                } else {
                    match cpu.and_then(|p| self.health.get(&p)) {
                        Some(Logical::On) => 0,
                        Some(_) => 1,
                        None => BAD,
                    }
                }
            }
            Op::SetSuspendMode => {
                self.mode = match a {
                    0 => Mode::Platform,
                    1 => Mode::Os,
                    _ => return BAD,
                };
                0
            }
            Op::CpuSuspend => {
                let extended = self.cfg.version.major > 0 && self.cfg.format == Format::Extended;
                let mask = if extended { 0x4fff_ffff } else { 0x0301_ffff };
                let down = if extended { 1 << 30 } else { 1 << 16 };
                if a & !mask != 0 || (a & down == 0 && b | c != 0) || b % 4 != 0 {
                    return BAD;
                }
                let stats = self.stats.entry((self.caller, a as u32)).or_default();
                stats.0 = stats.0.wrapping_add(1);
                stats.1 = stats.1.wrapping_add(10);
                0
            }
            Op::StatResidency | Op::StatCount => {
                let counts = cpu
                    .and_then(|p| self.stats.get(&(p, b as u32)))
                    .copied()
                    .unwrap_or_default();
                if op == Op::StatResidency {
                    counts.1
                } else {
                    counts.0
                }
            }
            Op::MigrateInfoType => match self.resident {
                Residency::Multiple => 2,
                Residency::Single { migratable, .. } => u64::from(!migratable),
                Residency::Unavailable => u64::MAX,
            },
            Op::MigrateInfoUpCpu => match self.resident {
                Residency::Single { cpu, .. } => cpu.affinity(),
                _ => u64::MAX,
            },
            Op::Migrate => {
                if !matches!(
                    self.resident,
                    Residency::Single {
                        migratable: true,
                        ..
                    }
                ) {
                    return DENIED;
                }
                let Some(cpu) = cpu else {
                    return BAD;
                };
                if !matches!(self.health.get(&cpu), Some(Logical::On)) {
                    return DENIED;
                }
                self.resident = Residency::Single {
                    cpu,
                    migratable: true,
                };
                0
            }
            Op::MemProtect => u64::from(core::mem::replace(&mut self.protected, a != 0)),
            Op::MemProtectCheckRange => {
                if self.cfg.ram.contains(&a)
                    && b.checked_sub(1)
                        .and_then(|n| a.checked_add(n))
                        .is_some_and(|end| self.cfg.ram.contains(&end))
                {
                    0
                } else {
                    DENIED
                }
            }
            Op::CpuDefaultSuspend => {
                if a % 4 == 0 {
                    0
                } else {
                    BAD
                }
            }
            Op::CpuFreeze | Op::CpuOff => {
                if matches!(self.resident,Residency::Single{cpu,..} if cpu==self.caller) {
                    return DENIED;
                }
                self.health.insert(self.caller, Logical::Off);
                self.left = Some(op);
                0
            }
            Op::SystemOff | Op::SystemReset | Op::SystemSuspend | Op::SystemReset2 => {
                if op == Op::SystemSuspend
                    && self
                        .health
                        .iter()
                        .any(|(cpu, v)| *cpu != self.caller && !matches!(v, Logical::Off))
                {
                    return DENIED;
                }
                self.left = Some(op);
                0
            }
        }
    }
}
impl Endpoint for Model {
    fn input(&mut self, frame: Registers) {
        self.input = frame;
        self.complete = false;
    }
    fn output(&self) -> Registers {
        self.output
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        u32::from(o == COMPLETE.offset && self.complete)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o == ENTER.offset {
            self.valid &= self.input[0] == u64::from(v);
            self.frames.push(self.input);
            self.complete = true;
            self.output = [0; 8];
            self.output[0] = self.execute(cx.now());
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
        false
    }
}
