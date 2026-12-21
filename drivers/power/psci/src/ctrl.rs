//! Discovery and CPU power management. linux: drivers/firmware/psci/psci.c
//! and arch/arm64/kernel/psci.c.
use crate::{
    Affinity, Cpu, Entry, Error, Fault, Format, Hardware, Invalid, Kind, Mode, PowerState, Reset,
    Residency, Result, Unsupported, Version, Wait, error::transport, wire::Operation as Op,
};
use core::convert::Infallible;
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{self, Bound},
};
use smccc::{Function, Monitor};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Waiting for a conduit.
    Attached,
    /// Negotiating firmware support.
    Discovering,
    /// Power operations available.
    Running,
    /// Incomplete discovery.
    Failed,
    /// Initial coordination restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Discovering => Handoff,
        Running => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Wait policy for a secondary CPU.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// AFFINITY_INFO polling.
    pub affinity: Bound,
}
impl Timeouts {
    /// linux: cpu_psci_cpu_kill polls for up to 100 ms at 100–1000 µs.
    pub const LINUX: Self = Self {
        affinity: Bound::new(ms(100), us(100)),
    };
}
/// Firmware contract on entry.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Boot coordination, restored at stop.
    pub initial: Mode,
    /// Poll bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// Platform-coordinated mode at reset.
    pub const LINUX: Self = Self {
        initial: Mode::Platform,
        timeouts: Timeouts::LINUX,
    };
}
/// Capabilities negotiated with the active firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// PSCI revision.
    pub version: Version,
    /// Calling convention revision.
    pub smccc: Version,
    /// StateID encoding.
    pub format: Format,
    /// OS coordination available for CPU_SUSPEND.
    pub os_initiated: bool,
    available: u32,
}
impl Detected {
    /// Native function availability. The optional migration calls on
    /// PSCI 0.2 have to be tried before their support can be determined.
    #[must_use]
    pub const fn available(self, op: Op) -> bool {
        self.available & op.bit() != 0
    }
    /// Statistics calls require positive feature discovery as all
    /// return bits are payload. Arm DEN0022E 5.21.3.
    #[must_use]
    pub const fn statistics(self) -> bool {
        self.available(Op::StatCount) && self.available(Op::StatResidency)
    }
}
fn exchange<M: Monitor + ?Sized>(m: &mut M, op: Op, args: [u64; 3]) -> Result<u64> {
    Ok(m.invoke(op.frame(args)).map_err(transport)?[0])
}
fn status<M: Monitor + ?Sized>(m: &mut M, op: Op, args: [u64; 3]) -> Result<u64> {
    op.status(exchange(m, op, args)?)
}
fn feature<M: Monitor + ?Sized>(m: &mut M, f: Function) -> Result<Option<u32>> {
    match status(m, Op::Features, [u64::from(f.raw()), 0, 0]) {
        Ok(bits) => Ok(Some(bits as u32)),
        Err(Error::Unsupported(_)) => Ok(None),
        Err(e) => Err(e),
    }
}
// linux: psci_probe, psci_init_cpu_suspend, psci_init_system_reset2,
// psci_init_smccc. Optional native calls are queried exactly once.
fn probe<M: Monitor + ?Sized>(m: &mut M) -> Result<Detected> {
    let raw = status(m, Op::Version, [0; 3])? as u32;
    let version = Version {
        major: (raw >> 16) as u16,
        minor: raw as u16,
    };
    if version.major > 1 || (version.major == 0 && version.minor < 2) {
        return Err(Unsupported::Version(raw).into());
    }
    let mut d = Detected {
        version,
        smccc: Version::V1_0,
        format: Format::Original,
        os_initiated: false,
        available: 0,
    };
    // PSCI 0.2 has no FEATURES. Calls through SYSTEM_RESET were
    // defined then. Optional residency functions may return NOT_SUPPORTED.
    if version.major == 0 {
        d.available = Op::Features.bit() - 1;
        return Ok(d);
    }
    for op in Op::ALL {
        match op {
            Op::Version
            | Op::CpuOff
            | Op::CpuOn
            | Op::AffinityInfo
            | Op::Features
            | Op::SystemReset
            | Op::SystemOff => d.available |= op.bit(),
            _ => {
                if let Some(flags) = feature(m, op.function())? {
                    d.available |= op.bit();
                    if op == Op::CpuSuspend {
                        d.format = if flags & 2 == 0 {
                            Format::Original
                        } else {
                            Format::Extended
                        };
                        d.os_initiated = flags & 1 != 0;
                    }
                }
            }
        }
    }
    d.os_initiated &= d.available(Op::SetSuspendMode);
    if feature(m, smccc::VERSION)?.is_some() {
        d.smccc = smccc::version(m).map_err(transport)?;
    }
    Ok(d)
}
/// One negotiated PSCI service. Per-CPU state lives with the caller.
pub struct Controller {
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    mode: Option<Mode>,
}
impl Controller {
    /// Attach without entering firmware.
    #[must_use]
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            detected: None,
            mode: None,
        }
    }
    /// Lifecycle phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Negotiation result, if running.
    #[must_use]
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Current coordination mode. Absent before negotiation and after
    /// a lost acknowledgement until a mode is confirmed again.
    #[must_use]
    pub const fn mode(&self) -> Option<Mode> {
        self.mode
    }
    /// Perform read-only service discovery. Retry after conduit recovery.
    pub fn start<M: Monitor + ?Sized>(
        &mut self,
        h: &(impl Diag + ?Sized),
        m: &mut M,
    ) -> Result<Detected> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Discovering);
        match probe(m).and_then(|d| {
            if self.cfg.initial == Mode::Os && !d.os_initiated {
                Err(Error::Unsupported(Unsupported::Mode))
            } else {
                Ok(d)
            }
        }) {
            Ok(d) => {
                self.detected = Some(d);
                self.mode = Some(self.cfg.initial);
                enter(h, &mut self.state, State::Running);
                Ok(d)
            }
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e)
            }
        }
    }
    fn ready(&self) -> Result<Detected> {
        self.detected.ok_or(Error::Invalid(Invalid::State))
    }
    fn check(&self, op: Op) -> Result<()> {
        if !self.ready()?.available(op) {
            return Err(Unsupported::Function(op.function().raw()).into());
        }
        Ok(())
    }
    fn read<M: Monitor + ?Sized>(&self, m: &mut M, op: Op, args: [u64; 3]) -> Result<u64> {
        self.check(op)?;
        status(m, op, args)
    }
    fn command<M: Monitor + ?Sized>(&self, m: &mut M, op: Op, args: [u64; 3]) -> Result<()> {
        match self.read(m, op, args)? {
            0 => Ok(()),
            n => Err(Fault::Reply(n).into()),
        }
    }
    fn leave<M: Monitor + ?Sized>(&self, m: &mut M, op: Op, args: [u64; 3]) -> Result<Infallible> {
        self.command(m, op, args)?;
        Err(Fault::Returned(op.function().raw()).into())
    }
    /// Query a specific function ID, including non-native versions.
    pub fn features<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        function: Function,
    ) -> Result<Option<u32>> {
        self.check(Op::Features)?;
        feature(m, function)
    }
    /// Change suspend coordination while no other CPU enters idle.
    /// linux: psci_set_osi_mode. Firmware can reject a busy transition.
    pub fn set_mode<M: Monitor + ?Sized>(&mut self, m: &mut M, mode: Mode) -> Result<()> {
        let d = self.ready()?;
        if self.mode == Some(mode) {
            return Ok(());
        }
        if !d.os_initiated {
            return Err(Unsupported::Mode.into());
        }
        let op = Op::SetSuspendMode;
        let reply = exchange(m, op, [mode as u64, 0, 0]).inspect_err(|_| self.mode = None)?;
        if op.status(reply)? != 0 {
            self.mode = None;
            return Err(Fault::Reply(reply).into());
        }
        self.mode = Some(mode);
        Ok(())
    }
    /// Return coordination to its handoff state and detach.
    pub fn stop<M: Monitor + ?Sized>(&mut self, h: &(impl Diag + ?Sized), m: &mut M) -> Result<()> {
        self.set_mode(m, self.cfg.initial)?;
        self.mode = None;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Start a secondary CPU. ALREADY_ON and ON_PENDING remain distinct.
    pub fn cpu_on<M: Monitor + ?Sized>(&self, m: &mut M, target: Cpu, entry: Entry) -> Result<()> {
        self.command(
            m,
            Op::CpuOn,
            [target.affinity(), entry.address(), entry.context()],
        )
    }
    /// Power down the calling CPU after local context teardown.
    pub fn cpu_off<M: Monitor + ?Sized>(&self, m: &mut M) -> Result<Infallible> {
        self.leave(m, Op::CpuOff, [0; 3])
    }
    /// Stop executing until a CPU_ON restarts the calling CPU.
    pub fn freeze<M: Monitor + ?Sized>(&self, m: &mut M) -> Result<Infallible> {
        self.leave(m, Op::CpuFreeze, [0; 3])
    }
    /// Logical affinity state. Level zero is a single CPU.
    pub fn affinity<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        cpu: Cpu,
        level: u8,
    ) -> Result<Affinity> {
        let group = cpu.group(level).ok_or(Invalid::Level)?;
        match self.read(m, Op::AffinityInfo, [group, u64::from(level), 0])? {
            0 => Ok(Affinity::On),
            1 => Ok(Affinity::Off),
            2 => Ok(Affinity::Pending),
            n => Err(Fault::Reply(n).into()),
        }
    }
    /// Poll the firmware side of a CPU transition. Timeout leaves the
    /// transition in progress. Resume with the same target.
    pub async fn wait_for<M: Monitor + ?Sized>(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        m: &mut M,
        cpu: Cpu,
        want: Affinity,
    ) -> Result<()> {
        wait::until(
            h,
            Wait::Affinity,
            self.cfg.timeouts.affinity,
            || match self.affinity(m, cpu, 0) {
                Ok(v) => (v == want).then_some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
    /// Physical power state. Nonzero levels are implementation specific.
    pub fn hardware<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        cpu: Cpu,
        level: u32,
    ) -> Result<Hardware> {
        match self.read(m, Op::NodeHwState, [cpu.affinity(), u64::from(level), 0])? {
            0 => Ok(Hardware::On),
            1 => Ok(Hardware::Off),
            2 => Ok(Hardware::Standby),
            n => Err(Fault::Reply(n).into()),
        }
    }

    /// Trusted OS placement. Query again after a migration. linux:
    /// psci_init_migrate, psci_tos_resident_on.
    pub fn residency<M: Monitor + ?Sized>(&self, m: &mut M) -> Result<Residency> {
        let kind = match self.read(m, Op::MigrateInfoType, [0; 3]) {
            Ok(2) => return Ok(Residency::Multiple),
            Ok(k @ 0..=1) => k,
            Ok(n) => return Err(Fault::Reply(n).into()),
            Err(Error::Unsupported(_)) => return Ok(Residency::Unavailable),
            Err(e) => return Err(e),
        };
        let affinity = self.read(m, Op::MigrateInfoUpCpu, [0; 3])?;
        let cpu = Cpu::from_affinity(affinity).ok_or(Fault::Reply(affinity))?;
        Ok(Residency::Single {
            cpu,
            migratable: kind == 0,
        })
    }
    /// Move a uniprocessor Trusted OS to another online CPU.
    pub fn migrate<M: Monitor + ?Sized>(&self, m: &mut M, cpu: Cpu) -> Result<()> {
        self.command(m, Op::Migrate, [cpu.affinity(), 0, 0])
    }
    /// Enter a CPU idle state, providing a trampoline for power-down
    /// only. A zero return can also mean that wakeup was already pending.
    /// linux: psci_cpu_suspend_enter, psci_suspend_finisher.
    pub fn cpu_suspend<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        state: PowerState,
        entry: Option<Entry>,
    ) -> Result<()> {
        let format = self.ready()?.format;
        if self.mode.is_none() {
            return Err(Invalid::State.into());
        }
        let raw = state.encode(format).ok_or(Invalid::PowerState)?;
        let (pc, x0) = match (state.kind, entry) {
            (Kind::PowerDown, Some(e)) => (e.address(), e.context()),
            (Kind::Standby, None) => (0, 0),
            _ => return Err(Invalid::Entry.into()),
        };
        self.command(m, Op::CpuSuspend, [u64::from(raw), pc, x0])
    }
    /// Let firmware select the default idle state.
    pub fn default_suspend<M: Monitor + ?Sized>(&self, m: &mut M, entry: Entry) -> Result<()> {
        self.command(
            m,
            Op::CpuDefaultSuspend,
            [entry.address(), entry.context(), 0],
        )
    }
    /// Suspend to RAM after the caller has confirmed all peers are off.
    pub fn system_suspend<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        entry: Entry,
    ) -> Result<Infallible> {
        self.leave(m, Op::SystemSuspend, [entry.address(), entry.context(), 0])
    }
    /// Number of entries into a local power state since cold boot.
    /// Firmware may supply separate encodings for statistics and idle.
    pub fn count<M: Monitor + ?Sized>(&self, m: &mut M, cpu: Cpu, state: u32) -> Result<u64> {
        self.check(Op::StatCount)?;
        exchange(m, Op::StatCount, [cpu.affinity(), u64::from(state), 0])
    }
    /// Total residence time in microseconds. A zero can also mean an
    /// unknown combination of state and target.
    pub fn residency_us<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        cpu: Cpu,
        state: u32,
    ) -> Result<u64> {
        self.check(Op::StatResidency)?;
        exchange(m, Op::StatResidency, [cpu.affinity(), u64::from(state), 0])
    }
    /// Set cold-reset memory protection and return the previous policy.
    pub fn mem_protect<M: Monitor + ?Sized>(&self, m: &mut M, enable: bool) -> Result<bool> {
        match self.read(m, Op::MemProtect, [u64::from(enable), 0, 0])? {
            0 => Ok(false),
            1 => Ok(true),
            n => Err(Fault::Reply(n).into()),
        }
    }
    /// Check coverage of the entire physical range by MEM_PROTECT.
    pub fn protected_range<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        base: u64,
        length: u64,
    ) -> Result<bool> {
        if length == 0 || base.checked_add(length - 1).is_none() {
            return Err(Invalid::Range.into());
        }
        match self.command(m, Op::MemProtectCheckRange, [base, length, 0]) {
            Ok(()) => Ok(true),
            Err(Error::Device(Fault::Denied)) => Ok(false),
            Err(e) => Err(e),
        }
    }
    /// Shut the system down.
    pub fn system_off<M: Monitor + ?Sized>(&self, m: &mut M) -> Result<Infallible> {
        self.leave(m, Op::SystemOff, [0; 3])
    }
    /// Cold reboot. linux: psci_sys_reset.
    pub fn system_reset<M: Monitor + ?Sized>(&self, m: &mut M) -> Result<Infallible> {
        self.leave(m, Op::SystemReset, [0; 3])
    }
    /// Request a warm or vendor reset. No fallback to cold reset is
    /// implicit, as that would change memory retention semantics.
    pub fn system_reset2<M: Monitor + ?Sized>(
        &self,
        m: &mut M,
        reset: Reset,
    ) -> Result<Infallible> {
        self.leave(m, Op::SystemReset2, reset.encode().ok_or(Invalid::Reset)?)
    }
}
impl<M: Monitor + ?Sized> smccc::psci::Suspend<M> for Controller {
    type Error = Error;
    fn format(&self) -> Option<Format> {
        self.detected
            .filter(|d| self.mode.is_some() && d.available(Op::CpuSuspend))
            .map(|d| d.format)
    }
    fn suspend(&self, m: &mut M, state: PowerState, entry: Option<Entry>) -> Result<()> {
        self.cpu_suspend(m, state, entry)
    }
}
