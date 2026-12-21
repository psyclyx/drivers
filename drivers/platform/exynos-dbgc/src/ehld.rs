//! Early hard-lockup detector. Linux exynos-ehld.c and exynos-ehld-ipc.c.
//!
//! Give a monitor exclusive use of an ELD channel. Supply a dedicated
//! uncached snapshot header mapping and one local [perf::Pinned] PMU
//! per participating CPU. Run [Monitor::online] on each initial CPU,
//! then [Monitor::start]. Keep the CPU and perf provider paired for the
//! lifetime of the binding. Use [Monitor::sampler] on that CPU's tick or
//! pinned timer. The caller owns scheduling, interrupt routing and
//! escalation. The driver never enters a debugger or triggers a panic.
//!
//! Quiesce samplers before hotplug, system sleep or channel reset. A
//! cancelled operation retains both its counter and any DBGC ticket.
//! Retry on that CPU or detach it. After [Monitor::stop], call
//! [Monitor::offline] on every remaining CPU and wait for [State::Stopped]
//! before closing the plugin.
pub mod snapshot;
use crate::{
    Channel, Controller, Error, Fault, Invalid, Result,
    plugins::{Detector, ELD},
};
use hw::{Diag, Hal, Mmio, lifecycle::enter};
use perf::Pinned;
use snapshot::{CPUS, Slot};
pub use snapshot::{IrqHandle, Sampler, Status};

/// Arm PMUv3 INST_RETIRED, PERF_COUNT_HW_INSTRUCTIONS.
pub const INSTRUCTIONS: perf::Event = perf::Event::Raw(8);

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Reserving counters for initial CPUs.
    Attached,
    /// Initializing ELD.
    Starting,
    /// Monitoring enabled.
    Running,
    /// Disabling monitoring.
    Pausing,
    /// Suspended.
    Paused,
    /// Restoring monitoring.
    Resuming,
    /// Disabling firmware before detaching counters.
    Stopping,
    /// Waiting for remaining CPU detachments.
    Draining,
    /// No remaining firmware or PMU obligations.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Pausing => Configured,
        Paused => Configured,
        Resuming => Configured,
        Stopping => Configured,
        Draining => Configured,
        Stopped => Stopped,
    }
}
/// Platform ELD policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Participating logical CPUs.
    pub possible: u16,
    /// Firmware sample period in milliseconds.
    pub interval_ms: u32,
    /// Warning sample count.
    pub warnings: u32,
}

impl Config {
    /// Check both the caller's storage bound and the snapshot layout.
    #[must_use]
    pub const fn valid(self, slots: usize) -> bool {
        slots > 0
            && slots <= CPUS
            && self.possible != 0
            && (self.possible as u32) >> slots == 0
            && self.interval_ms != 0
    }
}
/// System sleep and system idle can overlap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Suspend {
    /// Linux PM_SUSPEND_PREPARE.
    System = 1,
    /// Linux SICD_ENTER.
    Idle = 2,
}

#[derive(Clone, Copy)]
enum Binding<I> {
    Free,
    Joining(I),
    Online(I, u8),
    Leaving(I),
}

fn counter_error(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Counter(k).into(),
    }
}
async fn request(
    c: &mut Controller<impl Mmio>,
    h: &(impl Hal + ?Sized),
    ch: Channel,
    op: Detector,
) -> Result<Option<bool>> {
    // The monitor owns this channel. Every operation here is an idempotent
    // setter or a query. Drain a previous reply before submitting a new one.
    if let Some(ticket) = c.pending(ch)? {
        c.finish(h, ticket).await?;
    }
    c.detector(h, ch, op).await
}
async fn enable(
    c: &mut Controller<impl Mmio>,
    h: &(impl Hal + ?Sized),
    ch: Channel,
    enabled: bool,
) -> Result<()> {
    request(c, h, ch, Detector::Enable(enabled)).await?;
    if request(c, h, ch, Detector::Enabled).await? != Some(enabled) {
        return Err(Fault::Enable.into());
    }
    Ok(())
}

/// Control plane for a single shared ELD instance. `N` covers the highest
/// possible CPU index, including holes.
pub struct Monitor<M, I, const N: usize> {
    header: M,
    channel: Channel,
    config: Config,
    state: State,
    suspended: u8,
    replay: bool,
    cores: [Binding<I>; N],
}
impl<M: Mmio, I: Copy + Eq, const N: usize> Monitor<M, I, N> {
    /// Bind an ELD allocation and debug snapshot header without touching either.
    pub fn new(header: M, channel: Channel, config: Config) -> Result<Self> {
        if channel.plugin() != ELD {
            return Err(Invalid::Plugin.into());
        }
        if !config.valid(N) {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            header,
            channel,
            config,
            state: State::Attached,
            suspended: 0,
            replay: false,
            cores: [Binding::Free; N],
        })
    }
    /// ELD policy and topology.
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Current monitor phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// CPUs with a PMU reference. Includes partially completed hotplug.
    pub fn owned(&self) -> u16 {
        self.cores.iter().enumerate().fold(0, |mask, (i, v)| {
            if matches!(v, Binding::Free) {
                mask
            } else {
                mask | 1 << i
            }
        })
    }
    fn index(&self, cpu: u8) -> Result<usize> {
        if usize::from(cpu) >= N || self.config.possible & (1 << cpu) == 0 {
            return Err(Invalid::Cpu.into());
        }
        Ok(usize::from(cpu))
    }
    fn settled(&self) -> bool {
        self.cores
            .iter()
            .all(|b| matches!(b, Binding::Free | Binding::Online(..)))
    }
    /// Reserve one instruction counter and publish its hardware slot.
    /// Call on the target CPU. Retry with the same PMU after interruption.
    /// Linux exynos_ehld_start_cpu.
    pub async fn online(
        &mut self,
        c: &mut Controller<impl Mmio>,
        h: &(impl Hal + ?Sized),
        cpu: u8,
        p: &mut (impl Pinned<Id = I> + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Running | State::Paused) {
            return Err(Invalid::State.into());
        }
        let i = self.index(cpu)?;
        let id = match self.cores[i] {
            Binding::Free => {
                let id = p.open(INSTRUCTIONS).map_err(counter_error)?;
                self.cores[i] = Binding::Joining(id);
                id
            }
            Binding::Joining(id) => id,
            _ => return Err(Invalid::Busy.into()),
        };
        let first = p.physical(id).map_err(counter_error)?;
        if first.index >= 31 {
            return Err(Invalid::Counter.into());
        }
        Slot::new(&self.header, cpu)?.publish(first.raw as u32)?;
        request(
            c,
            h,
            self.channel,
            Detector::Counter {
                cpu,
                counter: Some(first.index),
            },
        )
        .await?;
        if self.state != State::Attached {
            request(c, h, self.channel, Detector::Online { cpu, on: true }).await?;
        }
        self.cores[i] = Binding::Online(id, first.index);
        Ok(())
    }
    /// Quiesce this CPU's sampler first. Release the PMU slot only after
    /// firmware confirms the unbind. Linux exynos_ehld_stop_cpu.
    pub async fn offline(
        &mut self,
        c: &mut Controller<impl Mmio>,
        h: &(impl Hal + ?Sized),
        cpu: u8,
        p: &mut (impl Pinned<Id = I> + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Running | State::Paused | State::Draining
        ) {
            return Err(Invalid::State.into());
        }
        let i = self.index(cpu)?;
        let id = match self.cores[i] {
            Binding::Joining(id) | Binding::Online(id, _) | Binding::Leaving(id) => id,
            Binding::Free => return Err(Invalid::Cpu.into()),
        };
        self.cores[i] = Binding::Leaving(id);
        if self.state != State::Attached {
            request(c, h, self.channel, Detector::Online { cpu, on: false }).await?;
        }
        request(c, h, self.channel, Detector::Counter { cpu, counter: None }).await?;
        Slot::new(&self.header, cpu)?.publish(snapshot::PM)?;
        p.close(id).map_err(counter_error)?;
        self.cores[i] = Binding::Free;
        if self.state == State::Draining && self.owned() == 0 {
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }
    /// Configure the initial CPU set and verify the firmware enable flag.
    /// Linux ehld_probe. Start after binding at least one CPU.
    pub async fn start(
        &mut self,
        c: &mut Controller<impl Mmio>,
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Starting) {
            return Err(Invalid::State.into());
        }
        if !self.settled() {
            return Err(Invalid::Busy.into());
        }
        let online = self.owned();
        if online == 0 {
            return Err(Invalid::Cpu.into());
        }
        enter(h, &mut self.state, State::Starting);
        if self.replay {
            for (i, b) in self.cores.iter().enumerate() {
                if let Binding::Online(_, index) = *b {
                    request(
                        c,
                        h,
                        self.channel,
                        Detector::Counter {
                            cpu: i as u8,
                            counter: Some(index),
                        },
                    )
                    .await?;
                }
            }
        }
        request(
            c,
            h,
            self.channel,
            Detector::Initialize {
                interval: self.config.interval_ms,
                warnings: self.config.warnings,
                online: u32::from(online),
            },
        )
        .await?;
        let paused = self.suspended != 0;
        enable(c, h, self.channel, !paused).await?;
        self.replay = false;
        enter(
            h,
            &mut self.state,
            if paused {
                State::Paused
            } else {
                State::Running
            },
        );
        Ok(())
    }
    /// Borrow a per-CPU timer context. Use only one active instance per CPU.
    pub fn sampler(&self, cpu: u8) -> Result<Sampler<M, I>>
    where
        M: Clone,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let Binding::Online(id, index) = self.cores[self.index(cpu)?] else {
            return Err(Invalid::Cpu.into());
        };
        Ok(Sampler::new(
            Slot::new(self.header.clone(), cpu)?,
            id,
            index,
        ))
    }
    /// Split a snapshot status reader for one possible CPU. A caller can
    /// service all status words after any firmware lockup notification.
    pub fn irq_handle(&self, cpu: u8) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.index(cpu)?;
        Ok(IrqHandle(Slot::new(self.header.clone(), cpu)?))
    }
    /// Pause for either suspend source or clear its vote. Only the last
    /// release re-enables firmware. For local CPU idle, use [Sampler::idle].
    /// Linux exynos_ehld_pm_notifier and exynos_ehld_sicd_notifier.
    pub async fn suspend(
        &mut self,
        c: &mut Controller<impl Mmio>,
        h: &(impl Hal + ?Sized),
        reason: Suspend,
        paused: bool,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Running | State::Pausing | State::Paused | State::Resuming
        ) {
            return Err(Invalid::State.into());
        }
        if !self.settled() {
            return Err(Invalid::Busy.into());
        }
        if paused {
            self.suspended |= reason as u8;
        } else {
            self.suspended &= !(reason as u8);
        }
        if self.suspended != 0 {
            if self.state == State::Paused {
                return Ok(());
            }
            enter(h, &mut self.state, State::Pausing);
            enable(c, h, self.channel, false).await?;
            enter(h, &mut self.state, State::Paused);
        } else if self.state != State::Running {
            enter(h, &mut self.state, State::Resuming);
            for i in 0..N {
                if self.config.possible & (1 << i) != 0 {
                    Slot::new(&self.header, i as u8)?.publish(snapshot::PM_POST)?;
                }
            }
            enable(c, h, self.channel, true).await?;
            enter(h, &mut self.state, State::Running);
        }
        Ok(())
    }
    /// Quiesce the old channel and all samplers first. After a confirmed
    /// firmware reset, provide a fresh ELD allocation. Pending counter
    /// references remain owned. Finish any hotplug before [Self::start].
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized), channel: Channel) -> Result<()> {
        if self.state == State::Stopped {
            return Err(Invalid::State.into());
        }
        if channel.plugin() != ELD || channel == self.channel {
            return Err(Invalid::Channel.into());
        }
        self.channel = channel;
        self.replay = true;
        enter(h, &mut self.state, State::Attached);
        Ok(())
    }
    /// Disable monitoring. Release any remaining slots with [Self::offline].
    /// A firmware error leaves all PMU references owned for retry.
    pub async fn stop(
        &mut self,
        c: &mut Controller<impl Mmio>,
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if matches!(self.state, State::Stopped | State::Draining) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        enable(c, h, self.channel, false).await?;
        let next = if self.owned() == 0 {
            State::Stopped
        } else {
            State::Draining
        };
        enter(h, &mut self.state, next);
        Ok(())
    }
}
