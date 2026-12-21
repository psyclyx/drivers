//! DBGC framework channel, plugin assignment and power recovery.
//! linux: exynos-adv-tracer.c adv_tracer_ipc_channel_probe,
//! adv_tracer_ipc_request_channel, eat_ipc_dbgc_panic.
use crate::{
    Channel, Error, Fault, Half, Invalid, Message, Mode, Notice, Plugin, Result,
    channel::Slot,
    error::{bus, mailbox},
    wire::{
        BYTES, CH_CLEAR, CH_INIT, CH_RELEASE, CONTROL, COUNT, FRAMEWORK, IS_ATTACHED, KERNEL_BOOT,
        SJTAG_STATUS, SJTAG_TIME, SR,
    },
};
use core::time::Duration;
use gs_mailbox::{Config as Geometry, Mailbox};
use hw::{
    Bound, BusAddr, Diag, DmaBuffer, Hal, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use syscon::Syscon;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapped with no register access.
    Attached,
    /// Clearing firmware assignments.
    Starting,
    /// Channels available.
    Running,
    /// Released with mask restored.
    Stopped,
    /// Power cycle in progress.
    Reset,
    /// Recovery required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Configured,
        Running => Running,
        Stopped => Stopped,
        Reset => Reset,
        Failed => Failed,
    }
}
/// Firmware and recovery deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Previous request still on the outbound wire.
    pub space: Bound,
    /// Manual polling.
    pub poll: Bound,
    /// IRQ delivery.
    pub irq: Bound,
    /// Debug controller settling time.
    pub restart: Duration,
}
impl Timeouts {
    /// EAT_IPC_TIMEOUT and the interruptible completion timeout.
    pub const LINUX: Self = Self {
        space: Bound::new(ms(100), us(10)),
        poll: Bound::new(ms(100), us(10)),
        irq: Bound::new(ms(1000), us(100)),
        restart: ms(10),
    };
}
/// PMU shared register offsets for a debug-core reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// Bit zero requests power.
    pub control: Reg<u32>,
    /// A nonzero value indicates operation.
    pub status: Reg<u32>,
}
/// Powered mailbox resource and IRQ geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Mapped bytes, beginning with mailbox control.
    pub bytes: usize,
    /// Local flag placement from intr-bitoffset.
    pub half: Half,
    /// Poll timing and power-up delay.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux timing with the caller's interrupt bank and mapping size.
    #[must_use]
    pub const fn new(bytes: usize, half: Half) -> Self {
        Self {
            bytes,
            half,
            timeouts: Timeouts::LINUX,
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Task {
    Clear,
    Boot,
    Discover(Plugin),
    Allocate(Plugin),
    Release(Channel),
    SjtagStatus,
    SjtagTime(BusAddr),
}
impl Task {
    fn frame(self) -> (Mode, [u32; 4]) {
        let (mode, cmd, x, y) = match self {
            Self::SjtagStatus => (Mode::Polling, SJTAG_STATUS, 0, 0),
            Self::SjtagTime(_) => (Mode::Polling, SJTAG_TIME, 0, 0),
            Self::Clear => (Mode::OneWay, CH_CLEAR, 0, 0),
            Self::Boot => (Mode::OneWay, KERNEL_BOOT, 0, 0),
            Self::Discover(p) => (Mode::Polling, IS_ATTACHED, u32::from_le_bytes(p.name), 0),
            Self::Allocate(p) => (
                Mode::Polling,
                CH_INIT,
                u32::from(p.words),
                u32::from_le_bytes(p.name),
            ),
            Self::Release(ch) => (Mode::Polling, CH_RELEASE, u32::from(ch.index()), 0),
        };
        (mode, [u32::from(cmd), x, y, 0])
    }
}
/// One mailbox. Plugin allocations and requests survive cancelled waits.
pub struct Controller<M> {
    pub(crate) mail: Mailbox<M>,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) slots: [Slot; COUNT],
    control: Option<Task>,
    serial: u64,
    saved: Option<u16>,
}
impl<M: Mmio> Controller<M> {
    /// Validate register extent and waiting policy without probing hardware.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        let time = cfg.timeouts;
        if cfg.bytes < SR.offset + (usize::from(FRAMEWORK) + usize::from(CONTROL)) * 4
            || cfg.bytes > BYTES
            || !cfg.bytes.is_multiple_of(4)
            || [time.space, time.poll, time.irq]
                .iter()
                .any(|b| b.poll.is_zero())
        {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            mail: Mailbox::with_receive_half(m, Geometry::DBGC, cfg.half).map_err(mailbox)?,
            cfg,
            state: State::Attached,
            slots: [Slot::EMPTY; COUNT],
            control: None,
            serial: 0,
            saved: None,
        })
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configured mapping limits.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Return a quiescent mapping to the owner.
    pub fn into_registers(self) -> M {
        self.mail.into_registers()
    }
    pub(crate) fn serial(&mut self) -> Result<u64> {
        self.serial = self.serial.checked_add(1).ok_or(Invalid::State)?;
        Ok(self.serial)
    }
    /// Current allocation by plugin name.
    #[must_use]
    pub fn find(&self, name: [u8; 4]) -> Option<Channel> {
        self.slots[1..]
            .iter()
            .filter_map(|s| s.channel)
            .find(|ch| ch.plugin().name == name)
    }
    /// Take an unsolicited framework event, including an exception.
    pub fn framework_notice(&mut self) -> Option<Notice> {
        self.slots[0].notice.take()
    }
    pub(crate) fn check_client(&self, ch: Channel) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if ch.index() == 0 || self.control == Some(Task::Release(ch)) {
            return Err(Invalid::Channel.into());
        }
        self.slot(ch)?;
        Ok(())
    }
    fn apply_mask(&mut self) -> Result<()> {
        let assigned = self
            .slots
            .iter()
            .filter_map(|s| s.channel)
            .fold(0, |mask, ch| mask | ch.bit());
        let old = self.saved.ok_or(Invalid::State)?;
        self.mail.enable((old & !0xff) | assigned).map_err(mailbox)
    }
    // linux: sjtag-driver.c send_ipc_cmd. Both commands return the sampled
    // hardware status in word 1. The timer is written out of line.
    async fn debug_sample(
        &mut self,
        h: &(impl Hal + ?Sized),
        task: Task,
    ) -> Result<gsa::sjtag::Status> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.control.get_or_insert(task);
        let reply = self.framework(h, task).await?;
        gsa::sjtag::Status::decode(reply.words()[1]).map_err(|raw| Fault::Sjtag(raw).into())
    }

    /// Sample AP debug status. Retry the same operation after cancellation.
    pub async fn sjtag_status(&mut self, h: &(impl Hal + ?Sized)) -> Result<gsa::sjtag::Status> {
        self.debug_sample(h, Task::SjtagStatus).await
    }

    /// Sample AP debug status and the timer from the same firmware request.
    /// Supply the mapped four-byte timer at the start of the reserved SJTAG
    /// exchange area. The placement is fixed by the firmware's snapshot
    /// layout and is never sent over IPC. Keep the reservation mapped during
    /// a cancelled wait and resume with the same word, or reset DBGC.
    pub async fn sjtag_time(
        &mut self,
        h: &(impl Hal + ?Sized),
        timer: &(impl DmaBuffer + ?Sized),
    ) -> Result<gsa::sjtag::Report> {
        let address = timer.bus_addr();
        if timer.len() != 4 || !address.0.is_multiple_of(4) || address.0.checked_add(4).is_none() {
            return Err(Invalid::Config.into());
        }
        let status = self.debug_sample(h, Task::SjtagTime(address)).await?;
        // The framework's response fence precedes cache maintenance.
        timer.sync_for_cpu(0, 4);
        Ok(gsa::sjtag::Report {
            status,
            consent: None,
            ticks: timer.read_u32_le(0),
        })
    }
    async fn framework(&mut self, h: &(impl Hal + ?Sized), task: Task) -> Result<Message> {
        if self.control != Some(task) {
            return Err(Invalid::Busy.into());
        }
        let ch = self.slots[0].channel.ok_or(Invalid::State)?;
        let ticket = if let Some(ticket) = self.slots[0].pending {
            ticket
        } else {
            let (mode, words) = task.frame();
            self.post(h, h, ch, mode, &words).await?
        };
        let rc = self.complete(h, h, ticket).await;
        if self.slots[0].pending.is_none() {
            self.control = None;
            if matches!(rc, Err(Error::Device(Fault::Reply(_)))) {
                enter(h, &mut self.state, State::Failed);
            }
        }
        rc
    }
    /// Clear old channels and notify firmware of kernel boot. After a
    /// cancelled or timed-out boot, call this method again.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => {
                let saved = self.mail.enabled().map_err(mailbox)?;
                self.mail.ack(0xff).map_err(mailbox)?;
                self.saved = Some(saved);
                self.slots[0] = Slot::new(Channel::control(self.serial()?));
                self.control = Some(Task::Clear);
                enter(h, &mut self.state, State::Starting);
            }
            State::Starting => {}
            _ => return Err(Invalid::State.into()),
        }
        self.apply_mask()?;
        if self.control == Some(Task::Clear) {
            self.framework(h, Task::Clear).await?;
            self.control = Some(Task::Boot);
        }
        self.framework(h, Task::Boot).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Discover and allocate one plugin. A second call with the same
    /// parameters resumes an interrupted allocation.
    pub async fn open(&mut self, h: &(impl Hal + ?Sized), p: Plugin) -> Result<Channel> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !p.valid() || self.find(p.name).is_some() {
            return Err(Invalid::Plugin.into());
        }
        if self.control.is_none() {
            self.control = Some(Task::Discover(p));
        }
        if self.control == Some(Task::Discover(p)) {
            self.framework(h, Task::Discover(p)).await?;
            self.control = Some(Task::Allocate(p));
        }
        let reply = self.framework(h, Task::Allocate(p)).await?;
        let assignment = self.claim(p, reply);
        if assignment.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        assignment
    }
    fn claim(&mut self, p: Plugin, msg: Message) -> Result<Channel> {
        let serial = self.serial()?;
        let ch = Channel::parse(p, msg.service()?, self.cfg.bytes, serial)?;
        let index = usize::from(ch.index());
        if self.slots[index].channel.is_some()
            || self
                .slots
                .iter()
                .filter_map(|s| s.channel)
                .any(|other| ch.overlap(other))
        {
            return Err(Fault::Assignment.into());
        }
        self.slots[index] = Slot::new(ch);
        self.apply_mask()?;
        Ok(ch)
    }
    /// Release one quiescent assignment. Drain notifications first.
    pub async fn close(&mut self, h: &(impl Hal + ?Sized), ch: Channel) -> Result<()> {
        if self.state != State::Running || ch.index() == 0 {
            return Err(Invalid::State.into());
        }
        let task = Task::Release(ch);
        let slot = self.slot(ch)?;
        if slot.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        if slot.notice.is_some() || self.mail.pending().map_err(mailbox)? & ch.bit() != 0 {
            return Err(Invalid::Notice.into());
        }
        if self.control.is_none() {
            self.control = Some(task);
        }
        self.framework(h, task).await?;
        self.slots[usize::from(ch.index())] = Slot::EMPTY;
        let rc = self.apply_mask();
        if rc.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        rc
    }
    /// Release all idle channels and restore the inherited interrupt mask.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if let Some(Task::Release(ch)) = self.control {
            self.close(h, ch).await?;
        } else if self.control.is_some() {
            return Err(Invalid::Busy.into());
        }
        for i in 1..COUNT {
            if let Some(ch) = self.slots[i].channel {
                self.close(h, ch).await?;
            }
        }
        if self.slots[0].notice.is_some() || self.mail.pending().map_err(mailbox)? & 1 != 0 {
            return Err(Invalid::Notice.into());
        }
        self.mail
            .enable(self.saved.ok_or(Invalid::State)?)
            .map_err(mailbox)?;
        self.saved = None;
        self.slots[0] = Slot::EMPTY;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Invalidate all tickets after an externally confirmed hardware reset.
    /// Restore interrupt ownership before starting a new session.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if let Some(saved) = self.saved {
            self.mail.enable(saved).map_err(mailbox)?;
        }
        self.saved = None;
        self.slots.fill(Slot::EMPTY);
        self.control = None;
        enter(h, &mut self.state, State::Attached);
        Ok(())
    }
    /// Power-cycle a failed debug core with dependent users stopped.
    /// A cancelled recovery leaves the controller in reset. Repeat to
    /// issue a new power cycle. The platform chooses any escalation.
    pub async fn recover(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        pmu: &mut (impl Syscon + ?Sized),
        power: Power,
    ) -> Result<()> {
        if !power.control.offset.is_multiple_of(4)
            || !power.status.offset.is_multiple_of(4)
            || power.control == power.status
        {
            return Err(Invalid::Config.into());
        }
        enter(h, &mut self.state, State::Reset);
        pmu.update(power.control, 1, 0).map_err(bus)?;
        pmu.update(power.control, 1, 1).map_err(bus)?;
        wait::delay(h, self.cfg.timeouts.restart).await;
        if pmu.status(power.status).map_err(bus)? == 0 {
            enter(h, &mut self.state, State::Failed);
            return Err(Fault::Reset.into());
        }
        self.after_reset(h)
    }
}
