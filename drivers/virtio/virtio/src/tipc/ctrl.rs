//! Resource-table sharing and negotiated device lifetime.
use super::{
    bus,
    table::{self, Info},
};
use crate::error::{Error, Fault, Invalid, Result};
use hw::{Barrier, Bound, Diag, DmaBuffer, DmaBytes, Fence, Hal, lifecycle::enter, time::ms};
use trusty::{Id, PAGE, Request, Service, Transfer, Trusty, pages};
pub(super) const STATE: Error = Error::Invalid(Invalid::TrustyState);
pub(super) const BUFFER: Error = Error::Invalid(Invalid::TrustyBuffer);
pub(super) const LIMIT: Error = Error::Invalid(Invalid::TrustyLimit);
/// IPC deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Online announcement after starting virtio.
    pub online: Bound,
    /// Connection reply.
    pub connect: Bound,
    /// Space for a control message.
    pub space: Bound,
}

impl Timeouts {
    /// linux: trusty-ipc.c REPLY_TIMEOUT and TXBUF_TIMEOUT. Apply the
    /// reply deadline to the initial online indication as well.
    pub const LINUX: Self = Self {
        online: Bound::new(ms(5000), ms(1)),
        connect: Bound::new(ms(5000), ms(1)),
        space: Bound::new(ms(15_000), ms(1)),
    };
}
/// Transport configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Per-phase deadlines.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux connection deadlines.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Table is private.
    Attached,
    /// Waiting for a resource table.
    Loading,
    /// Resetting newly discovered devices.
    Resetting,
    /// Devices may be bound.
    Configured,
    /// Start request is in progress.
    Starting,
    /// Queues are live.
    Running,
    /// Firmware is stopping DMA.
    Stopping,
    /// Devices can reclaim their queues.
    Quiesced,
    /// Resource table is private.
    Stopped,
    /// No configured devices, reclaim the table.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Loading => Handoff,
        Resetting => Reset,
        Configured => Configured,
        Starting => Configured,
        Running => Running,
        Stopping => Running,
        Quiesced => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
pub(super) fn status(code: i32) -> Result<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(Error::Device(Fault::TrustyStatus(code)))
    }
}
/// The complete Trusty resource table, including up to `N` IPC devices.
/// Transfer memory is allocated and pinned by the caller.
pub struct Controller<D, const N: usize> {
    table: D,
    pub(super) config: Config,
    state: State,
    id: Option<Id>,
    used: u32,
    devices: [Option<Info>; N],
    reset: usize,
    bound: [bool; N],
    ready: [bool; N],
}
impl<D: DmaBuffer, const N: usize> Controller<D, N> {
    /// Attach one aligned, coherent physical page without touching it.
    pub const fn new(table: D, config: Config) -> Self {
        Self {
            table,
            config,
            state: State::Attached,
            id: None,
            used: 0,
            devices: [None; N],
            reset: 0,
            bound: [false; N],
            ready: [false; N],
        }
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Actual IPC instances in the table, in discovery order.
    pub fn devices(&self) -> impl Iterator<Item = Info> + '_ {
        self.devices.iter().flatten().copied()
    }
    /// Recover the table after successful release or hardware reset.
    pub fn into_buffer(self) -> D {
        self.table
    }
    fn share(&mut self, t: &mut impl Trusty, h: &(impl Barrier + ?Sized)) -> Result<Id> {
        let time = self.config.timeouts;
        if [time.online, time.connect, time.space]
            .iter()
            .any(|b| b.poll.is_zero())
        {
            return Err(STATE);
        }
        if self.table.len() != PAGE as usize {
            return Err(BUFFER);
        }
        let segs = pages(&self.table).ok_or(BUFFER)?;
        self.table.zero(0, PAGE as usize);
        self.table.sync_for_device(0, PAGE as usize);
        t.share(h, &segs, Transfer::SHARED).map_err(bus)
    }
    fn loaded(&mut self, h: &(impl Barrier + ?Sized), count: i32) -> Result<()> {
        if count < 0 {
            return Err(Error::Device(Fault::TrustyStatus(count)));
        }
        let used = count.cast_unsigned();
        if used > PAGE {
            return Err(table::BAD);
        }
        h.fence(Fence::DmaRead);
        self.table.sync_for_cpu(0, used as usize);
        self.devices = table::parse(&DmaBytes(&self.table), used as usize)?;
        self.used = used;
        self.reset = 0;
        Ok(())
    }
    /// Get and validate the table, then reset each discovered IPC device.
    /// A cancelled load resumes at the same firmware call.
    /// linux: trusty_virtio_probe, trusty_virtio_reset.
    pub async fn load<H: Hal + ?Sized>(&mut self, t: &mut impl Trusty, h: &H) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            self.id = Some(self.share(t, h)?);
            enter(h, &mut self.state, State::Loading);
        }
        if self.state == State::Loading {
            let id = self.id.ok_or(STATE)?;
            let n = t
                .call(h, Request::memory(Service::GetDescriptor, id, PAGE))
                .await
                .map_err(bus)?;
            if let Err(e) = self.loaded(h, n) {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            enter(h, &mut self.state, State::Resetting);
        }
        if self.state != State::Resetting {
            return Err(STATE);
        }
        while let Some(Some(info)) = self.devices.get(self.reset) {
            let cmd = Request {
                service: Service::Reset,
                args: [info.notify, 0, 0],
            };
            let code = t.call(h, cmd).await.map_err(bus)?;
            if let Err(e) = status(code) {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            self.reset += 1;
        }
        enter(h, &mut self.state, State::Configured);
        Ok(())
    }
    pub(super) fn reserve(&mut self, info: Info, prior: Option<Id>) -> Result<Id> {
        if self.state != State::Configured {
            return Err(STATE);
        }
        let id = self.id.ok_or(STATE)?;
        let i = self.index(info)?;
        if self.ready[i]
            || prior.is_some_and(|other| other != id)
            || self.bound[i] != prior.is_some()
        {
            return Err(STATE);
        }
        self.bound[i] = true;
        Ok(id)
    }
    fn index(&self, info: Info) -> Result<usize> {
        self.devices
            .iter()
            .position(|v| *v == Some(info))
            .ok_or(STATE)
    }
    pub(super) fn publish(&mut self, info: Info, rx: Id, tx: Id) -> Result<()> {
        let i = self.index(info)?;
        info.publish(&mut self.table, rx, tx);
        self.ready[i] = true;
        Ok(())
    }
    /// Start after all desired instances have posted receive buffers.
    /// Devices not bound by the caller remain inactive.
    pub async fn start<H: Hal + ?Sized>(&mut self, t: &mut impl Trusty, h: &H) -> Result<()> {
        if !matches!(self.state, State::Configured | State::Starting)
            || self.bound != self.ready
            || !self.ready.contains(&true)
        {
            return Err(STATE);
        }
        let cmd = Request::memory(Service::Start, self.id.ok_or(STATE)?, self.used);
        enter(h, &mut self.state, State::Starting);
        h.fence(Fence::DmaWrite);
        let code = t.call(h, cmd).await.map_err(bus)?;
        if let Err(e) = status(code) {
            enter(h, &mut self.state, State::Configured);
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    pub(super) fn active(&self, id: Option<Id>) -> bool {
        self.state == State::Running && self.id == id
    }
    /// Stop the entire table before releasing the queues. Retry this method
    /// if a notification or stop call failed, preserving all live grants.
    pub async fn stop<H: Hal + ?Sized>(&mut self, t: &mut impl Trusty, h: &H) -> Result<()> {
        if !matches!(
            self.state,
            State::Configured | State::Running | State::Stopping
        ) {
            return Err(STATE);
        }
        let id = self.id.ok_or(STATE)?;
        if t.pending().is_some_and(|r| r.service != Service::Stop) {
            return Err(STATE);
        }
        if self.state == State::Running {
            self.used = PAGE;
        }
        let size = self.used;
        enter(h, &mut self.state, State::Stopping);
        let code = t
            .call(h, Request::memory(Service::Stop, id, size))
            .await
            .map_err(bus)?;
        status(code)?;
        h.fence(Fence::DmaRead);
        enter(h, &mut self.state, State::Quiesced);
        Ok(())
    }
    pub(super) fn removable(&self, id: Option<Id>, info: Info) -> Result<usize> {
        if self.state != State::Quiesced || self.id != id {
            return Err(STATE);
        }
        let i = self.index(info)?;
        if self.bound[i] { Ok(i) } else { Err(STATE) }
    }
    pub(super) fn unbind(&mut self, i: usize) {
        self.bound[i] = false;
        self.ready[i] = false;
    }
    /// Reclaim the descriptor page after the last device is released.
    pub fn release<H: Barrier + Diag + ?Sized>(
        &mut self,
        t: &mut impl Trusty,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Quiesced | State::Failed) || self.bound.contains(&true) {
            return Err(STATE);
        }
        t.reclaim(h, self.id.ok_or(STATE)?).map_err(bus)?;
        self.table.sync_for_cpu(0, PAGE as usize);
        self.id = None;
        self.devices = [None; N];
        self.used = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
