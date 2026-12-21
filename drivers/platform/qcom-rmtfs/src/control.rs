//! VM grants and volume ownership.
mod service;
use crate::{
    Buffer, Config, Job, Resolution, Result, Slot, State, Window,
    error::{CONFIG, PACKET, STATE},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, lifecycle::enter};
use qmi::{
    Header,
    rmtfs::{Direction, MAX_REQUEST, Response},
};
use qrtr::Address;
use scm::Scm;

#[derive(Clone, Copy)]
struct Transfer {
    caller: u32,
    direction: Direction,
    force: bool,
    vectors: usize,
    index: usize,
    left: u32,
    offset: usize,
    sector: u32,
    failure: u8,
}

/// One authenticated peer with a fixed physical window. Keep the
/// controller, buffers and storage alive until shutdown is confirmed.
pub struct Controller<'a, 'names, D, S> {
    state: State,
    boot: ipc::Binding,
    retired: bool,
    cfg: Config,
    memory: Buffer<D, S>,
    slots: &'a mut [Slot<'names>],
    packet: &'a mut [u8],
    len: usize,
    header: Option<Header>,
    reply: Option<Response>,
    replay: bool,
    transfer: Option<Transfer>,
    job: Option<Job>,
    next: u64,
    indications: qmi::Transactions,
}

impl<'a, 'names, D: DmaBuffer, S: DmaBuffer> Controller<'a, 'names, D, S> {
    /// Bind one buffer and unique volume identifiers. `packet` is
    /// retained for vector scheduling and exact duplicate detection.
    pub fn new(
        memory: Buffer<D, S>,
        slots: &'a mut [Slot<'names>],
        packet: &'a mut [u8],
        cfg: Config,
    ) -> Result<Self> {
        if slots.is_empty() || slots.len() > u32::MAX as usize || cfg.reply.poll.is_zero() {
            return Err(CONFIG);
        }
        if packet.len() < MAX_REQUEST {
            return Err(PACKET);
        }
        for (i, r) in slots.iter().enumerate() {
            if !r.valid() || slots[..i].iter().any(|s| s.name == r.name) {
                return Err(CONFIG);
            }
        }
        Ok(Self {
            state: State::Attached,
            boot: ipc::Binding::new(),
            retired: false,
            cfg,
            memory,
            slots,
            packet,
            len: 0,
            header: None,
            reply: None,
            replay: false,
            transfer: None,
            job: None,
            next: 0,
            indications: qmi::Transactions::new(),
        })
    }
    /// Current state. A suspended monitor call leaves the state at
    /// [`State::Sharing`] or [`State::Returning`] until resolved.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Authorized peer and transfer limits.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Exposed shared window.
    pub const fn window(&self) -> Window {
        self.memory.window
    }
    /// Current status of one configured slot.
    pub fn slot(&self, caller: u32) -> Option<&Slot<'_>> {
        self.slots.get(caller as usize)
    }
    /// Operation awaiting a confirmed backend outcome.
    pub const fn pending(&self) -> Option<Job> {
        self.job
    }
    /// Return host-owned memory. Active and unresolved grants retain
    /// the whole controller on failure.
    #[allow(
        clippy::result_large_err,
        reason = "Preserve ownership of backing memory on failure without allocation"
    )]
    pub fn into_buffer(self) -> core::result::Result<Buffer<D, S>, Self> {
        if matches!(self.state, State::Attached | State::Stopped) {
            Ok(self.memory)
        } else {
            Err(self)
        }
    }

    /// Initialize the payload before granting the configured VM set.
    /// Register the QRTR service after this operation succeeds.
    pub async fn start(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.memory.clear(h);
        enter(h, &mut self.state, State::Sharing);
        self.memory.assign(s, h, true).await?;
        self.resolve(h, Resolution::Applied)
    }
    /// Resolve an interrupted or ambiguous assignment from a trusted
    /// platform observation. Partial or unknown outcomes stay quarantined.
    pub fn resolve(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        outcome: Resolution,
    ) -> Result<()> {
        let next =
            match (self.state, outcome) {
                (State::Sharing, Resolution::Applied)
                | (State::Returning, Resolution::Unchanged) => State::Ready,
                (State::Sharing, Resolution::Unchanged)
                | (State::Returning, Resolution::Applied) => State::Stopped,
                _ => return Err(STATE),
            };
        h.fence(Fence::Full);
        if next == State::Stopped {
            self.boot.reset();
            self.retired = false;
            self.memory.clear(h);
        }
        enter(h, &mut self.state, next);
        Ok(())
    }

    fn forget(&mut self) {
        self.header = None;
        self.packet[..self.len].fill(0);
        self.len = 0;
        self.reply = None;
        self.replay = false;
    }
    /// Retire the current session after the platform has isolated the
    /// remote. Complete outstanding storage work first. The grant remains
    /// in place for restart or an immediate [`Self::stop`].
    pub fn disconnect(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Reply) {
            return Err(STATE);
        }
        self.forget();
        self.boot.reset();
        self.retired = false;
        self.memory.clear(h);
        for s in self.slots.iter_mut() {
            s.close();
        }
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Rebind after authenticating a new remote endpoint. No work,
    /// cached transactions or open caller IDs may remain. After link
    /// loss, first clear even an unused grant with [Self::disconnect].
    pub fn rebind(&mut self, peer: Address) -> Result<()> {
        if self.state != State::Ready
            || self.retired
            || self.header.is_some()
            || self.slots.iter().any(Slot::opened)
        {
            return Err(STATE);
        }
        self.boot.reset();
        self.cfg.peer = peer;
        Ok(())
    }
    /// Stop after all volumes are closed and remote access has been
    /// quiesced. Restore exclusive HLOS ownership before reuse.
    pub async fn stop(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if self.state != State::Ready || self.slots.iter().any(Slot::opened) {
            return Err(STATE);
        }
        self.forget();
        enter(h, &mut self.state, State::Returning);
        self.memory.assign(s, h, false).await?;
        self.resolve(h, Resolution::Applied)
    }
}
