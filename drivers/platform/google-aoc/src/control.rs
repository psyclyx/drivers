//! Serialized command service. Linux aoc_control_dev.c
//! read_attribute, write_attribute, aoc_control_map_handler,
//! aoc_control_prepare and aoc_control_complete.
//!
//! Bind one [Client] per firmware generation. Keep it and all allocation
//! storage exclusively owned until every grant is released or AoC reset
//! and all DMA users are quiescent. Use the same controller for the full
//! binding. A replacement controller starts a new generation namespace.
//! Never submit raw control packets concurrently or allocate independently
//! inside managed pools.
//!
//! Start one operation, then call [Client::step] or [Client::finish] on
//! the corresponding port. A timeout or cancelled future preserves the
//! operation. Reopen the port and finish it, or cancel only if unsent.
//! A mail notification can fail *after* publication. On [Phase::Uncertain]
//! keep grants pinned, reset the peer and bind a new client after reboot.
mod alloc;
use crate::{
    Controller, Error, Fault, Invalid, Kind, Port, Result, Service, Unsupported, Wait,
    directory::PREFIX,
    heap::{Layout, PAGE},
};
pub use alloc::{Allocation, Slot};
use aoc_command::{
    Header,
    control::{MAX, Query, Reply, Request, Source, Transition},
};
use hw::{Barrier, Bound, BusAddr, DmaBuffer, Fence, Hal, Mmio, time::ms, wait};
use ipc::Packet;

/// Exact firmware service name.
pub const NAME: &[u8] = b"control";
const STATE: Error = Error::Invalid(Invalid::State);
const CONTROL: Error = Error::Device(Fault::Control);
const LENGTH: Error = Error::Invalid(Invalid::Length);

/// Timings and allocator geometry.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Config {
    /// Queue room.
    pub send: Bound,
    /// Matching reply.
    pub reply: Bound,
    /// Reservation granule relative to each heap base.
    pub alignment: u32,
}
impl Config {
    /// Linux STAT_READ_TIMEOUT and aoc_create_dma_buf_heap alignment.
    pub const LINUX: Self = Self {
        send: Bound::new(ms(1000), ms(1)),
        reply: Bound::new(ms(1000), ms(1)),
        alignment: 16 << 10,
    };
}
/// One outstanding operation at most.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Phase {
    /// Ready to begin.
    Idle,
    /// Not published. Cancellation is safe.
    Queued,
    /// Published. Never retransmit.
    Waiting,
    /// Lost transport or malformed reply. Quiesce and reset first.
    Uncertain,
}
/// Completion of a single control transaction.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Completion {
    /// One-way transition or source selection published to the queue.
    Sent,
    /// Firmware has accepted the grant.
    Mapped(Allocation),
    /// Release acknowledged and the grant cleared.
    Released(Allocation),
    /// Metadata or statistics read.
    Read(Reply),
}
#[derive(Debug, Copy, Clone)]
enum Operation {
    Grant {
        slot: usize,
        allocation: Allocation,
        mapped: bool,
    },
    Transition(Transition),
    Select(Source),
    Read(Query),
}
impl Operation {
    fn request(self) -> Request {
        match self {
            Self::Grant {
                allocation, mapped, ..
            } => Request::Map {
                region: allocation.region(),
                mapped,
            },
            Self::Transition(t) => Request::Transition(t),
            Self::Read(q) => Request::Query(q),
            Self::Select(s) => Request::Select(s),
        }
    }
}
/// Control service binding and allocation table. Outside of transitions,
/// the two AP power bits describe the last published notifications.
pub struct Client<'a> {
    service: Service,
    memory: (BusAddr, usize),
    generation: u64,
    heaps: Option<Layout>,
    cfg: Config,
    slots: &'a mut [Slot],
    handle: u32,
    command: u8,
    one_way: u8,
    phase: Phase,
    pending: Option<Operation>,
    sleeping: bool,
    sicd: bool,
}
impl<'a> Client<'a> {
    /// Bind the control queue once for this directory. Supply an empty
    /// slice for power and query traffic only. A handoff requires an
    /// idle queue and no outstanding host grants.
    pub fn new<M: Mmio, B: DmaBuffer>(
        c: &mut Controller<M, B>,
        slots: &'a mut [Slot],
        cfg: Config,
    ) -> Result<Self> {
        if !cfg.send.is_paced() || !cfg.reply.is_paced() {
            return Err(Error::Invalid(Invalid::Timing));
        }
        if cfg.alignment < PAGE || !cfg.alignment.is_power_of_two() {
            return Err(Error::Invalid(Invalid::Memory));
        }
        let service = c.find(NAME)?;
        if service.kind != Kind::Queue || service.up.is_none() || service.down.is_none() {
            return Err(Error::Unsupported(Unsupported::Protocol));
        }
        let memory = c.claim_control(service)?;
        slots.fill(Slot::EMPTY);
        Ok(Self {
            service,
            memory,
            generation: c.generation(),
            heaps: c.heaps(),
            cfg,
            slots,
            handle: 0,
            command: 0,
            one_way: 0,
            phase: Phase::Idle,
            pending: None,
            sleeping: false,
            sicd: false,
        })
    }
    /// Endpoint used by [Controller::open].
    pub const fn service(&self) -> &Service {
        &self.service
    }
    /// Bound controller generation.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    /// Current transaction phase.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Last published deep sleep state. Recheck the generation before
    /// using cached state on resume.
    pub const fn sleeping(&self) -> bool {
        self.sleeping
    }
    /// Last published system idle clock-down state.
    pub const fn sicd(&self) -> bool {
        self.sicd
    }
    /// Verify a cached binding on the original controller.
    pub fn verify<M: Mmio, B: DmaBuffer>(&self, c: &Controller<M, B>) -> Result<()> {
        if self.phase == Phase::Uncertain
            || c.generation() != self.generation
            || c.heaps() != self.heaps
            || c.service(self.service.index)? != self.service
        {
            return Err(Error::Gone);
        }
        Ok(())
    }
    fn operation(&self) -> Option<Operation> {
        self.pending
    }
    fn idle(&self) -> Result<()> {
        if self.phase == Phase::Idle {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn queue(&mut self, op: Operation) -> Result<()> {
        self.idle()?;
        let req = op.request();
        let bytes = PREFIX + req.layout().1;
        if self
            .service
            .down
            .is_none_or(|r| (r.size() as usize) < bytes)
            || (req.waits() && self.service.up.is_none_or(|r| (r.size() as usize) < bytes))
        {
            return Err(LENGTH);
        }
        self.phase = Phase::Queued;
        self.pending = Some(op);
        Ok(())
    }
    /// Start a no-ack application processor power notification. This
    /// endpoint is separate from the USF channel suspend command.
    pub fn begin_transition(&mut self, t: Transition) -> Result<()> {
        self.queue(Operation::Transition(t))
    }
    /// Select the under-display fingerprint clock. The Linux API waits
    /// for publication only. Use the frequency query for a measurement.
    pub fn begin_select(&mut self, source: Source) -> Result<()> {
        self.queue(Operation::Select(source))
    }
    /// Begin a version, statistics or sensor frequency query.
    pub fn begin_query(&mut self, query: Query) -> Result<()> {
        self.queue(Operation::Read(query))
    }
    fn clear(&mut self) {
        self.phase = Phase::Idle;
        self.pending = None;
    }
    /// Withdraw a request that has not been placed in shared memory.
    pub fn cancel_unsent(&mut self) -> Result<()> {
        if self.phase != Phase::Queued {
            return Err(STATE);
        }
        self.clear();
        Ok(())
    }
    /// Make one nonblocking attempt. Returns None on backpressure,
    /// publication with a pending reply, or a stale reply.
    pub fn step<B: DmaBuffer, M: Mmio, H: Barrier + ?Sized>(
        &mut self,
        p: &mut Port<'_, B, M, H>,
    ) -> Result<Option<Completion>> {
        if p.generation != self.generation || (p.mem.bus_addr(), p.mem.len()) != self.memory {
            return Err(Error::Gone);
        }
        if p.service != self.service {
            return Err(Error::Invalid(Invalid::Channel));
        }
        let op = self.pending.ok_or(STATE)?;
        match self.phase {
            Phase::Queued => self.send(p, op),
            Phase::Waiting => self.receive(p, op),
            _ => Err(STATE),
        }
    }
    fn send<B: DmaBuffer, M: Mmio, H: Barrier + ?Sized>(
        &mut self,
        p: &mut Port<'_, B, M, H>,
        op: Operation,
    ) -> Result<Option<Completion>> {
        let req = op.request();
        let transition = matches!(op, Operation::Transition(_));
        let counter = if transition {
            self.one_way
        } else {
            self.command
        };
        let mut bytes = [0; MAX];
        let n = req.encode(counter, &mut bytes).map_err(|_| CONTROL)?;
        if p.output()?.pending() == p.service.down.ok_or(STATE)?.slots() {
            return Ok(None);
        }
        p.discard(0)?;
        if let Operation::Grant {
            allocation,
            mapped: true,
            ..
        } = op
        {
            scrub(p, allocation);
        }
        self.phase = Phase::Uncertain;
        if !p.try_send(&bytes[..n])? {
            self.phase = Phase::Queued;
            return Ok(None);
        }
        // Drain the posted doorbell before a no-ack sleep can complete.
        p.mailbox.outgoing().map_err(crate::error::bus)?;
        if req.waits() {
            self.phase = Phase::Waiting;
            return Ok(None);
        }
        if let Operation::Transition(t) = op {
            match t {
                Transition::Sleep => self.sleeping = true,
                Transition::Wake => self.sleeping = false,
                Transition::EnterSicd => self.sicd = true,
                Transition::ExitSicd => self.sicd = false,
            }
            self.one_way = self.one_way.wrapping_add(1);
        } else {
            self.command = self.command.wrapping_add(1);
        }
        self.clear();
        Ok(Some(Completion::Sent))
    }
    fn receive<B: DmaBuffer, M: Mmio, H: Barrier + ?Sized>(
        &mut self,
        p: &mut Port<'_, B, M, H>,
        op: Operation,
    ) -> Result<Option<Completion>> {
        self.phase = Phase::Uncertain;
        let mut bytes = [0; MAX];
        let Some(n) = p.try_recv(&mut bytes)? else {
            self.phase = Phase::Waiting;
            return Ok(None);
        };
        // The ring may have been full, in which case dequeue signaled space.
        p.mailbox.outgoing().map_err(crate::error::bus)?;
        let wire = &bytes[..n];
        let req = op.request();
        let h = Header::parse(wire).map_err(|_| CONTROL)?;
        if h.counter != self.command || h.id != req.layout().0 {
            self.phase = Phase::Waiting;
            return Ok(None);
        }
        let reply = req.reply(self.command, wire).map_err(|_| CONTROL)?;
        let result = match (op, reply) {
            (_, Reply::Rejected(code)) => Err(Error::Device(Fault::Refused(code))),
            (
                Operation::Grant {
                    slot,
                    allocation,
                    mapped: true,
                },
                Reply::Ack,
            ) => {
                self.slots[slot] = Slot(Some(allocation));
                Ok(Completion::Mapped(allocation))
            }
            (
                Operation::Grant {
                    slot,
                    allocation,
                    mapped: false,
                },
                Reply::Ack,
            ) => {
                scrub(p, allocation);
                self.slots[slot] = Slot::EMPTY;
                Ok(Completion::Released(allocation))
            }
            (Operation::Read(_), answer) => Ok(Completion::Read(answer)),
            _ => return Err(CONTROL),
        };
        self.command = self.command.wrapping_add(1);
        self.clear();
        result.map(Some)
    }
    /// Wait for the pending operation under separate send and reply
    /// deadlines. Subsequent calls may extend the wait, never retransmit.
    pub async fn finish<B: DmaBuffer, M: Mmio, H: Hal + ?Sized>(
        &mut self,
        p: &mut Port<'_, B, M, H>,
    ) -> Result<Completion> {
        let h = p.h;
        if self.phase == Phase::Queued {
            let sent = wait::until(h, Wait::ControlSend, self.cfg.send, || match self.step(p) {
                Ok(None) if self.phase == Phase::Queued => None,
                other => Some(other),
            })
            .await??;
            if let Some(done) = sent {
                return Ok(done);
            }
        }
        wait::until(h, Wait::ControlReply, self.cfg.reply, || {
            self.step(p).transpose()
        })
        .await?
    }
}
fn scrub<B: DmaBuffer, M, H: Barrier + ?Sized>(p: &mut Port<'_, B, M, H>, a: Allocation) {
    let offset = a.offset();
    let len = a.buffer().len as usize;
    p.mem.sync_for_cpu(offset, len);
    p.h.fence(Fence::DmaRead);
    p.mem.zero(offset, len);
    p.mem.sync_for_device(offset, len);
    p.h.fence(Fence::DmaWrite);
}
