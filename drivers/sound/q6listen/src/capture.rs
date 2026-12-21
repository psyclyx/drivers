//! Look-ahead buffer submission, indexed completions and release.
use crate::{
    Block, Client, Controller, Error, Event, Fault, Result, Role, Session, Wait,
    error::{BUSY, MEMORY, OWNED, SPACE, STATE, TICKET, header, payload, request, transport},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, wait::Paced};
use ipc::Packet;
use q6::{
    Command as Wire,
    lsm::{Action, ReadDone, Request},
    memory::External,
};
/// Unique read identity within this controller's lifetime.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    index: usize,
    sequence: u64,
}
impl Ticket {
    /// Caller-supplied slot index.
    pub const fn index(self) -> usize {
        self.index
    }
}
/// Current state of a submitted read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    /// No terminal reply yet.
    Pending,
    /// Microphone audio ready for copying.
    Data(ReadDone),
    /// Remote status from the command or the transfer event.
    Rejected(u32),
    /// End-of-buffer acknowledged before this read completed.
    Aborted,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Loan {
    pub ticket: Ticket,
    pub session: Session,
    pub header: apr::Header,
    pub block: Block,
    pub external: External,
    pub read: Read,
}
/// Caller-provided storage for a pending or completed transfer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Slot(Option<Loan>);
impl Slot {
    /// Vacant slot.
    pub const fn new() -> Self {
        Self(None)
    }
    /// Whether the caller still holds a ticket for this slot.
    pub const fn busy(&self) -> bool {
        self.0.is_some()
    }
    pub(crate) fn token(&self) -> Option<u32> {
        self.0.map(|r| r.header.token)
    }
    pub(crate) fn window(&self) -> Option<usize> {
        self.0.map(|r| r.block.index)
    }
    pub(crate) fn session(&self) -> Option<Session> {
        self.0.map(|r| r.session)
    }
}
impl<D: DmaBuffer> Controller<'_, D> {
    fn loan(&self, ticket: Ticket) -> Result<Loan> {
        self.slots
            .get(ticket.index)
            .and_then(|s| s.0)
            .filter(|l| l.ticket == ticket)
            .ok_or(TICKET)
    }
    pub(crate) fn matching(&self, s: Session, token: u32) -> Option<Loan> {
        self.slots
            .iter()
            .filter_map(|r| r.0)
            .find(|l| l.read == Read::Pending && l.session == s && l.header.token == token)
    }
    pub(crate) fn retire(&mut self, s: Session) {
        for slot in &mut *self.slots {
            if let Some(l) = &mut slot.0
                && l.session == s
                && l.read == Read::Pending
            {
                l.read = Read::Aborted;
            }
        }
    }
    pub(crate) fn complete_read<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        mut l: Loan,
        result: core::result::Result<ReadDone, u32>,
    ) -> Result<Read> {
        l.read = match result {
            Ok(done) => {
                done.check(l.external).map_err(payload)?;
                h.fence(Fence::DmaRead);
                self.windows[l.block.index]
                    .data
                    .sync_for_cpu(l.block.offset as usize, l.block.bytes as usize);
                if done.status == 0 {
                    Read::Data(done)
                } else {
                    Read::Rejected(done.status)
                }
            }
            Err(code) => Read::Rejected(code),
        };
        self.slots[l.ticket.index].0 = Some(l);
        Ok(l.read)
    }
    /// Inspect a submitted ticket without releasing its memory.
    pub fn read(&self, ticket: Ticket) -> Result<Read> {
        Ok(self.loan(ticket)?.read)
    }
    /// Copy the valid subrange of a completed transfer. A short destination
    /// remains untouched and the ticket can be retried.
    pub fn copy(&self, ticket: Ticket, dst: &mut [u8]) -> Result<usize> {
        if self.state() != crate::State::Running {
            return Err(STATE);
        }
        let loan = self.loan(ticket)?;
        let done = match loan.read {
            Read::Data(done) => done,
            Read::Rejected(code) => return Err(Error::Device(Fault::Read(code))),
            Read::Pending => return Err(BUSY),
            Read::Aborted => return Err(STATE),
        };
        let n = done.bytes as usize;
        let dst = dst.get_mut(..n).ok_or(SPACE)?;
        self.windows[loan.block.index]
            .data
            .read_bytes((loan.block.offset + done.offset) as usize, dst);
        Ok(n)
    }
    /// Release a retired ticket, permitting reuse of its entire byte range.
    pub fn release(&mut self, ticket: Ticket) -> Result<()> {
        if self.state() != crate::State::Running {
            return Err(STATE);
        }
        if self.loan(ticket)?.read == Read::Pending {
            return Err(OWNED);
        }
        self.slots[ticket.index] = Slot::new();
        Ok(())
    }
    pub(crate) fn discard(&mut self, s: Session) -> Result<()> {
        for slot in &mut *self.slots {
            if slot.session() == Some(s) {
                if slot.0.is_some_and(|l| l.read == Read::Pending) {
                    return Err(OWNED);
                }
                *slot = Slot::new();
            }
        }
        Ok(())
    }
    fn prepare_read(&mut self, s: Session, block: Block) -> Result<(Loan, usize)> {
        self.available()?;
        let stream = self.stream(s);
        if !stream.active || !stream.buffering || !stream.lookahead() {
            return Err(STATE);
        }
        let ext = self.external(s, block, Role::LookAhead)?;
        if !block.offset.is_multiple_of(self.config.quantum)
            || !block.bytes.is_multiple_of(self.config.quantum)
        {
            return Err(MEMORY);
        }
        if self
            .slots
            .iter()
            .filter_map(|slot| slot.0)
            .any(|l| l.external.data.overlaps(ext.data))
        {
            return Err(OWNED);
        }
        let index = self
            .slots
            .iter()
            .position(|slot| !slot.busy())
            .ok_or(SPACE)?;
        let (sequence, token) = self.token(s, false)?;
        let cmd = Request {
            session: s,
            action: Action::Read(ext),
        }
        .encode(&mut self.scratch[apr::HEADER..])
        .map_err(request)?;
        let hdr = apr::Header::adsp(
            cmd.service as u8,
            cmd.source,
            cmd.destination,
            token,
            cmd.opcode,
        );
        let n = hdr.write(self.scratch, cmd.len).map_err(header)?;
        let ticket = Ticket { index, sequence };
        Ok((
            Loan {
                ticket,
                session: s,
                header: hdr,
                block,
                external: ext,
                read: Read::Pending,
            },
            n,
        ))
    }
}
impl<D: DmaBuffer, P: Packet + ?Sized, E: FnMut(Event<'_>)> Client<'_, '_, D, P, E> {
    /// Queue one independent look-ahead read after a detection. Returns
    /// `None` on transport backpressure. The offset and size must be
    /// multiples of [`crate::Config::quantum`]. Disjoint tickets can
    /// complete out of order. A basic success reply alone does not
    /// complete a transfer.
    pub fn try_read<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        block: Block,
    ) -> Result<Option<Ticket>> {
        let c = &mut *self.c;
        c.verify(h, self.port.generation())?;
        let (loan, size) = c.prepare_read(s, block)?;
        let data = &c.windows[block.index].data;
        data.sync_for_device(block.offset as usize, block.bytes as usize);
        h.fence(Fence::DmaWrite);
        let sent = self.port.try_send(&c.scratch[..size]);
        if matches!(sent, Ok(false)) {
            return Ok(None);
        }
        c.slots[loan.ticket.index].0 = Some(loan);
        c.next = loan.ticket.sequence.wrapping_add(1);
        if let Err(e) = sent {
            c.lost(h);
            return Err(transport(e));
        }
        Ok(Some(loan.ticket))
    }
    /// Wait for a particular transfer, driving all intervening events.
    pub async fn wait_read<H: Hal + ?Sized>(&mut self, h: &H, ticket: Ticket) -> Result<Read> {
        self.checked(h)?;
        self.c.available()?;
        let token = self.c.loan(ticket)?.header.token;
        let mut wait = Paced::start(h, Wait::Capture, self.c.config.timeouts.capture);
        loop {
            for _ in 0..self.c.config.batch {
                let r = self.c.read(ticket)?;
                if r != Read::Pending {
                    return wait.ready(Ok(r));
                }
                if self.step(h)? == crate::Step::Empty {
                    break;
                }
            }
            let r = self.c.read(ticket)?;
            if r != Read::Pending {
                return wait.ready(Ok(r));
            }
            wait.not_yet(token).await?;
        }
    }
    /// Release a completed ticket via the bound endpoint.
    pub fn release(&mut self, ticket: Ticket) -> Result<()> {
        if !self.c.accepts(self.port.generation()) {
            return Err(Error::Gone);
        }
        self.c.release(ticket)
    }
}

#[cfg(kani)]
fn pending(session: Session, sequence: u64) -> Loan {
    Loan {
        ticket: Ticket { index: 0, sequence },
        session,
        header: apr::Header::adsp(
            apr::service::LSM,
            session.port(),
            session.port(),
            session.token(sequence as u16, false),
            q6::lsm::opcode::READ,
        ),
        block: Block::prefix(0, 128),
        external: External {
            handle: q6::memory::Handle::new(q6::Service::Lsm, 1).unwrap(),
            data: q6::memory::Region {
                address: 0,
                bytes: 128,
            },
        },
        read: Read::Pending,
    }
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(10)]
fn sequence_wrap_skips_held_ticket() {
    let mut scratch = [0; 64];
    let mut slots = [Slot::new()];
    let mut c: Controller<'_> =
        Controller::new(crate::Config::LINUX, &mut [], &mut slots, &mut scratch).unwrap();
    let s = Session::new(3).unwrap();
    let seq: u64 = kani::any();
    let loan = pending(s, seq);
    c.slots[0] = Slot(Some(loan));
    c.next = seq.wrapping_add(65_536);
    let (generation, token) = c.token(s, false).unwrap();
    assert_eq!(generation, c.next.wrapping_add(1));
    assert_ne!(loan.header.token, token);
    assert!(c.release(loan.ticket).is_err());
    assert!(
        c.read(Ticket {
            index: 0,
            sequence: generation
        })
        .is_err()
    );
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(10)]
fn end_of_buffer_does_not_cancel_other_sessions() {
    let mut scratch = [0; 64];
    let mut slots = [Slot::new()];
    let mut c: Controller<'_> =
        Controller::new(crate::Config::LINUX, &mut [], &mut slots, &mut scratch).unwrap();
    let s = Session::new(3).unwrap();
    let owner = if kani::any() {
        s
    } else {
        Session::new(4).unwrap()
    };
    let mut loan = pending(owner, kani::any());
    if kani::any() {
        loan.read = Read::Rejected(5);
    }
    c.slots[0] = Slot(Some(loan));
    c.retire(s);
    let result = c.read(loan.ticket).unwrap();
    if s == owner && loan.read == Read::Pending {
        assert_eq!(result, Read::Aborted);
    } else {
        assert_eq!(result, loan.read);
    }
}
