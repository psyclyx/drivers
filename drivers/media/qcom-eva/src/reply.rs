//! Firmware messages and what they change.
//!
//! linux: `cvp_hfi_process_msg_packet` in `hfi_response_handler.c`.
use crate::{
    Controller, Error, Fault, Id, Instance, Invalid, Operation, Phase, Reply, Result,
    boot::version,
    packet::{Message, id},
    session::{Pending, Stage},
};
use hw::{Barrier, Diag, DmaBuffer, Mmio};

/// What happened in a session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// An operation finished.
    Complete(Operation),
    /// A client packet was answered. Its buffers are free, also after an
    /// error.
    Reply(Reply),
    /// The session failed. The engine may still use its buffers until
    /// [`Operation::Abort`].
    Failed(Error),
}

impl<D: DmaBuffer, const N: usize> Instance<D, N> {
    fn broken(&mut self, fault: Fault) -> Event {
        self.phase = Phase::Failed;
        self.pending = None;
        self.error = Some(fault.into());
        Event::Failed(fault.into())
    }
    // Reply to a lifecycle command.
    fn done(&mut self, code: u32, error: u32) -> Option<Event> {
        let Some(pending) = self.pending.filter(|p| p.reply == code) else {
            // A late reply of an operation that an abort replaced.
            if self.phase == Phase::Failed || self.pending.is_some_and(|p| p.op == Operation::Abort)
            {
                return None;
            }
            return Some(self.broken(Fault::Unexpected(code)));
        };
        if error != 0 {
            let event = self.broken(Fault::Rejected(error));
            if code == id::MSG_SESSION_INIT_DONE {
                // The firmware has no such session.
                self.reset(Phase::Closed);
            }
            return Some(event);
        }
        let next = match code {
            id::MSG_SESSION_INIT_DONE => Some(Stage::Memory),
            id::MSG_RELEASE_BUFFERS => Some(Stage::End),
            _ => None,
        };
        if next.is_some() {
            self.pending = Some(Pending {
                reply: 0,
                unsent: next,
                ..pending
            });
            return None;
        }
        self.pending = None;
        match pending.op {
            Operation::Open | Operation::Stop => self.phase = Phase::Open,
            Operation::Start => self.phase = Phase::Started,
            Operation::Flush => {}
            Operation::Close | Operation::Abort => self.reset(Phase::Closed),
        }
        Some(Event::Complete(pending.op))
    }
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    // Send the second half of operations that got their first reply.
    fn continue_operations<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        for i in self.instances.iter_mut().flatten() {
            let Some((pending, stage)) = i.pending.and_then(|p| Some((p, p.unsent?))) else {
                continue;
            };
            let mut batch = self.transport.batch(b)?;
            match i.advance(&mut batch, stage) {
                Ok(reply) => {
                    batch.commit(&self.regs);
                    i.pending = Some(Pending {
                        reply,
                        unsent: None,
                        ..pending
                    });
                }
                // Tried again with the next look at the queue.
                Err(Error::Invalid(Invalid::Full)) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }
    pub(crate) fn next<B: Barrier + Diag + ?Sized>(
        &mut self,
        b: &B,
    ) -> Result<Option<(Id, Event)>> {
        loop {
            self.continue_operations(b)?;
            let Some(message) = self.transport.receive(b, &self.regs)? else {
                return Ok(None);
            };
            let session = match message {
                Message::SystemError(error) => return Err(Fault::System(error).into()),
                Message::Reply { reply, .. } if reply.error == id::ERR_HANG => {
                    // linux: hfi_process_session_cvp_msg stops the machine.
                    return Err(Fault::Hang.into());
                }
                Message::Version(text) => {
                    self.version = Some(version(text));
                    continue;
                }
                Message::Init { .. } | Message::Other => continue,
                Message::Done { session, .. }
                | Message::Reply { session, .. }
                | Message::SessionError { session, .. } => session,
            };
            // Messages of a session that is gone are dropped.
            // linux: cvp_get_inst_from_id
            let Some(i) =
                self.instances.iter_mut().flatten().find(|i| {
                    i.id.0 == session && !matches!(i.phase, Phase::Attached | Phase::Closed)
                })
            else {
                continue;
            };
            let event = match message {
                Message::Done { code, error, .. } => i.done(code, error),
                Message::Reply { reply, .. } => {
                    i.finish(reply.job);
                    Some(Event::Reply(reply))
                }
                Message::SessionError { error, .. } if i.phase != Phase::Failed => {
                    // An abort under way still gets its reply.
                    let abort = i.pending.filter(|p| p.op == Operation::Abort);
                    let event = i.broken(Fault::Session(error));
                    i.pending = abort;
                    Some(event)
                }
                _ => None,
            };
            if let Some(event) = event {
                return Ok(Some((Id(session), event)));
            }
        }
    }
}
