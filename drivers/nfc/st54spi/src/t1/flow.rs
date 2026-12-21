//! Per-APDU transmit and receive windows, AOSP: iso7816_t1.c.
//!
//! Only an explicit R-block requesting the pending send sequence
//! can retransmit application bytes. Wrong checksums and timeouts
//! request the peer's current block without replaying the APDU.
use super::{
    Session,
    bus::{Bus, retryable},
};
use crate::{Error, Fault, Invalid, Result, pins::Connection};
use hw::{Diag, Sleep};
use iso7816::{
    MAX_RESPONSE,
    t1::{Acknowledge, Block, Control, Function},
};
use spi::Spi;
#[derive(Clone, Copy, PartialEq, Eq)]
enum Next {
    Send,
    Receive(Acknowledge),
    Ifs(u8),
    Wtx(u8),
    Abort,
    Complete,
}
pub(super) fn end(start: usize, total: usize, limit: u8) -> usize {
    start.saturating_add(usize::from(limit)).min(total)
}
struct Flow<'a> {
    command: &'a [u8],
    dst: &'a mut [u8],
    end: usize,
    attempts: u8,
    extensions: u16,
}
impl Flow<'_> {
    async fn send<S: Spi + ?Sized, P: Connection<S>, H: Sleep + Diag + ?Sized>(
        &self,
        session: &Session,
        bus: &mut Bus<'_, S, P>,
        h: &H,
        next: Next,
    ) -> Result<()> {
        let value;
        let (control, bytes) = match next {
            Next::Send => (
                Control::Information {
                    sequence: session.tx,
                    more: self.end < self.command.len(),
                },
                &self.command[session.progress.sent..self.end],
            ),
            Next::Receive(status) => (
                Control::Receive {
                    next: session.rx,
                    status,
                },
                &[][..],
            ),
            Next::Ifs(n) | Next::Wtx(n) => {
                value = [n];
                let function = if matches!(next, Next::Ifs(_)) {
                    Function::Ifs
                } else {
                    Function::Wtx
                };
                (
                    Control::Supervisory {
                        function,
                        response: true,
                    },
                    &value[..],
                )
            }
            Next::Abort => (
                Control::Supervisory {
                    function: Function::Abort,
                    response: true,
                },
                &[][..],
            ),
            Next::Complete => return Err(Fault::Sequence.into()),
        };
        bus.send(h, control, bytes).await
    }
    fn retry(&mut self, error: Error) -> Result<()> {
        if self.attempts <= 1 {
            return Err(error);
        }
        self.attempts -= 1;
        Ok(())
    }
    fn advance(&mut self, session: &Session) {
        self.attempts = session.cfg.retries.attempts;
        self.extensions = session.cfg.retries.extensions;
    }
    fn retry_receive(&mut self, error: Error) -> Result<Next> {
        self.retry(error)?;
        let status = if matches!(error, Error::Timeout { .. }) {
            Acknowledge::Ready
        } else {
            Acknowledge::Checksum
        };
        Ok(Next::Receive(status))
    }
    fn acknowledge(
        &mut self,
        session: &mut Session,
        next: bool,
        status: Acknowledge,
    ) -> Result<Next> {
        let pending = session.progress.sent != self.end;
        match status {
            Acknowledge::Ready if pending && next != session.tx => {
                session.progress.sent = self.end;
                session.tx = next;
                self.advance(session);
                if self.end == self.command.len() {
                    return Ok(Next::Receive(Acknowledge::Ready));
                }
                self.end = end(self.end, self.command.len(), session.ifsc);
                Ok(Next::Send)
            }
            Acknowledge::Ready | Acknowledge::Checksum if pending && next == session.tx => {
                self.retry(Fault::Sequence.into())?;
                Ok(Next::Send)
            }
            Acknowledge::Ready | Acknowledge::Checksum if !pending => {
                self.retry(Fault::Sequence.into())?;
                Ok(Next::Receive(Acknowledge::Ready))
            }
            _ => Err(Fault::Sequence.into()),
        }
    }
    fn receive(
        &mut self,
        session: &mut Session,
        sequence: bool,
        more: bool,
        info: &[u8],
    ) -> Result<Next> {
        if self.end != self.command.len() || info.len() > usize::from(session.cfg.ifsd) {
            return Err(Fault::Sequence.into());
        }
        if session.rx != sequence {
            self.retry(Fault::Sequence.into())?;
            return Ok(Next::Receive(Acknowledge::Ready));
        }
        if session.progress.sent != self.end {
            session.progress.sent = self.end;
            session.tx = !session.tx;
        }
        let start = session.progress.received;
        let count = start + info.len();
        if count > MAX_RESPONSE {
            return Err(Fault::Frame(iso7816::Error::Length).into());
        }
        if let Some(write) = self.dst.get_mut(start..count) {
            write.copy_from_slice(info);
        }
        session.progress.received = count;
        session.rx = !session.rx;
        self.advance(session);
        if more {
            Ok(Next::Receive(Acknowledge::Ready))
        } else if count < 2 {
            Err(Fault::Frame(iso7816::Error::Short).into())
        } else if count > self.dst.len() {
            Err(Invalid::Response(count).into())
        } else {
            Ok(Next::Complete)
        }
    }
    fn process(&mut self, session: &mut Session, frame: Block<'_>) -> Result<Next> {
        match frame.control {
            Control::Information { sequence, more } => {
                self.receive(session, sequence, more, frame.info)
            }
            Control::Receive { next, status } => self.acknowledge(session, next, status),
            Control::Supervisory {
                response: false,
                function: Function::Wtx,
            } => {
                if self.extensions == 0 {
                    return Err(Fault::Extensions.into());
                }
                self.extensions -= 1;
                Ok(Next::Wtx(frame.info[0].min(session.cfg.retries.multiplier)))
            }
            Control::Supervisory {
                response: false,
                function: Function::Ifs,
            } => {
                self.retry(Fault::Sequence.into())?;
                session.ifsc = frame.info[0];
                Ok(Next::Ifs(session.ifsc))
            }
            Control::Supervisory {
                response: false,
                function: Function::Abort,
            } => Ok(Next::Abort),
            Control::Supervisory { .. } => Err(Fault::Sequence.into()),
        }
    }
}
impl Session {
    pub(super) async fn exchange<S: Spi + ?Sized, P: Connection<S>, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Bus<'_, S, P>,
        h: &H,
        command: &[u8],
        dst: &mut [u8],
    ) -> Result<()> {
        let mut flow = Flow {
            command,
            dst,
            end: end(0, command.len(), self.ifsc),
            attempts: self.cfg.retries.attempts,
            extensions: self.cfg.retries.extensions,
        };
        let mut next = Next::Send;
        while next != Next::Complete {
            flow.send(self, io, h, next).await?;
            let scale = match next {
                Next::Wtx(value) => value,
                Next::Abort => return Err(Fault::Aborted.into()),
                _ => 1,
            };
            next = match io.receive(h, scale).await {
                Ok(Block {
                    control:
                        Control::Receive {
                            status: Acknowledge::Resync,
                            ..
                        },
                    ..
                }) => {
                    // AOSP parse_rblock requests S(RESYNCH). Report
                    // the ambiguous result and leave replay to the host.
                    self.initialize(io, h, false).await?;
                    return Err(Fault::Resynchronized.into());
                }
                Ok(frame) => flow.process(self, frame)?,
                Err(e) if retryable(e) => flow.retry_receive(e)?,
                Err(e) => return Err(e),
            };
        }
        Ok(())
    }
}
#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn window() {
        let start: usize = kani::any();
        let total: usize = kani::any();
        let limit: u8 = kani::any();
        kani::assume(start < total && limit != 0);
        let after = end(start, total, limit);
        assert!(start < after && after <= total);
        assert!(after - start <= usize::from(limit));
        assert!(after == total || after - start == usize::from(limit));
    }
    #[kani::proof]
    fn retries() {
        let attempts: u8 = kani::any();
        let mut flow = Flow {
            command: &[],
            dst: &mut [],
            end: 0,
            attempts,
            extensions: 0,
        };
        let ok = flow.retry(Fault::Sequence.into()).is_ok();
        assert_eq!(ok, attempts > 1);
        if ok {
            assert_eq!(flow.attempts + 1, attempts);
            assert!(flow.attempts > 0);
        } else {
            assert_eq!(flow.attempts, attempts);
        }
    }
}
