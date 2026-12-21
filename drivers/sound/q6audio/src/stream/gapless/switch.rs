//! Correlate the outgoing EOS and zero-length marker independently.
use super::Gapless;
use crate::{
    Client, Completion, Controller, Controls, Error, Fault, Invalid, Notice, Payload, Result,
    StreamState, Ticket,
    error::{BUSY, PEER, STATE, payload, request, status},
};
use apr::Kind;
use core::time::Duration;
use hw::{Barrier, Clock, Diag, DmaBuffer, Instant, Sleep, time::ms, wait::delay};
use ipc::Packet;
use q6::{
    Direction, Reply,
    asm::{self, Control, Operation, Start, gapless::Marker},
};

/// Progress of the current partial drain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transition {
    /// No active handoff. Retry if EOS was blocked.
    Idle,
    /// EOS published. Retry the zero-length marker only.
    Marker,
    /// Both requests published. Wait for the marker to return.
    Waiting,
    /// The outgoing marker returned. The new decoder can be promoted.
    Ready,
    /// Playback has switched. Await the old decoder's rendered event.
    Retiring,
    /// Playback has switched and rendering completed. Close the old decoder.
    Retired,
    /// Explicit DSP failure. Abort by closing both streams.
    Failed,
}
/// Handback of a single write, marker, or decoder drain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GaplessEvent {
    /// Ordinary playback period.
    Buffer(Completion),
    /// The DSP returned the outgoing zero-byte buffer.
    Marker,
    /// The outgoing decoder finished rendering.
    Rendered,
}

#[derive(Clone, Copy)]
pub(super) struct Switch {
    pub(super) old: usize,
    eos: Ticket,
    marker: Option<Ticket>,
    returned: Option<Instant>,
    rendered: bool,
    pub(super) failed: bool,
}
impl Switch {
    const fn state(&self, active: usize) -> Transition {
        if self.failed {
            Transition::Failed
        } else if self.old != active {
            if self.rendered {
                Transition::Retired
            } else {
                Transition::Retiring
            }
        } else if self.returned.is_some() {
            Transition::Ready
        } else if self.marker.is_some() {
            Transition::Waiting
        } else {
            Transition::Marker
        }
    }
    fn pending(&self, token: u32) -> Option<Ticket> {
        if !self.rendered && self.eos.header.token == token {
            Some(self.eos)
        } else {
            self.marker
                .filter(|m| self.returned.is_none() && m.header.token == token)
        }
    }
    fn accepted(
        &mut self,
        notice: Notice,
        ticket: Ticket,
        marker: Marker,
        now: Instant,
    ) -> Result<GaplessEvent> {
        const MISMATCH: Error = Error::Device(Fault::Mismatch);
        if notice.generation != ticket.generation {
            return Err(PEER);
        }
        let r = notice.header;
        let q = ticket.header;
        if r.source != q.destination || r.destination != q.source || r.token != q.token {
            return Err(MISMATCH);
        }
        let event = matches!(r.kind, Kind::Event | Kind::Response)
            && ticket.reply == Reply::Event(r.opcode);
        let code = match notice.payload {
            Payload::Rejected(op, code)
                if r.kind == Kind::Response
                    && r.opcode == apr::BASIC_RSP_RESULT
                    && op == q.opcode
                    && code != 0 =>
            {
                code
            }
            Payload::Stream(asm::Event::Rendered) if event && q.opcode == asm::ASM_DATA_CMD_EOS => {
                self.rendered = true;
                return Ok(GaplessEvent::Rendered);
            }
            Payload::Stream(asm::Event::Done(done))
                if event && q.opcode == asm::ASM_DATA_CMD_WRITE_V2 =>
            {
                marker.status(done).map_err(payload)?
            }
            _ => return Err(MISMATCH),
        };
        if code != 0 {
            self.failed = true;
            return Err(status(code));
        }
        self.returned = Some(now);
        Ok(GaplessEvent::Marker)
    }
}

impl<D: DmaBuffer, const N: usize> Gapless<D, N> {
    /// Current partial-drain progress.
    pub const fn transition(&self) -> Transition {
        match &self.switch {
            Some(s) => s.state(self.index),
            None => Transition::Idle,
        }
    }
    fn marker(&self, index: usize) -> Result<Marker> {
        Ok(Marker {
            stream: self.slots[index].session.id(),
            handle: self.handle().ok_or(STATE)?,
            address: self.periods.mapping.region().address,
        })
    }
    /// Submit the old stream's legacy EOS and zero-length WRITE_V2, in
    /// that order. No waiting or polling. Retry [`Transition::Idle`] and
    /// [`Transition::Marker`] after transport progress. All outgoing periods
    /// must first be returned. The caller owns the overall drain deadline.
    pub fn try_advance<P: Packet + ?Sized, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<Transition> {
        if self.closing || self.occupied() != 0 || c.channel().pending().is_some() {
            return Err(BUSY);
        }
        self.periods.mapping.checked(c)?;
        let marker = self.marker(self.index)?;
        if self.switch.is_none() {
            if self.session().state() != StreamState::Running
                || self.alternate().state() != StreamState::Ready
            {
                return Err(STATE);
            }
            match c.validate(&marker) {
                Ok(_) => {}
                Err(Error::Invalid(Invalid::Full)) => return Ok(Transition::Idle),
                Err(e) => return Err(e),
            }
            let cmd = Control {
                stream: marker.stream,
                op: Operation::EndLegacy,
            };
            let Some(eos) = c.try_data(h, &cmd)? else {
                return Ok(Transition::Idle);
            };
            self.switch = Some(Switch {
                old: self.index,
                eos,
                marker: None,
                returned: None,
                rendered: false,
                failed: false,
            });
        }
        if let Some(s) = &mut self.switch
            && s.state(self.index) == Transition::Marker
        {
            s.marker = c.try_data(h, &marker)?;
        }
        Ok(self.transition())
    }

    /// Return a DMA period or advance the partial drain. The marker and
    /// rendered event can arrive in either order. Unrelated notices or
    /// duplicate completions return None. A malformed response leaves the
    /// reservation intact. Explicit DSP failures require close or reset.
    pub fn complete<H: Barrier + Clock + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &Controller<'_>,
        notice: Notice,
    ) -> Result<Option<GaplessEvent>> {
        if self.closing {
            return Err(BUSY);
        }
        if let Some(s) = self.switch
            && notice.stream() == Some(self.slots[s.old].session.id())
        {
            self.slots[s.old].session.current(c)?;
            if s.failed {
                return Ok(None);
            }
            let Some(ticket) = s.pending(notice.header.token) else {
                return Ok(None);
            };
            let marker = self.marker(s.old)?;
            let state = self.switch.as_mut().ok_or(STATE)?;
            let event = state.accepted(notice, ticket, marker, h.now())?;
            if event == GaplessEvent::Rendered {
                self.slots[s.old].session.rendered(h);
            }
            return Ok(Some(event));
        }
        self.periods
            .complete(
                h,
                c,
                &self.slots[self.index].session,
                Direction::Playback,
                notice,
            )
            .map(|v| v.map(GaplessEvent::Buffer))
    }

    /// Wait out any remaining output hold starting at marker handback,
    /// then run the alternate decoder immediately. Use None for the Linux
    /// partial-drain delay or provide a platform-specific duration. A
    /// cancelled hold or rejected RUN can resume from the same timestamp.
    pub async fn promote<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        hold: Option<Duration>,
    ) -> Result<()> {
        if self.closing || self.transition() != Transition::Ready {
            return Err(STATE);
        }
        self.session().check(c)?;
        let from = self.switch.and_then(|s| s.returned).ok_or(STATE)?;
        let linux = self
            .track()
            .ok_or(STATE)?
            .decoder
            .delay_ms()
            .map_err(request)?;
        let wait = hold.unwrap_or(ms(u64::from(linux)));
        delay(h, wait.saturating_sub(h.now().since(from))).await;
        let next = self.index ^ 1;
        Controls(&mut self.slots[next].session)
            .run(h, c, Start::Immediate)
            .await?;
        self.index = next;
        self.periods.frame = self.slots[next].frame;
        Ok(())
    }

    /// Close only the rendered decoder. Playback on the new stream and its
    /// DMA writes remain independent of a rejected or retried close.
    pub async fn retire<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.closing || self.transition() != Transition::Retired {
            return Err(STATE);
        }
        self.slots[self.index ^ 1].close(h, c).await?;
        self.switch = None;
        Ok(())
    }
}
#[cfg(kani)]
mod proofs {
    use super::*;
    use apr::{Header, service};
    use q6::{Service, memory::Handle};
    fn switch() -> Switch {
        let ticket = |token, op, event| Ticket {
            header: Header::adsp(service::ASM, 0x201, 0x201, token, op),
            generation: 7,
            reply: Reply::Event(event),
        };
        Switch {
            old: 0,
            eos: ticket(35, asm::ASM_DATA_CMD_EOS, asm::ASM_DATA_EVENT_RENDERED_EOS),
            marker: Some(ticket(
                36,
                asm::ASM_DATA_CMD_WRITE_V2,
                asm::ASM_DATA_EVENT_WRITE_DONE_V2,
            )),
            returned: None,
            rendered: false,
            failed: false,
        }
    }
    #[kani::proof]
    fn handoff_ownership() {
        let mut s = switch();
        s.failed = kani::any();
        s.rendered = kani::any();
        if kani::any() {
            s.returned = Some(Instant::ZERO);
        }
        if kani::any() {
            s.marker = None;
            s.returned = None;
        }
        let current = usize::from(kani::any::<bool>());
        let state = s.state(current);
        if state == Transition::Ready {
            assert!(s.returned.is_some() && s.marker.is_some());
            assert!(s.old == current && !s.failed);
        }
        if state == Transition::Retired {
            assert!(s.rendered && s.old != current && !s.failed);
        }
        assert_eq!(state == Transition::Failed, s.failed);
        let token = if kani::any() { 35 } else { kani::any() };
        if let Some(t) = s.pending(token) {
            assert_eq!(t.header.token, token);
            if t == s.eos {
                assert!(!s.rendered);
            } else {
                assert!(s.returned.is_none());
            }
        }
    }
    #[kani::proof]
    fn rendered_route() {
        let mut s = switch();
        let mut h = s.eos.header.response(asm::ASM_DATA_EVENT_RENDERED_EOS);
        h.source.port = kani::any();
        h.destination.service = kani::any();
        h.token = kani::any();
        let generation = kani::any();
        let n = Notice {
            generation,
            header: h,
            payload: Payload::Stream(asm::Event::Rendered),
        };
        let m = Marker {
            stream: asm::Stream::new(2, 1).unwrap(),
            handle: Handle::new(Service::Asm, 1).unwrap(),
            address: 0,
        };
        let r = s.accepted(n, s.eos, m, Instant::ZERO);
        assert_eq!(
            r.is_ok(),
            generation == 7
                && h.source.port == 0x201
                && h.destination.service == service::ASM
                && h.token == 35
        );
        assert_eq!(s.rendered, r.is_ok());
        assert!(s.returned.is_none());
    }
}
