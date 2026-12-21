//! PROXD timing with the connected access point. The host supplies the
//! firmware ABI and serializes this global service with any other users.
//! Subscribe to WLC_E_PROXD, hold the association awake, and keep the
//! same event buffers posted until [Session::close_ftm] finishes.
//! linux: dhd_rtt_start, dhd_rtt_start_for_targets, dhd_rtt_handle_rtt_session_end.
use super::{Buffer, Completion, MAX_RESPONSE, Session, Ticket, vif::Owner};
use crate::{
    Fault, Invalid, Result,
    wire::wl::{
        Request, code,
        ftm::{Api, Command, Config, Notice, REQUEST_BYTES, Report, Status},
        scan::Bss,
    },
};
use hw::{ByteSource, DmaBuffer, Hal, Mmio};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Association,
    Enable,
    Configure,
    Verify,
    Start,
    Measuring,
    Stop,
    Delete,
    Disable,
    Confirm,
    Closed,
}

/// The report returned after shutdown, including an optional terminal status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outcome {
    /// Absent if the session ended without a burst.
    pub burst: Option<Report>,
    /// The explicit session status, when present.
    pub status: Option<Status>,
}
impl Outcome {
    /// A failed session never supplies a usable distance.
    pub fn millimetres(self) -> Option<u64> {
        if self.status.is_some_and(|s| s.code != 0) {
            return None;
        }
        self.burst?.millimetres()
    }
}

/// Owns the in-flight transaction across early returns and cancellation.
/// Keep until closed or the device is isolated and reset.
#[must_use]
pub struct Exchange {
    config: Config,
    owner: Owner,
    capacity: usize,
    channel: u16,
    step: Step,
    pending: Option<Ticket>,
    closing: bool,
    ended: bool,
    outcome: Outcome,
}

impl Exchange {
    /// A terminal event is ready for collection and peer verification.
    pub const fn ended(&self) -> bool {
        self.ended
    }
    /// No firmware or DMA obligation remains.
    pub fn closed(&self) -> bool {
        self.step == Step::Closed
    }
    /// A firmware operation is still outstanding.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }

    /// Discard even a terminal notification after a link loss, roam or
    /// reassociation, including a reconnect to the same BSSID. Call
    /// [Session::close_ftm] to drain any pending command and release the
    /// firmware. An interrupted close can still be cancelled.
    pub fn cancel(&mut self) {
        if !self.closed() {
            self.closing = true;
            self.ended = false;
        }
    }

    fn release(&mut self) {
        self.closing = true;
        self.step = match self.step {
            Step::Association | Step::Enable => Step::Closed,
            Step::Configure => Step::Disable,
            Step::Verify | Step::Start => Step::Delete,
            Step::Measuring => Step::Stop,
            other => other,
        };
    }

    fn associated(&self, bytes: &[u8]) -> Result<u16> {
        let bytes = bytes
            .get(4..)
            .filter(|b| b.len() >= 8)
            .ok_or(Invalid::Event)?;
        let record = bytes
            .get(..bytes.u32_at(4) as usize)
            .ok_or(Invalid::Event)?;
        self.config.association(Bss::parse(record)?)
    }

    fn advance(&mut self, reply: &[u8]) -> Result<()> {
        self.step = match self.step {
            Step::Association => {
                self.channel = self.associated(reply)?;
                Step::Enable
            }
            Step::Enable => Step::Configure,
            Step::Configure => Step::Verify,
            Step::Confirm if !self.ended => Step::Closed,
            Step::Verify | Step::Confirm => {
                if self.associated(reply)? != self.channel {
                    return Err(Invalid::State.into());
                }
                if self.step == Step::Verify {
                    Step::Start
                } else {
                    Step::Closed
                }
            }
            Step::Start => Step::Measuring,
            Step::Stop | Step::Delete => Step::Disable,
            Step::Disable if self.ended => Step::Confirm,
            Step::Disable => Step::Closed,
            _ => return Err(Invalid::State.into()),
        };
        Ok(())
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Hal + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Verify the WLC major revision against PROXD GET_VERSION on the
    /// primary interface. Firmware reports its ABI in the first two
    /// bytes, including when it omits the rest of the reply header.
    pub async fn ftm_api(&mut self) -> Result<Api> {
        if self.bss != 0 || self.interface != 0 {
            return Err(Invalid::State.into());
        }
        let api = Api::for_major(self.wlc_version().await?.major).ok_or(Invalid::Command)?;
        let mut header = [0; 12];
        let get = api.version(&mut header);
        let mut reply = [0; 12];
        let n = self.command(get, &mut reply).await?;
        if n < 2 || reply.u16_at(0) != api as u16 {
            return Err(Fault::Response { code: get.code() }.into());
        }
        Ok(api)
    }

    /// Reserve the engine and query the live BSS. Pass the size of the
    /// scratch buffer available to subsequent calls, including the WLC
    /// length prefix. Use the primary interface and a dedicated host slot.
    pub fn begin_ftm(&mut self, config: Config, capacity: usize) -> Result<Exchange> {
        config.check()?;
        if self.interface != 0 || self.bss != 0 {
            return Err(Invalid::State.into());
        }
        if self.radio.ranging.is_some() {
            return Err(Invalid::Busy.into());
        }
        if !(130..=MAX_RESPONSE).contains(&capacity) {
            return Err(Invalid::Command.into());
        }
        self.ftm_events(config)?;
        let ticket = self.bss_ticket(capacity)?;
        self.radio.ranging = Some(config.id());
        Ok(Exchange {
            config,
            owner: ticket.owner,
            capacity,
            channel: 0,
            step: Step::Association,
            pending: Some(ticket),
            closing: false,
            ended: false,
            outcome: Outcome {
                burst: None,
                status: None,
            },
        })
    }

    // BURST_END and SESSION_END can both precede the command reply.
    // The callback cannot replenish the ring until control returns.
    fn ftm_events(&self, config: Config) -> Result<()> {
        self.radio.require_event(config.event_bytes())?;
        if self.radio.posted(Buffer::Event) < 2 {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }

    fn bss_ticket(&mut self, capacity: usize) -> Result<Ticket> {
        self.issue(
            Request::direct(code::GET_BSS_INFO, &(capacity as u32).to_le_bytes()),
            capacity,
        )
    }

    fn ftm_owner(&self, e: &Exchange) -> Result<()> {
        if self.bss != 0
            || self.interface != 0
            || e.closed()
            || self.radio.ranging != Some(e.config.id())
            || e.owner != Owner::new(self.radio, self.control)
        {
            return Err(Invalid::State.into());
        }
        self.radio.poll_ready()
    }

    fn ftm_issue(&mut self, e: &Exchange) -> Result<Ticket> {
        let cmd = match e.step {
            Step::Association | Step::Verify | Step::Confirm => return self.bss_ticket(e.capacity),
            Step::Enable => Command::Enable,
            Step::Configure => Command::Configure(e.channel),
            Step::Start => {
                self.ftm_events(e.config)?;
                Command::Start
            }
            Step::Stop => Command::Stop,
            Step::Delete => Command::Delete,
            Step::Disable => Command::Disable,
            _ => return Err(Invalid::State.into()),
        };
        let mut bytes = [0; REQUEST_BYTES];
        self.issue(cmd.request(e.config, &mut bytes)?, 0)
    }

    async fn ftm_drive(&mut self, e: &mut Exchange, buf: &mut [u8]) -> Result<()> {
        loop {
            if e.pending.is_none() {
                if e.closing {
                    e.release();
                }
                if e.closed() {
                    self.radio.ranging = None;
                    return Ok(());
                }
                if e.step == Step::Measuring {
                    return Ok(());
                }
                e.pending = Some(self.ftm_issue(e)?);
            }
            let ticket = e.pending.as_mut().ok_or(Invalid::State)?;
            let result = self.resolve(ticket, buf).await;
            if ticket.transaction.is_some() {
                return result.map(|_| ());
            }
            e.pending = None;
            if let Err(error) = result.and_then(|n| e.advance(&buf[..n])) {
                // A rejected teardown remains retryable. A failed final
                // association check invalidates the report permanently.
                if e.step == Step::Confirm {
                    e.step = Step::Closed;
                }
                e.release();
                if e.closed() {
                    self.radio.ranging = None;
                }
                return Err(error);
            }
        }
    }

    /// Check the association before configuration and again before starting.
    /// Resume a cancelled call on this exchange. Save early PROXD events
    /// from the completion callback for [Self::observe_ftm].
    pub async fn start_ftm(&mut self, e: &mut Exchange, buf: &mut [u8]) -> Result<()> {
        self.ftm_owner(e)?;
        if e.closing {
            return Err(Invalid::State.into());
        }
        self.ftm_drive(e, buf).await
    }

    /// Deliver parsed reports after the start acknowledgement. Unrelated
    /// interfaces, revisions, peers and sessions are ignored.
    pub fn observe_ftm(&self, e: &mut Exchange, notice: Notice<'_>) -> Result<bool> {
        self.ftm_owner(e)?;
        if e.step != Step::Measuring || e.closing {
            return Err(Invalid::State.into());
        }
        if e.ended
            || notice.interface != self.interface
            || notice.bss != 0
            || notice.id != e.config.id()
            || notice.api != e.config.api
            || !notice.peer.is_zero() && notice.peer != e.config.peer
        {
            return Ok(false);
        }
        if let Some(burst) = notice.burst {
            let r = burst.report;
            if r.peer != e.config.peer || r.id != e.config.id() {
                return Ok(false);
            }
            if e.outcome.burst.is_some_and(|prior| prior != r) {
                return Err(Invalid::Event.into());
            }
            e.outcome.burst = Some(r);
        }
        if notice.ended {
            e.ended = true;
            e.outcome.status = notice.status;
        }
        Ok(true)
    }

    /// Cancel or collect one burst. Calling before SESSION_END returns
    /// no measurement. Drain an outstanding ticket, stop the firmware
    /// operation, disable PROXD and recheck the association before returning
    /// data. Retry after interruption unless [Exchange::closed] is true.
    pub async fn close_ftm(&mut self, e: &mut Exchange, buf: &mut [u8]) -> Result<Option<Outcome>> {
        self.ftm_owner(e)?;
        e.closing = true;
        self.ftm_drive(e, buf).await?;
        Ok(e.ended.then_some(e.outcome))
    }
}
