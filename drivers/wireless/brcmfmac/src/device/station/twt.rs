//! Target wake time station operations.
//!
//! Subscribe to [`Kind::TWT`](crate::wire::wl::event::Kind::TWT) and
//! post event DMA buffers before submitting a change. Match both early
//! and late event reports with [`Session::matches_twt`]. The protocol
//! lacks a host transaction ID in events. Serialize changes, drain old
//! events first and process peer-initiated changes independently.
//!
//! A lost reply keeps the exchange pending. Retry [`Session::finish_twt`]
//! with the same buffers or isolate DMA and reset the radio. Reprobe the
//! limits and re-establish agreements after a disconnect or reboot.
use super::{Completion, Session, Ticket, vif::Owner};
use crate::{
    Invalid, Result,
    wire::wl::twt::{Capabilities, Command, Limits, Notice, REQUEST_BYTES, Stats},
};
use hw::{DmaBuffer, Hal, Mmio};

/// A submitted command. Retain until its synchronous reply arrives.
#[must_use]
pub struct Exchange {
    command: Command,
    ticket: Ticket,
}
impl Exchange {
    /// The ring transaction still awaits a reply.
    pub const fn pending(&self) -> bool {
        self.ticket.transaction.is_some()
    }
}
/// Acknowledged change awaiting a corresponding [`Notice`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Confirmation {
    command: Command,
    owner: Owner,
    interface: u8,
}
/// Query result or acknowledgement of a submitted change.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Reply<'a> {
    /// Current device and peer capability bit sets.
    Capabilities(Capabilities),
    /// Advertised bounds in microseconds.
    Limits(Limits),
    /// Borrowed set of service period counters.
    Stats(Stats<'a>),
    /// Firmware has accepted the request for processing.
    Submitted(Confirmation),
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Hal + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Validate and publish a configuration, information, teardown
    /// or query command on this interface. Do not use BSS prefixes.
    pub fn begin_twt(&mut self, command: Command) -> Result<Exchange> {
        if self.bss != 0 {
            return Err(Invalid::State.into());
        }
        match command {
            Command::Configure(_) => self.radio.require_event(56)?,
            Command::Resume(_) | Command::Suspend(_) => self.radio.require_event(36)?,
            Command::Teardown(_) => self.radio.require_event(24)?,
            _ => {}
        }
        let mut bytes = [0; REQUEST_BYTES];
        let ticket = self.issue(command.request(&mut bytes)?, command.response_bytes())?;
        Ok(Exchange { command, ticket })
    }
    /// Wait for the WLC response. Provide [`Command::response_bytes`]
    /// of destination storage. Retry this call on cancellation.
    pub async fn finish_twt<'r>(
        &mut self,
        exchange: &mut Exchange,
        out: &'r mut [u8],
    ) -> Result<Reply<'r>> {
        let n = self.resolve(&mut exchange.ticket, out).await?;
        let data = &out[..n];
        Ok(match exchange.command {
            Command::Capabilities => Reply::Capabilities(Capabilities::parse(data)?),
            Command::Range => Reply::Limits(Limits::parse(data)?),
            Command::Stats { session, .. } => Reply::Stats(Stats::parse(data, session)?),
            command => Reply::Submitted(Confirmation {
                command,
                owner: exchange.ticket.owner,
                interface: exchange.ticket.interface,
            }),
        })
    }
    /// Reject confirmations bound to another radio, control channel or
    /// boot. A matching event can report either success or failure.
    pub fn matches_twt(&self, token: Confirmation, notice: Notice) -> Result<bool> {
        if self.bss != 0
            || token.interface != self.interface
            || token.owner != Owner::new(self.radio, self.control)
        {
            return Err(Invalid::State.into());
        }
        self.radio.poll_ready()?;
        Ok(notice.interface == self.interface && notice.matches(token.command))
    }
}
