//! A resumable NAN batch over the existing control rings.
//!
//! Call [`Session::begin_nan`] on the primary interface, then keep the
//! returned [`Exchange`] and the same control buffers through
//! [`Session::finish_nan`]. Retry an interrupted finish without issuing
//! a second command. A firmware reset invalidates the exchange.
//! Consume asynchronous [`crate::wire::wl::event::Event::nan`] events
//! separately through the ordinary posted event buffers.
use super::{Completion, Session};
use crate::{
    Invalid, Result,
    wire::wl::nan::{Batch, Replies},
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

/// A single published batch. Reserve the control channel until it
/// completes or the host isolates DMA and resets the radio.
#[must_use]
pub struct Exchange<'a> {
    batch: Batch<'a>,
    ticket: super::Ticket,
}
impl Exchange<'_> {
    /// A command completion is still owed, even after cancellation.
    pub const fn pending(&self) -> bool {
        self.ticket.transaction.is_some()
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Publish one command group. Pass at least [`Batch::bytes`] of
    /// temporary storage. It may be reused immediately after return.
    pub fn begin_nan<'a>(&mut self, batch: Batch<'a>, scratch: &mut [u8]) -> Result<Exchange<'a>> {
        if self.bss != 0 || self.interface != 0 {
            return Err(Invalid::State.into());
        }
        let ticket = self.issue(batch.request(scratch)?, batch.response_bytes())?;
        Ok(Exchange { batch, ticket })
    }

    /// Match the reply and check every firmware subcommand. Supply at
    /// least [`Batch::response_bytes`] of storage. A firmware rejection
    /// terminates the exchange and may require explicit cleanup.
    pub async fn finish_nan<'b>(
        &mut self,
        job: &mut Exchange<'_>,
        response: &'b mut [u8],
    ) -> Result<Replies<'b>> {
        let n = self.resolve(&mut job.ticket, response).await?;
        job.batch.replies(&response[..n])
    }
}
