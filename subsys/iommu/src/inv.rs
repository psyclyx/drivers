//! Applying a flush: the invalidation channel (Linux `iotlb_sync`,
//! `flush_iotlb_all`, and each driver's command channel under them: the
//! SMMU's `CMDQ` + `CMD_SYNC`, VT-d's invalidation queue + wait
//! descriptor, or its invalidation registers).
//!
//! Two levels, as for every command channel in this workspace:
//!
//! * [`InvalidationQueue`]: the sync primitives. `submit` writes what the
//!   flush needs and a completion marker and rings the doorbell, never
//!   waiting; `poll` looks once and says whether the IOMMU has completed
//!   it (handling the channel's own errors as it looks). An IPC-driven or
//!   interrupt-driven embedder holds the ticket across messages and never
//!   holds a future.
//! * [`Invalidate`]: the `async` convenience, `submit` then `poll` under
//!   the driver's bound; implemented as well by channels that have no
//!   sync form (VT-d register-based invalidation waits between its two
//!   registers).

use core::future::Future;
use core::task::Poll;

use hw::{Barrier, Hal};

/// Something that applies `F` flushes and waits for them.
pub trait Invalidate<F: ?Sized> {
    /// The driver's error.
    type Error;

    /// Apply `flush` and wait until the IOMMU has completed it, under the
    /// driver's bound. Then hand the flush back to its domain
    /// ([`Domain::flushed`](crate::Domain::flushed)).
    fn invalidate<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        flush: &F,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

/// A serial invalidation channel for one domain shared by several units.
///
/// Keep the set fixed for the lifetime of a pending flush. Each attempt
/// starts at index zero, so a different token can never inherit partial
/// progress. Use this with channels for which a completed invalidation
/// is safe to repeat. For a stopped or failed request, reconcile the
/// interrupted member before retrying. Only return the domain's flush
/// once the entire group has succeeded.
///
/// Linux: samsung_sysmmu_iotlb_sync() in samsung-iommu-v9.c.
pub struct Group<'a, I> {
    channels: &'a mut [I],
    interrupted: Option<usize>,
}

impl<'a, I> Group<'a, I> {
    /// At least one channel must participate. A slice of mutable
    /// references also works for separately owned controllers.
    #[must_use]
    pub fn new(channels: &'a mut [I]) -> Option<Self> {
        if channels.is_empty() {
            return None;
        }
        Some(Self {
            channels,
            interrupted: None,
        })
    }

    /// The member that failed or whose invalidation was cancelled.
    #[must_use]
    pub const fn interrupted(&self) -> Option<usize> {
        self.interrupted
    }

    /// Access the affected channel to drain or repair it before retry.
    pub fn interrupted_mut(&mut self) -> Option<&mut I> {
        self.channels.get_mut(self.interrupted?)
    }
}

/// A member failed before the group could retire the flush.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroupError<E> {
    /// Index in the original slice.
    pub index: usize,
    /// The channel's error.
    pub error: E,
}

impl<E: hw::error::BusError> hw::error::BusError for GroupError<E> {
    fn bus_kind(&self) -> hw::Kind {
        self.error.bus_kind()
    }
}

impl<F: ?Sized, I: Invalidate<F>> Invalidate<F> for Group<'_, I> {
    type Error = GroupError<I::Error>;
    async fn invalidate<H: Hal + ?Sized>(&mut self, hal: &H, flush: &F) -> Result<(), Self::Error> {
        for (index, channel) in self.channels.iter_mut().enumerate() {
            self.interrupted = Some(index);
            channel
                .invalidate(hal, flush)
                .await
                .map_err(|error| GroupError { index, error })?;
        }
        self.interrupted = None;
        Ok(())
    }
}

/// Complete a retained flush before publishing a mapping or reusing pages.
///
/// Pass the domain's map or unmap result in caller-owned storage. A
/// successful invalidation hands the record back to the domain and clears
/// the slot, atomically with respect to cancellation. Failure or dropping
/// this future leaves the record pinned. Resume with the same domain and
/// channel once the embedder has reconciled any in-flight invalidation and
/// established that repeating it is safe.
pub async fn complete<D, I, H>(
    h: &H,
    domain: &mut D,
    channel: &mut I,
    pending: &mut Option<D::Flush>,
) -> Result<(), I::Error>
where
    D: crate::Domain + ?Sized,
    I: Invalidate<D::Flush> + ?Sized,
    H: Hal + ?Sized,
{
    if let Some(record) = pending.as_ref() {
        channel.invalidate(h, record).await?;
        if let Some(done) = pending.take() {
            domain.flushed(done);
        }
    }
    Ok(())
}

/// An invalidation channel with sync primitives under the `async` one.
pub trait InvalidationQueue<F: ?Sized>: Invalidate<F> {
    /// A submission in flight.
    type Ticket: Copy;

    /// Queue what `flush` needs and a completion marker, publish them (the
    /// driver's fence and doorbell) and return the marker's ticket. Never
    /// waits; a full channel is an error the caller retries after
    /// polling.
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        flush: &F,
    ) -> Result<Self::Ticket, Self::Error>;

    /// Has the IOMMU completed `ticket` (and everything submitted before
    /// it)? One look; `Ready(Err(_))` when the channel reported an error
    /// for this submission.
    fn poll<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        ticket: Self::Ticket,
    ) -> Poll<Result<(), Self::Error>>;
}

impl<F: ?Sized, T: Invalidate<F> + ?Sized> Invalidate<F> for &mut T {
    type Error = T::Error;
    #[inline]
    fn invalidate<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        flush: &F,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).invalidate(hal, flush)
    }
}

impl<F: ?Sized, T: InvalidationQueue<F> + ?Sized> InvalidationQueue<F> for &mut T {
    type Ticket = T::Ticket;
    #[inline]
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        flush: &F,
    ) -> Result<Self::Ticket, Self::Error> {
        (**self).submit(b, flush)
    }
    #[inline]
    fn poll<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        ticket: Self::Ticket,
    ) -> Poll<Result<(), Self::Error>> {
        (**self).poll(b, ticket)
    }
}
