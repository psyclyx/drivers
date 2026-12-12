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
