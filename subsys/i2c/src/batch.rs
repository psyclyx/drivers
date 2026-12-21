//! Optional hardware sequencing of independent writes to one target.
//!
//! Linux `cam_cci_data_queue` can wait for a camera line event and then
//! issue a complete list of writes and timed pauses. This extension
//! leaves event routing, timing limits and storage with the adapter.
//! Generic I²C adapters need only implement [`I2c`].

use crate::{Addr, I2c};
use core::future::Future;
use hw::{Diag, Sleep};

/// One complete I²C write followed by an optional delay.
#[derive(Debug, Clone, Copy)]
pub struct Write<'a> {
    /// Bytes after the target address, including any register prefix.
    pub data: &'a [u8],
    /// Minimum requested pause after STOP, in microseconds.
    pub delay_us: u32,
}

/// An adapter able to arm an entire list for one hardware trigger.
///
/// Each nonempty write has its own START, target address and STOP.
/// `None` starts the list immediately. A trigger applies to the first
/// write only. The adapter rejects unsupported timing and lists too
/// large to submit together. It must never split a list into separate
/// submissions or silently fall back to untimed software transfers.
pub trait Sequencer: I2c {
    /// An external event understood by this adapter.
    type Trigger: Copy;

    /// Check the whole submission, including timing and trigger, without
    /// I/O. A successful check reserves no resources.
    fn check_batch(
        &self,
        addr: Addr,
        writes: &[Write<'_>],
        trigger: Option<Self::Trigger>,
    ) -> Result<(), Self::Error>;

    /// Validate again, arm the sequencer, and wait for completion under
    /// the adapter's bound. Success confirms all writes. Error or
    /// cancellation may leave a partial list on the bus. Recover the
    /// adapter and reconcile target state before issuing further work.
    fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: Addr,
        writes: &[Write<'_>],
        trigger: Option<Self::Trigger>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

impl<B: Sequencer + ?Sized> Sequencer for &mut B {
    type Trigger = B::Trigger;

    fn check_batch(
        &self,
        addr: Addr,
        writes: &[Write<'_>],
        trigger: Option<Self::Trigger>,
    ) -> Result<(), Self::Error> {
        (**self).check_batch(addr, writes, trigger)
    }

    fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: Addr,
        writes: &[Write<'_>],
        trigger: Option<Self::Trigger>,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).batch(hal, addr, writes, trigger)
    }
}
