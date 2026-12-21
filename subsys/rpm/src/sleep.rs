//! Late-suspend interfaces used by Qualcomm system PM.
//!
//! linux: drivers/soc/qcom/system_pm_rpm.c, drivers/rpmsg/rpm-smd.c.
//! The caller redirects or masks the RPM receive interrupt while flushing
//! votes. Arm the wake controller before committing the transition, and
//! restore interrupt routing on first wake or cancellation. Drain any
//! late acknowledgements before resuming normal traffic.
use core::future::Future;
use hw::{Barrier, Diag, Sleep, error::BusError};
/// Resource votes in the sleep context.
pub trait Votes {
    /// Packet transport or firmware error.
    type Error: BusError;
    /// The transport is running with no outstanding active transaction.
    fn available(&self) -> bool;
    /// Whether any sleep votes still need publication.
    fn dirty(&self) -> bool;
    /// Submit at most `budget` deferred messages. Return the number left.
    /// Backpressure leaves the unsubmitted tail in the queue.
    fn flush(&mut self, budget: usize) -> Result<usize, Self::Error>;
}
/// Wake timer and interrupt handoff to the RPM.
pub trait Wake {
    /// Controller error.
    type Error: BusError;
    /// Snapshot for the host's interrupt replay path.
    type Event;
    /// Whether a new preparation can begin.
    fn ready(&self) -> bool;
    /// Install a complete architectural compare value (or no timer wake)
    /// and clear stale status. Recover an interrupted call by retrying or
    /// [resuming](Wake::resume) with the same controller.
    fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        compare: Option<u64>,
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Publish a successful preparation. Called with interrupts masked.
    fn notify<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<(), Self::Error>;
    /// Collect pending interrupts, or discard a partial preparation.
    fn resume<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Self::Event, Self::Error>;
}

// A platform without system sleep can still use the CPU-local modes.
// Report both transports unavailable and reject accidental calls.
impl Votes for () {
    type Error = hw::Kind;
    fn available(&self) -> bool {
        false
    }
    fn dirty(&self) -> bool {
        false
    }
    fn flush(&mut self, _: usize) -> Result<usize, Self::Error> {
        Err(hw::Kind::Unsupported)
    }
}
impl Wake for () {
    type Error = hw::Kind;
    type Event = ();
    fn ready(&self) -> bool {
        false
    }
    fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        _: Option<u64>,
    ) -> impl Future<Output = Result<(), Self::Error>> {
        core::future::ready(Err(hw::Kind::Unsupported))
    }
    fn notify<H: Barrier + Diag + ?Sized>(&mut self, _: &H) -> Result<(), Self::Error> {
        Err(hw::Kind::Unsupported)
    }
    fn resume<H: Diag + ?Sized>(&mut self, _: &H) -> Result<Self::Event, Self::Error> {
        Err(hw::Kind::Unsupported)
    }
}
