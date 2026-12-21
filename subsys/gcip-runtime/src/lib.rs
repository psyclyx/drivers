//! Shared domain and power ownership for Google accelerator firmware.
//!
//! The host validates a [Lease] against independent physical grants,
//! installs it with a [Provider] and keeps its identity stable until the
//! processor releases it. [Power] tracks block requests across interrupted
//! operations. [Signals] interprets reverse firmware notifications while
//! the caller supplies the corresponding resource updates and IRQ routing.
//!
//! Linux references include `gcip-image-config.c`, `gcip-iommu*.c`,
//! `gxp-vd.c`, `edgetpu-device-group.c`, the two `mobile-soc-gsx01.c`
//! implementations and their `*-kci.c` reverse handlers.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::future::Future;
use hw::{Hal, error::BusError};

/// Device name for diagnostics.
pub const DEVICE: &str = "gcip-runtime";
mod error;
pub use error::{Error, Fault, Invalid, Result};
mod grant;
pub use grant::{Access, Grant, Import, Lease, Stage};
mod power;
pub use power::{Power, Votes};
mod signals;
pub use signals::{Event, Signals};
mod buffer;
pub use buffer::Window;
#[cfg(kani)]
mod proofs;

/// Hardware address space. The provider belongs to one processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Domain {
    /// The processor's boot and control context.
    Firmware,
    /// A user-visible virtual context.
    Client(u16),
}

/// One platform resource request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Runtime block power including power-good and local protection setup.
    Block(bool),
    /// Inform the thermal controller that the block is present or absent.
    Thermal(bool),
    /// DVFS floor in kHz. Zero releases the request.
    Rate(u32),
    /// Install a translation in a reserved domain and publish page tables.
    Map(Domain, Grant),
    /// Remove exactly this translation and complete TLB invalidation.
    Unmap(Domain, Grant),
    /// Make a prepared domain reachable to this processor.
    Attach(Domain),
    /// Block this domain, completing outstanding invalidations.
    Detach(Domain),
}

/// Platform resource port for one processor.
///
/// Reserve identities, apertures and physical pages exclusively before use.
/// Keep the same provider throughout the lifecycle. Each reverse operation
/// must accept a failed or interrupted forward operation, including one
/// that never changed hardware. On return from a successful release there
/// must be no outstanding memory, context, power or clock references for
/// that operation. An interrupted release can be retried. Complete any
/// required TLB invalidation before reporting a domain change successful.
pub trait Provider {
    /// Platform-specific failure.
    type Error: BusError;
    /// Apply an idempotent resource operation.
    fn apply<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        change: Change,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Accept, record or enqueue a firmware request before a mailbox
    /// acknowledgment. Regular IRQ work and platform-specific rate limits
    /// belong to the receiver. A powered-down block drops all votes.
    fn notify(&mut self, event: Event);
}
