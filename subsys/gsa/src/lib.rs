//! Google security accelerator firmware services.
//!
//! ## Layers
//!
//! [sjtag] decodes the read-only debug status shared by GSA and DBGC.
//! [kdn::Service] controls wrapped storage keys and opaque slot changes.
//! [Loader] submits the metadata and contiguous body to the security
//! processor. [Manager] is one authenticated hardware-manager connection
//! to the matching service. [Session] implements its single transaction
//! over nonblocking packet operations. [Exchange] handles publication
//! and cancellation for the related media service as well. [Request] exposes the wire codec.
//!
//! ## Who owns what
//!
//! The caller allocates and stages firmware. On a successful submission
//! the security processor owns the image until a confirmed unload.
//! A loading DSP can hold several images. Keep all body memory reserved
//! after cancellation or transport failure, including partially loaded
//! sets. Authentication and execution permissions stay with the firmware.
//!
//! ## Concurrency contract
//!
//! Serialize the mailbox loader and all users of each service. The wire
//! protocol lacks a sequence number. One connection has one [Session]
//! and at most one outstanding request. A dropped wait can be resumed.
//! A protocol or transport fault requires rebinding and querying state.
//!
//! ## Lifecycle
//!
//! Activate the loader's wake and DMA domain, check the service state,
//! load the required images, start, optionally suspend and resume, then
//! shut down and unload before releasing the body memory. Disable the
//! DMA domain before releasing the loader's wake reference.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;
pub mod kdn;
mod managed;
pub mod sjtag;
pub use managed::{Managed, Ownership};
#[cfg(kani)]
mod proofs;
mod session;
mod wire;

use core::future::Future;
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{Diag, Hal, Sleep, error::BusError};
pub use session::{Exchange, Phase, Protocol, Session};
pub use wire::{Command, Image, Message, Reply, Request, Status};

/// Diagnostic name for service waits.
pub const DEVICE: &str = "gsa";

/// Authentication header size for standard firmware images.
pub const HEADER: usize = 4096;

/// Mailbox side of the standard GSA load protocol.
///
/// linux: gsa_core.c gsa_send_load_img_cmd. Acquire the security
/// processor and establish DMA access before lending the loader to
/// its client. The header is copied into dedicated metadata memory.
pub trait Loader {
    /// Loader-specific failures.
    type Error: BusError;
    /// Submit one image. `body` is a physical address matching the
    /// authenticated load region, independent of the metadata IOVA.
    fn load<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        image: Image,
        header: &[u8; HEADER],
        body: u64,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Whether the matching image load is awaiting completion.
    fn loading(&self, image: Image) -> bool;
    /// Finish a late load without submitting it again.
    fn finish_load<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        image: Image,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}

/// One authenticated hardware-manager service connection.
pub trait Manager {
    /// Service selected at connection time.
    fn image(&self) -> Image;
    /// Current request phase.
    fn phase(&self) -> Phase;
    /// Interrupted request, if any.
    fn pending(&self) -> Option<Request>;
    /// Begin one request and await the corresponding response.
    fn exchange<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Request,
    ) -> impl Future<Output = Result<Reply>>;
    /// Continue a queued send or wait for a previously sent request.
    fn finish<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<Reply>>;
    /// Query state or request a transition.
    fn command<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: Command,
    ) -> impl Future<Output = Result<Status>> {
        async move {
            match self.exchange(h, Request::State(command)).await? {
                Reply::State(status) => Ok(status),
                Reply::Unloaded => Err(Fault::Reply.into()),
            }
        }
    }
    /// Request return of all firmware body mappings.
    fn unload<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> impl Future<Output = Result<()>> {
        async move {
            match self.exchange(h, Request::Unload).await? {
                Reply::Unloaded => Ok(()),
                Reply::State(_) => Err(Fault::Reply.into()),
            }
        }
    }
}
