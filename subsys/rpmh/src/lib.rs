//! Qualcomm RPMh client interfaces.
//!
//! Resources on these SoCs are hardware accelerators in the always-on
//! subsystem. A processor asks for a state by writing an address and a
//! value into a trigger command set (TCS) of its resource state
//! coordinator (RSC). There are no messages and no firmware replies.
//!
//! ## Layers
//!
//! [`Rpmh`] accepts votes for the three power sets. [`FastPath`] updates
//! one prepared request without waiting. [`dcvs`] uses that for the
//! memory governor. [`bcm`] packs bandwidth votes.
//! [`crm`] is the hardware arbiter that votes for a subsystem on its own,
//! and [`aoss`] the message channel to the always-on processor.
//!
//! ## Who owns what
//!
//! One controller owns the RSC. Clock, regulator and interconnect
//! providers each own their resources, aggregate their clients, and hand
//! over final values. No two providers may vote for one address.
//!
//! ## Concurrency contract
//!
//! Serialize requests on one endpoint. A dropped or timed out request may
//! still take effect: repeat the complete desired state. The endpoint
//! never puts two requests for one resource in flight.
//!
//! ## Lifecycle
//!
//! Start the RSC first. Sleep and wake votes are kept until the endpoint
//! is flushed on the way into system sleep.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod aoss;
pub mod bcm;
pub mod crm;
pub mod dcvs;
#[cfg(kani)]
mod proofs;
use core::future::Future;
use hw::{Diag, Sleep, error::BusError};
/// Diagnostic name.
pub const DEVICE: &str = "rpmh";
/// Commands in one TCS. linux: MAX_RPMH_PAYLOAD.
pub const PAYLOAD: usize = 16;

/// Power set of a vote. linux: enum rpmh_state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Set {
    /// Applied when the processors power down.
    Sleep,
    /// Applied before the processors resume.
    Wake,
    /// Applied now. Also the wake value.
    Active,
}

/// One resource request. linux: struct tcs_cmd.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Command {
    /// Accelerator address from the command database.
    pub addr: u32,
    /// Requested state.
    pub data: u32,
    /// Finish this command before the next one of the request starts.
    pub wait: bool,
}
impl Command {
    /// A command without an ordering constraint.
    pub const fn new(addr: u32, data: u32) -> Self {
        Self {
            addr,
            data,
            wait: false,
        }
    }
}

/// Votes for the resources behind one RSC.
pub trait Rpmh {
    /// Controller error.
    type Error: BusError;
    /// The hardware runs the active state by itself. Active requests are
    /// rejected; vote for the wake set instead.
    /// linux: rpmh_mode_solver_set, HW_CHANNEL_PRESENT.
    fn autonomous(&self) -> bool;
    /// Send 1 to [`PAYLOAD`] commands as one request. An active request
    /// returns once every accelerator has answered. The other sets are
    /// kept per address until the next flush. A resource whose sleep and
    /// wake values agree, or that lacks one, is left alone by sleep.
    /// linux: rpmh_write.
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        commands: &[Command],
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Send an active request without waiting for the answers. Meant for
    /// lowering a vote. linux: rpmh_write_async.
    fn post<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        commands: &[Command],
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Send consecutive runs of `commands`, `sizes[i]` long, one request
    /// each. For the sleep and wake sets this replaces the previous batch
    /// as a whole. linux: rpmh_write_batch.
    fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        commands: &[Command],
        sizes: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>>;
    /// Forget both batches. linux: rpmh_invalidate.
    fn invalidate(&mut self);
    /// Read the state register of a resource. linux: rpmh_read.
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: u32,
    ) -> impl Future<Output = Result<u32, Self::Error>>;
}
impl<R: Rpmh + ?Sized> Rpmh for &mut R {
    type Error = R::Error;
    fn autonomous(&self) -> bool {
        (**self).autonomous()
    }
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        commands: &[Command],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).write(h, set, commands)
    }
    fn post<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        commands: &[Command],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).post(h, commands)
    }
    fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        commands: &[Command],
        sizes: &[u8],
    ) -> impl Future<Output = Result<(), Self::Error>> {
        (**self).batch(h, set, commands, sizes)
    }
    fn invalidate(&mut self) {
        (**self).invalidate();
    }
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        addr: u32,
    ) -> impl Future<Output = Result<u32, Self::Error>> {
        (**self).read(h, addr)
    }
}

/// A TCS set aside for one client that must not wait, such as the memory
/// governor in the scheduler. Its votes bypass the kept wake values, so
/// the client votes for the sleep and wake sets separately.
/// linux: rpmh_init_fast_path, rpmh_update_fast_path.
pub trait FastPath {
    /// Controller error.
    type Error: BusError;
    /// Program the addresses once. No request is sent.
    fn arm(&mut self, commands: &[Command]) -> Result<(), Self::Error>;
    /// Replace the values whose bit is set in `mask` and send the request.
    /// Fails with a timeout if the last one is still being sent.
    fn fire<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        values: &[u32],
        mask: u16,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}
