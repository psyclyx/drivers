//! Coprocessor service transports.
//!
//! ## Layers
//!
//! [`Packet`] transfers a complete, preserved message, as on an RPMsg
//! channel or AoC queue. [`Datagram`] preserves the peer address too.
//! [`Rpc`] correlates firmware requests and responses in fixed-width words.
//! [`Signals`] exchanges latched edge events and masked output bits.
//! [`qmi::Channel`] serializes QMI requests on a bound packet endpoint.
//! [`Stream`] allows partial I/O on a service ring.
//! [`Cyclic`] publishes mapped output and observes mapped input.
//! [`send`] and [`recv`] add bounded polling to a packet endpoint.
//!
//! ## Who owns what
//!
//! A device driver owns the mailbox, mapped buffers and interrupt state.
//! The caller lends a bound endpoint to its client. Clients own message
//! storage. No endpoint retains borrowed buffers after the call.
//!
//! ## Concurrency contract
//!
//! One producer and one consumer per direction. Serialize each endpoint
//! with reset and removal. Transport-specific IRQ service may be needed
//! to unblock a channel. A successful send means queued locally.
//!
//! ## Lifecycle
//!
//! Bind when the remote service is online. After a restart discard stale
//! handles and rebind before transferring more data.
#![no_std]
#![forbid(unsafe_code)]
use core::ops::Range;
use hw::{Bound, Diag, Kind, Sleep, wait};
mod binding;
pub use binding::Binding;
pub mod cyclic;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod qmi;
pub use cyclic::Cyclic;
pub use error::{Error, Fault, Result, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "ipc";
/// Error category of a transport.
pub use hw::error::BusError;
/// Paired signal words for a single firmware service. Bind the desired
/// set of inbound edges at the provider. Repeated transitions of a pin
/// may coalesce until the client takes its pending bit.
pub trait Signals {
    /// Transport failure.
    type Error: BusError;
    /// Poll once and consume pending enabled edges. Zero means no events.
    fn take<H: hw::Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl core::future::Future<Output = Result<u32, Self::Error>>;
    /// Replace masked bits and notify as needed. Return the new local word.
    fn update<B: hw::Barrier + ?Sized>(
        &mut self,
        b: &B,
        mask: u32,
        value: u32,
    ) -> Result<u32, Self::Error>;
}
impl<T: Signals + ?Sized> Signals for &mut T {
    type Error = T::Error;
    fn take<H: hw::Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl core::future::Future<Output = Result<u32, Self::Error>> {
        (**self).take(h)
    }
    fn update<B: hw::Barrier + ?Sized>(
        &mut self,
        b: &B,
        mask: u32,
        value: u32,
    ) -> Result<u32, Self::Error> {
        (**self).update(b, mask, value)
    }
}
/// Paired shared arrays, one written by each peer. A local write
/// replaces one slot. Publish once after updating one or more slots.
/// The receiver can skip intermediate values. Use a queue when every
/// transition has to be delivered.
pub trait StateTable {
    /// Transport failure.
    type Error: BusError;
    /// Number of words per direction.
    fn words(&self) -> u32;
    /// Read the remote peer's current value.
    fn remote(&self, index: u32) -> Result<u32, Self::Error>;
    /// Read the last local request.
    fn local(&self, index: u32) -> Result<u32, Self::Error>;
    /// Change the local request without ringing the doorbell.
    fn stage(&mut self, index: u32, value: u32) -> Result<(), Self::Error>;
    /// Order preceding writes and notify the peer.
    fn publish(&mut self) -> Result<(), Self::Error>;
}
/// One firmware request and a matching reply, each consisting of
/// `N` native-endian words. The transport handles tagging, any endian
/// conversion and the timeout. A transport bound to a barrier takes
/// only the clock and diagnostics from its caller.
pub trait Rpc<const N: usize> {
    /// Transport failure.
    type Error: BusError;
    /// Wait for a matching response. Cancellation does not undo a
    /// submitted command. A late reply must not complete another call.
    fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: [u32; N],
    ) -> impl core::future::Future<Output = core::result::Result<[u32; N], Self::Error>>;
}
impl<const N: usize, T: Rpc<N> + ?Sized> Rpc<N> for &mut T {
    type Error = T::Error;
    fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        command: [u32; N],
    ) -> impl core::future::Future<Output = core::result::Result<[u32; N], Self::Error>> {
        (**self).call(h, command)
    }
}
/// Message-oriented endpoint. Empty payloads are transport-specific.
pub trait Packet {
    /// Transport failure.
    type Error: BusError;
    /// Optional transport boot generation, stable during the lease.
    /// Keep the same controller and use [Binding] across leases. Service
    /// changes within one boot still require protocol-specific recovery.
    fn generation(&self) -> Option<u64> {
        None
    }
    /// Send exactly one message. False means no space and nothing was queued.
    fn try_send(&mut self, bytes: &[u8]) -> core::result::Result<bool, Self::Error>;
    /// Receive one message, or None when empty. An undersized destination
    /// leaves the packet queued and returns an invalid request error.
    fn try_recv(&mut self, bytes: &mut [u8]) -> core::result::Result<Option<usize>, Self::Error>;
}
/// Packet endpoint with multiple peers. Preserve the sender alongside
/// each packet so a response can be routed back to that same peer.
pub trait Datagram {
    /// Endpoint address in the transport's namespace.
    type Address: Copy + Eq;
    /// Transport failure.
    type Error: BusError;
    /// Optional transport boot generation, as in [Packet::generation].
    /// Peers can join or leave a datagram endpoint during one boot.
    fn generation(&self) -> Option<u64> {
        None
    }
    /// Queue one complete message. False means no space and no mutation
    /// of the sender's queue.
    fn try_send_to(
        &mut self,
        dest: Self::Address,
        bytes: &[u8],
    ) -> core::result::Result<bool, Self::Error>;
    /// Receive the next sender and message length. None means empty.
    /// An undersized destination leaves the message queued.
    fn try_recv_from(
        &mut self,
        dst: &mut [u8],
    ) -> core::result::Result<Option<(Self::Address, usize)>, Self::Error>;
}
impl<D: Datagram + ?Sized> Datagram for &mut D {
    type Address = D::Address;
    type Error = D::Error;
    fn generation(&self) -> Option<u64> {
        (**self).generation()
    }
    fn try_send_to(
        &mut self,
        dest: Self::Address,
        bytes: &[u8],
    ) -> core::result::Result<bool, Self::Error> {
        (**self).try_send_to(dest, bytes)
    }
    fn try_recv_from(
        &mut self,
        dst: &mut [u8],
    ) -> core::result::Result<Option<(Self::Address, usize)>, Self::Error> {
        (**self).try_recv_from(dst)
    }
}
/// Byte counts at one instant in a stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Occupancy {
    /// Available input after accounting for overflow.
    pub readable: usize,
    /// Free output space.
    pub writable: usize,
    /// Input bytes overwritten and awaiting resynchronization.
    pub lost: u32,
}

/// Independent unframed receive and transmit rings.
pub trait Stream {
    /// Transport failure.
    type Error: BusError;
    /// Optional transport boot generation, as in [Packet::generation].
    /// Forward this through stream adapters to preserve [Binding] checks.
    fn generation(&self) -> Option<u64> {
        None
    }
    /// Snapshot capacity. An unsupported direction has zero capacity.
    fn occupancy(&mut self) -> core::result::Result<Occupancy, Self::Error>;
    /// Copy as many input bytes as available, up to the buffer length.
    fn try_read(&mut self, bytes: &mut [u8]) -> core::result::Result<usize, Self::Error>;
    /// Copy a prefix without overwriting unconsumed data.
    fn try_write(&mut self, bytes: &[u8]) -> core::result::Result<usize, Self::Error>;
}
impl<P: Packet + ?Sized> Packet for &mut P {
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        (**self).generation()
    }
    fn try_send(&mut self, b: &[u8]) -> core::result::Result<bool, Self::Error> {
        (**self).try_send(b)
    }
    fn try_recv(&mut self, b: &mut [u8]) -> core::result::Result<Option<usize>, Self::Error> {
        (**self).try_recv(b)
    }
}
impl<S: Stream + ?Sized> Stream for &mut S {
    type Error = S::Error;
    fn generation(&self) -> Option<u64> {
        (**self).generation()
    }
    fn occupancy(&mut self) -> core::result::Result<Occupancy, Self::Error> {
        (**self).occupancy()
    }
    fn try_read(&mut self, b: &mut [u8]) -> core::result::Result<usize, Self::Error> {
        (**self).try_read(b)
    }
    fn try_write(&mut self, b: &[u8]) -> core::result::Result<usize, Self::Error> {
        (**self).try_write(b)
    }
}
/// The two contiguous spans of a circular-buffer operation. A span
/// crossing the end resumes at zero, with no addition past capacity.
/// Returns None for an invalid cursor, empty ring or excessive length.
pub fn spans(capacity: usize, offset: usize, len: usize) -> Option<[Range<usize>; 2]> {
    if offset >= capacity || len > capacity {
        return None;
    }
    let first = len.min(capacity - offset);
    Some([offset..offset + first, 0..len - first])
}
fn fault(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
/// Bounded control-plane send. Only retry when the endpoint accepted nothing.
pub async fn send<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
    port: &mut P,
    h: &H,
    bytes: &[u8],
    bound: Bound,
) -> Result<()> {
    wait::until(h, Wait::Space, bound, || match port.try_send(bytes) {
        Ok(false) => None,
        Ok(true) => Some(Ok(())),
        Err(e) => Some(Err(fault(e))),
    })
    .await?
}
/// Bounded wait for a single message.
pub async fn recv<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
    port: &mut P,
    h: &H,
    bytes: &mut [u8],
    bound: Bound,
) -> Result<usize> {
    wait::until(h, Wait::Message, bound, || match port.try_recv(bytes) {
        Ok(None) => None,
        Ok(Some(n)) if n <= bytes.len() => Some(Ok(n)),
        Ok(Some(_)) => Some(Err(Error::Device(Fault::Length))),
        Err(e) => Some(Err(fault(e))),
    })
    .await?
}
