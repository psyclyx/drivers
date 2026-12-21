//! Trusty calls and memory shared with a secure OS.
//!
//! ## Layers
//!
//! [`Trusty`] separates standard service calls and memory transactions from
//! the monitor conduit, its continuation rules and its private FF-A pages.
//!
//! ## Who owns what
//!
//! The caller pins pages at physical addresses, synchronizes their contents
//! before sharing and retains each returned [`Id`] until successful reclaim.
//! A lend transfers exclusive access. A share permits both endpoints to
//! access data under the service's own ownership protocol.
//!
//! ## Concurrency contract
//!
//! Serialize standard requests. On timeout retry the same [`Request`] to
//! resume any pending operation. Keep the backing memory alive across waits,
//! cancelled futures, transport errors and negative service replies.
//!
//! ## Lifecycle
//!
//! Start the monitor, share buffers, register services, then reverse that
//! order before stopping. The monitor issues all required transition fences.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Barrier, DmaBuffer, Hal, Segment, error::BusError};
#[cfg(kani)]
mod proofs;
/// Current Trusty API, linux: trusty/smcall.h.
pub const CURRENT: u32 = 5;
/// FF-A granule, in bytes.
pub const PAGE: u32 = 4096;
/// A memory object as returned by the transport. Zero can be valid.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id(pub u64);
impl Id {
    /// The pre-v4 log, virtqueue and message ABIs consume an untagged
    /// physical address. The descriptor and scheduler ABIs always use the
    /// full ID. linux: trusty_share_memory_compat.
    pub const fn compat(self, api: u32) -> Self {
        if api < 4 {
            Self(self.0 & 0x0000_ffff_ffff_f000)
        } else {
            self
        }
    }
    /// Low and high halves followed by buffer size in bytes.
    pub const fn args(self, bytes: u32) -> [u32; 3] {
        [self.0 as u32, (self.0 >> 32) as u32, bytes]
    }
}
/// MAIR memory type and cacheability.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub enum Cache {
    /// Device nGnRnE.
    Device,
    /// Device nGnRE.
    Posted,
    /// Normal, non-cacheable.
    Uncached,
    /// Normal, write-back, read allocate.
    WriteBack,
    /// Normal, write-back, read and write allocate.
    Cached,
}

impl Cache {
    /// Both the MAIR byte and the FF-A memory attribute before shareability.
    pub const fn attributes(self) -> (u8, u8) {
        match self {
            Self::Device => (0, 0x10),
            Self::Posted => (4, 0x14),
            Self::Uncached => (0x44, 0x24),
            Self::WriteBack => (0xee, 0x2c),
            Self::Cached => (0xff, 0x2c),
        }
    }
}
/// Memory transaction attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    /// Effective type agreed by both sides.
    pub cache: Cache,
    /// Deny writes by the borrower.
    pub read_only: bool,
    /// Inner shareable.
    pub inner: bool,
    /// Lend exclusively until reclaimed.
    pub lend: bool,
    /// Sender-defined FF-A memory tag.
    pub tag: u64,
}

impl Transfer {
    /// Shared coherent normal memory with read and write permission.
    pub const SHARED: Self = Self {
        cache: Cache::Cached,
        read_only: false,
        inner: true,
        lend: false,
        tag: 0,
    };
}
/// Convert one complete, page-aligned physical buffer into a page list.
#[inline]
pub fn pages(d: &impl DmaBuffer) -> Option<[Segment; 1]> {
    let a = d.bus_addr();
    let n = u32::try_from(d.len()).ok()?;
    (n != 0
        && n.is_multiple_of(PAGE)
        && a.0.is_multiple_of(u64::from(PAGE))
        && a.0.checked_add(u64::from(n)).is_some())
    .then_some([Segment::new(a, n)])
}
/// Trusty standard call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// Register the scheduler priority table.
    Schedule,
    /// Remove the scheduler priority table.
    Unschedule,
    /// Negotiate logging.
    LogVersion,
    /// Register the log buffer.
    LogAdd,
    /// Unregister it.
    LogRemove,
    /// Read the virtio resource table.
    GetDescriptor,
    /// Start virtio.
    Start,
    /// Stop virtio.
    Stop,
    /// Reset the selected virtual device.
    Reset,
    /// Notify a virtqueue using the negotiated ABI.
    Kick,
    /// Run pending interrupt work.
    Nop,
}

/// One service operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Operation to dispatch.
    pub service: Service,
    /// Three parameter words.
    pub args: [u32; 3],
}

impl Request {
    /// A call naming a shared memory object and a byte count.
    pub const fn memory(service: Service, id: Id, bytes: u32) -> Self {
        Self {
            service,
            args: id.args(bytes),
        }
    }
    /// Notify a queue by its device and vring notify IDs.
    pub const fn kick(device: u32, ring: u32) -> Self {
        Self {
            service: Service::Kick,
            args: [device, ring, 0],
        }
    }
    /// Service a pending event.
    pub const NOP: Self = Self {
        service: Service::Nop,
        args: [0; 3],
    };
}
/// Trusted OS transport. Negative service results are returned intact,
/// independently of monitor errors and continuation status.
#[allow(async_fn_in_trait)]
pub trait Trusty {
    /// Transport error.
    type Error: BusError;
    /// Negotiated API version, valid once started.
    fn api(&self) -> u32;
    /// Grant access to complete pages in scatterlist order. Supply physical
    /// addresses and synchronize data before this call.
    fn share<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        segments: &[Segment],
        transfer: Transfer,
    ) -> Result<Id, Self::Error>;
    /// After a failed share, whether the caller must quarantine the
    /// pages until platform recovery. An implementation can return
    /// false if it can establish that no ownership change took place.
    fn grant_uncertain(&self) -> bool {
        true
    }
    /// Recover access after firmware has stopped using the object.
    fn reclaim<H: Barrier + ?Sized>(&mut self, h: &H, id: Id) -> Result<(), Self::Error>;
    /// Request currently being resumed, if any.
    fn pending(&self) -> Option<Request>;
    /// Synchronous notification attempt for a virtqueue. A deferred
    /// notification returns `None`. Retry the same IDs from a worker
    /// or use [`Self::call`] with [`Request::kick`] to await completion.
    fn try_notify<H: Barrier + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        device: u32,
        ring: u32,
    ) -> Result<Option<i32>, Self::Error>;
    /// Dispatch a service request or resume that request if interrupted.
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: Request) -> Result<i32, Self::Error>;
}
