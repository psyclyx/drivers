//! DMAengine request shapes and asynchronous channel interface.
//!
//! ## Layers
//!
//! [`Transfer`] describes a memory copy, peripheral scatter list or
//! cyclic transaction. [`Cyclic`] translates a hardware cursor into
//! period boundaries. A [`Channel`] implementation performs the actual
//! programming and hardware waits. [`Finite`] exposes several leased
//! channels of one engine to simultaneous peripheral transfers. [`gpi`] pairs a QUP transmit and
//! receive channel for a single serial transaction. [`bam`] provides
//! independently queued producer and consumer pipes and command elements.
//!
//! ## Who owns what
//!
//! The platform assigns request lines and channels, maps every
//! [`hw::Segment`] and peripheral address, and synchronizes payloads
//! for the correct DMA direction. The DMA controller owns descriptor
//! memory, submission fences and completion interrupts. A client only
//! lends its scatter list during submission.
//!
//! ## Concurrency contract
//!
//! Serialize operations on a channel. Keep mappings pinned through
//! completion or a successful stop. A cyclic interrupt may coalesce
//! several periods. Sample the position before a full revolution and
//! refill only previously completed periods, allowing for prefetch.
//!
//! ## Lifecycle
//!
//! Acquire a provider-specific channel and bind the peripheral request.
//! Start only on an idle channel. Drive provider interrupts externally.
//! Stop before releasing the channel or its mappings, including after a
//! failed or interrupted submission whose hardware state is uncertain.
//!
//! linux: `include/linux/dmaengine.h`, dma_slave_config,
//! dmaengine_prep_slave_sg, dmaengine_prep_dma_cyclic and dma_async_tx_descriptor.
#![no_std]
#![forbid(unsafe_code)]
use core::future::Future;
use hw::{BusAddr, Hal, Kind, Segment};
pub mod bam;
pub mod gpi;
mod payload;
pub use payload::Payloads;
#[cfg(kani)]
mod proofs;
/// Diagnostic label.
pub const DEVICE: &str = "dma";

hw::errors! {
    /// Invalid request geometry.
    pub enum Invalid{
        /// Zero bytes or zero entries.
        Empty=>"empty DMA transfer",
        /// Unsupported FIFO geometry.
        Peripheral=>"invalid DMA FIFO width or burst",
        /// A bus interval would wrap.
        Overflow=>"DMA address overflow",
        /// Address or byte count incompatible with the FIFO access width.
        Alignment=>"misaligned DMA transfer",
        /// Source and destination overlap.
        Overlap=>"overlapping DMA ranges",
        /// The cyclic period is zero or does not divide the ring.
        Period=>"invalid cyclic DMA period",
        /// Sampled bus address is outside the ring.
        Position=>"invalid cyclic DMA position",
        /// Invalid BAM pipe, command or flags.
        Descriptor=>"invalid BAM descriptor",
        /// Insufficient scatter list output capacity.
        Capacity=>"insufficient DMA descriptor capacity",
    }
}

/// Direction of data across a peripheral interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Controller reads memory and writes a FIFO.
    ToDevice,
    /// Controller reads a FIFO and writes memory.
    FromDevice,
}
/// Fixed address endpoint. The channel carries its request routing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peripheral {
    /// Bus address of the FIFO.
    pub addr: BusAddr,
    /// Transfer width in bytes. Must be a power of two.
    pub width: u8,
    /// Maximum transfers per request.
    pub burst: u8,
}
impl Peripheral {
    /// The number of bytes in a full request.
    #[must_use]
    pub const fn burst_bytes(self) -> u32 {
        (self.width as u32) * (self.burst as u32)
    }
    /// Validate a fixed-width memory to peripheral mapping.
    pub fn validate(self, buffer: Segment) -> Result<()> {
        if !self.width.is_power_of_two() || self.burst == 0 {
            return Err(Invalid::Peripheral.into());
        }
        let w = u64::from(self.width);
        let fifo = Segment::new(self.addr, u32::from(self.width));
        if !self.addr.is_aligned(w)
            || !buffer.addr.is_aligned(w)
            || !buffer.len.is_multiple_of(u32::from(self.width))
        {
            return Err(Invalid::Alignment.into());
        }
        distinct(fifo, buffer)
    }
}

/// A contiguous repeating payload with one completion event per period.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cyclic {
    /// Complete mapped ring.
    pub buffer: Segment,
    /// Bytes per period.
    pub period: u32,
}
impl Cyclic {
    /// Check the ring and return the number of periods.
    pub fn periods(self) -> Result<u32> {
        end(self.buffer)?;
        if self.period == 0 || !self.buffer.len.is_multiple_of(self.period) {
            return Err(Invalid::Period.into());
        }
        Ok(self.buffer.len / self.period)
    }
    /// Normalize a current memory-side address to a byte offset. A
    /// cursor exactly one past the last byte wraps to zero.
    pub fn offset(self, current: BusAddr) -> Result<u32> {
        let end = end(self.buffer)?;
        if current.0 == end {
            return Ok(0);
        }
        if !(self.buffer.addr.0..end).contains(&current.0) {
            return Err(Invalid::Position.into());
        }
        u32::try_from(current.0 - self.buffer.addr.0).map_err(|_| Invalid::Position.into())
    }
    /// Last complete period at a sampled hardware cursor. Only call
    /// after a completion. At least two periods are needed for a refill
    /// that can run concurrently with the next transfer.
    pub fn completed(self, current: BusAddr) -> Result<Segment> {
        let n = self.periods()?;
        let active = self.offset(current)? / self.period;
        let previous = if active == 0 { n - 1 } else { active - 1 };
        Ok(Segment::new(
            self.buffer.addr.offset(u64::from(previous * self.period)),
            self.period,
        ))
    }
}

fn end(segment: Segment) -> Result<u64> {
    if segment.len == 0 {
        return Err(Invalid::Empty.into());
    }
    segment
        .addr
        .0
        .checked_add(u64::from(segment.len))
        .ok_or_else(|| Invalid::Overflow.into())
}
fn distinct(a: Segment, b: Segment) -> Result<()> {
    let a_end = end(a)?;
    let b_end = end(b)?;
    if a.addr.0 < b_end && b.addr.0 < a_end {
        return Err(Invalid::Overlap.into());
    }
    Ok(())
}

/// One submission. Caller-owned payload mappings outlive the request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transfer<'a> {
    /// Copy the entire source into a disjoint region of the same size.
    Copy {
        /// Incrementing source.
        source: Segment,
        /// First byte of the incrementing destination.
        destination: BusAddr,
    },
    /// Transfer a nonempty scatter list to or from one FIFO.
    Scatter {
        /// Which endpoint supplies data.
        direction: Direction,
        /// Fixed address endpoint.
        peripheral: Peripheral,
        /// Already mapped, ordered memory segments.
        segments: &'a [Segment],
    },
    /// Transfer one ring repeatedly until stopped.
    Cyclic {
        /// Which endpoint supplies data.
        direction: Direction,
        /// Fixed address endpoint.
        peripheral: Peripheral,
        /// Repeating memory segment.
        ring: Cyclic,
    },
}
impl Transfer<'_> {
    /// Validate all intervals before submission. Return the total bytes
    /// in a single pass. Provider-specific restrictions are additional.
    pub fn validate(self) -> Result<u64> {
        match self {
            Self::Copy {
                source,
                destination,
            } => {
                distinct(source, Segment::new(destination, source.len))?;
                Ok(u64::from(source.len))
            }
            Self::Scatter {
                peripheral,
                segments,
                ..
            } => {
                if segments.is_empty() {
                    return Err(Invalid::Empty.into());
                }
                let mut total = 0u64;
                for &s in segments {
                    peripheral.validate(s)?;
                    total = total
                        .checked_add(u64::from(s.len))
                        .ok_or(Invalid::Overflow)?;
                }
                Ok(total)
            }
            Self::Cyclic {
                peripheral, ring, ..
            } => {
                ring.periods()?;
                peripheral.validate(ring.buffer)?;
                if !ring.period.is_multiple_of(u32::from(peripheral.width)) {
                    return Err(Invalid::Alignment.into());
                }
                Ok(u64::from(ring.buffer.len))
            }
        }
    }
}

/// Provider-specific error retaining a portable category.
pub trait ChannelError: core::fmt::Debug + Copy + Eq {
    /// Cross-driver category.
    fn kind(&self) -> Kind;
}
impl<V: hw::error::Vocabulary> ChannelError for hw::Error<V> {
    fn kind(&self) -> Kind {
        hw::Error::kind(self)
    }
}
impl ChannelError for Kind {
    fn kind(&self) -> Kind {
        *self
    }
}

/// Bound hardware request line and controller channel.
pub trait Channel {
    /// Underlying provider error.
    type Error: ChannelError;
    /// Submit an entire request to an idle channel. Returns after
    /// starting the engine. Observe completion via the provider.
    fn start<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        transfer: Transfer<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Convenience for a repeating stream.
    fn start_cyclic<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        direction: Direction,
        peripheral: Peripheral,
        ring: Cyclic,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        self.start(
            h,
            Transfer::Cyclic {
                direction,
                peripheral,
                ring,
            },
        )
    }
    /// Halt the engine and wait until no further accesses are possible.
    /// Stopping an idle channel is harmless.
    fn stop<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Memory-side cursor of a running transaction. For a memory copy
    /// return the source cursor.
    fn position(&self) -> core::result::Result<BusAddr, Self::Error>;
}
impl<C: Channel + ?Sized> Channel for &mut C {
    type Error = C::Error;
    fn start<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        transfer: Transfer<'_>,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).start(h, transfer)
    }
    fn stop<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).stop(h)
    }
    fn position(&self) -> core::result::Result<BusAddr, Self::Error> {
        (**self).position()
    }
}

/// A bank of channels reserved for finite peripheral transfers.
///
/// Channels can be active concurrently. Serialize engine access and
/// poll only the requested lease. Never use a separate interrupt path
/// to acknowledge the same event. Each successful or interrupted start
/// requires [Self::halt], including after completion. This gives a
/// peripheral driver one recovery path for partial or cancelled setup.
/// Synchronize payloads for the device before start, then for the CPU
/// after observing completion or a successful halt.
pub trait Finite {
    /// Stable channel lease supplied by the platform.
    type Id: Copy + Eq;
    /// Provider-specific fault.
    type Error: ChannelError;
    /// Check that a lease is valid and available, without changing it.
    fn idle(&self, id: Self::Id) -> core::result::Result<bool, Self::Error>;
    /// Program one transfer, publishing the payload and instructions.
    fn queue<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        id: Self::Id,
        direction: Direction,
        peripheral: Peripheral,
        buffer: Segment,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Consume this channel's completion once, with a DMA read fence
    /// on success. Return false while waiting. Leave other events pending.
    fn poll(
        &mut self,
        h: &(impl hw::Barrier + hw::Diag + ?Sized),
        id: Self::Id,
    ) -> core::result::Result<bool, Self::Error>;
    /// Idempotent. Successful return guarantees DMA has stopped.
    fn halt<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        id: Self::Id,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
impl<E: Finite + ?Sized> Finite for &mut E {
    type Id = E::Id;
    type Error = E::Error;
    fn idle(&self, id: Self::Id) -> core::result::Result<bool, Self::Error> {
        (**self).idle(id)
    }
    fn queue<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        id: Self::Id,
        direction: Direction,
        peripheral: Peripheral,
        buffer: Segment,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).queue(h, id, direction, peripheral, buffer)
    }
    fn poll(
        &mut self,
        h: &(impl hw::Barrier + hw::Diag + ?Sized),
        id: Self::Id,
    ) -> core::result::Result<bool, Self::Error> {
        (**self).poll(h, id)
    }
    fn halt<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        id: Self::Id,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).halt(h, id)
    }
}
