//! Qualcomm Bus Access Manager system-mode queues.
//!
//! linux: include/linux/msm-sps.h, sps_check_iovec_flags,
//! include/linux/dma/qcom_bam_dma.h, qce50.c and qcom/bam_dma.c.
//! A consumer pipe reads host memory. A producer fills it. Commands
//! travel on consumer pipes and encode the low 24 bits of a peripheral
//! register address. The caller maps command destinations into the
//! peripheral's DMA domain and retains them until completion.
use crate::{Invalid, Result};
use hw::{Barrier, BusAddr, Hal, Segment, error::BusError};

/// Maximum addressable extent with the four-bit descriptor extension.
pub const LIMIT: u64 = 1 << 36;
/// Bytes per FIFO entry.
pub const DESCRIPTOR_BYTES: usize = 8;
/// Bytes per command element.
pub const COMMAND_BYTES: usize = 16;

/// System-mode direction from the point of view of the peripheral.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Pipe {
    /// Device reads host bytes.
    Consumer,
    /// Device writes host bytes.
    Producer,
}
impl Pipe {
    /// Consumer followed by producer.
    pub const BOTH: [Self; 2] = [Self::Consumer, Self::Producer];
    /// Position in a pair.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

hw::flags! {
    /// SPS descriptor flags in native bit positions. The low nibble
    /// carrying the high address bits is managed by [`Descriptor`].
    pub struct Flags(u16){
        /// Signal processed descriptor.
        INT =15,"SPS_IOVEC_FLAG_INT";
        /// End of transfer.
        EOT=14,"SPS_IOVEC_FLAG_EOT";
        /// End of block.
        EOB=13,"SPS_IOVEC_FLAG_EOB";
        /// Notify when done. Requires EOT or CMD.
        NWD=12,"SPS_IOVEC_FLAG_NWD";
        /// Sequence of command elements.
        CMD=11,"SPS_IOVEC_FLAG_CMD";
        /// Acquire the pipe lock group.
        LOCK=10,"SPS_IOVEC_FLAG_LOCK";
        /// Release the pipe lock group.
        UNLOCK=9,"SPS_IOVEC_FLAG_UNLOCK";
    }
}
impl Flags {
    /// SPS restrictions on hardware flags, excluding immediate commands.
    #[must_use]
    pub const fn valid(self) -> bool {
        let command = self.contains(Self::CMD);
        let eot = self.contains(Self::EOT);
        let group = Self::LOCK.with(Self::UNLOCK);
        self.0.trailing_zeros() >= 9
            && (!self.contains(Self::NWD) || command || eot)
            && !(command && eot)
            && (!self.intersects(group) || command)
            && !self.contains(group)
    }
}

/// Native command element. Construct from an authorized, word-addressable
/// register. The upper byte of the register address is always discarded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    target: u32,
    data: u32,
    mask: u32,
}
impl Command {
    /// Masked write. Use `u32::MAX` to replace all bits.
    #[must_use]
    pub const fn write(addr: u32, value: u32, mask: u32) -> Self {
        Self {
            target: addr & 0x00ff_ffff,
            data: value,
            mask,
        }
    }
    /// Register read to a word-aligned DMA target. Above 32 bits this
    /// requires BAM v1.6 or later with extended addressing enabled.
    #[must_use]
    pub const fn read(addr: u32, dst: BusAddr) -> Option<Self> {
        if dst.0 >= LIMIT || !dst.is_aligned(4) {
            return None;
        }
        Some(Self {
            target: 0x0100_0000 | (addr & 0x00ff_ffff),
            data: dst.0 as u32,
            mask: (dst.0 >> 32) as u32,
        })
    }
    /// Peripheral register in the BAM address window.
    #[must_use]
    pub const fn address(self) -> u32 {
        self.target & 0x00ff_ffff
    }
    /// Readback DMA address for a read.
    #[must_use]
    pub const fn destination(self) -> Option<BusAddr> {
        if self.target >> 24 == 1 {
            Some(BusAddr((self.mask as u64) << 32 | self.data as u64))
        } else {
            None
        }
    }
    /// Data and mask for a write.
    #[must_use]
    pub const fn value(self) -> Option<(u32, u32)> {
        if self.target >> 24 == 0 {
            Some((self.data, self.mask))
        } else {
            None
        }
    }
    /// Little-endian command bytes with the reserved word cleared.
    #[must_use]
    pub const fn encode(self) -> [u8; COMMAND_BYTES] {
        let [addr0, addr1, addr2, addr3] = self.target.to_le_bytes();
        let [data0, data1, data2, data3] = self.data.to_le_bytes();
        let [mask0, mask1, mask2, mask3] = self.mask.to_le_bytes();
        [
            addr0, addr1, addr2, addr3, data0, data1, data2, data3, mask0, mask1, mask2, mask3, 0,
            0, 0, 0,
        ]
    }
    /// Decode a native read or write, rejecting unknown command types.
    #[must_use]
    pub fn decode(bytes: [u8; COMMAND_BYTES]) -> Option<Self> {
        let [
            addr0,
            addr1,
            addr2,
            kind,
            data0,
            data1,
            data2,
            data3,
            mask0,
            mask1,
            mask2,
            mask3,
            0,
            0,
            0,
            0,
        ] = bytes
        else {
            return None;
        };
        let addr = u32::from_le_bytes([addr0, addr1, addr2, 0]);
        let data = u32::from_le_bytes([data0, data1, data2, data3]);
        let mask = u32::from_le_bytes([mask0, mask1, mask2, mask3]);
        match kind {
            0 => Some(Self::write(addr, data, mask)),
            1 => Self::read(addr, BusAddr((u64::from(mask) << 32) | u64::from(data))),
            _ => None,
        }
    }
}

/// One mapped payload fragment or command list.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Descriptor {
    /// Host allocation. Zero bytes are allowed only for a command unlock.
    pub segment: Segment,
    /// Hardware options.
    pub flags: Flags,
}
impl Descriptor {
    /// Empty storage, invalid for submission.
    pub const EMPTY: Self = Self::new(Segment::new(BusAddr(0), 0), Flags::NONE);
    /// Pair the segment and flags. Use [`Self::validate`] before publishing.
    #[must_use]
    pub const fn new(segment: Segment, flags: Flags) -> Self {
        Self { segment, flags }
    }
    /// Validate width, flag combinations, command framing and direction.
    pub fn validate(self, pipe: Pipe) -> Result<()> {
        let n = self.segment.len;
        let addr = self.segment.addr;
        if n > u32::from(u16::MAX) || addr.0 >= LIMIT || self.segment.end() > LIMIT {
            return Err(Invalid::Overflow.into());
        }
        if !self.flags.valid() {
            return Err(Invalid::Descriptor.into());
        }
        if n == 0 && !self.flags.contains(Flags::CMD | Flags::UNLOCK) {
            return Err(Invalid::Empty.into());
        }
        if self.flags.contains(Flags::CMD) {
            if pipe == Pipe::Producer {
                return Err(Invalid::Descriptor.into());
            }
            if !n.is_multiple_of(COMMAND_BYTES as u32) || !addr.is_aligned(4) {
                return Err(Invalid::Alignment.into());
            }
        }
        Ok(())
    }
    /// Eight-byte FIFO entry, placing bits 35:32 in the low flag nibble.
    pub fn encode(self, pipe: Pipe) -> Result<[u8; DESCRIPTOR_BYTES]> {
        self.validate(pipe)?;
        let [addr0, addr1, addr2, addr3, high, ..] = self.segment.addr.0.to_le_bytes();
        let [len0, len1, ..] = self.segment.len.to_le_bytes();
        let [flags0, flags1] = self.flags.0.to_le_bytes();
        Ok([
            addr0,
            addr1,
            addr2,
            addr3,
            len0,
            len1,
            flags0 | high,
            flags1,
        ])
    }
    /// Read a raw FIFO entry. Producer writeback can report a zero byte
    /// count. Check against the original submission before using it.
    #[must_use]
    pub const fn decode(
        [addr0, addr1, addr2, addr3, len0, len1, flags0, flags1]: [u8; DESCRIPTOR_BYTES],
    ) -> Self {
        let addr = BusAddr(u64::from_le_bytes([
            addr0,
            addr1,
            addr2,
            addr3,
            flags0 & 15,
            0,
            0,
            0,
        ]));
        let n = u32::from_le_bytes([len0, len1, 0, 0]);
        Self::new(
            Segment::new(addr, n),
            Flags(u16::from_le_bytes([flags0 & 0xf0, flags1])),
        )
    }
}

/// Required FIFO entries for a list of data segments. Reject zero
/// lengths, bus wrap, empty lists and unsupported split limits.
pub fn scatter_len(src: &[Segment], max: u16) -> Result<usize> {
    if max == 0 || src.is_empty() {
        return Err(Invalid::Empty.into());
    }
    let mut count = 0usize;
    for s in src {
        if s.is_empty() {
            return Err(Invalid::Empty.into());
        }
        if s.addr.0 >= LIMIT || s.end() > LIMIT {
            return Err(Invalid::Overflow.into());
        }
        let fragments = s.len.div_ceil(u32::from(max));
        count = count
            .checked_add(fragments as usize)
            .ok_or(Invalid::Overflow)?;
    }
    Ok(count)
}
/// Split a data scatter list at `max` bytes, putting `last` only on
/// the final fragment. Returns the number of entries. The destination
/// is unchanged on validation or capacity errors.
pub fn scatter(src: &[Segment], max: u16, last: Flags, dst: &mut [Descriptor]) -> Result<usize> {
    if !last.valid() || last.contains(Flags::CMD) {
        return Err(Invalid::Descriptor.into());
    }
    let n = scatter_len(src, max)?;
    let output = dst.get_mut(..n).ok_or(Invalid::Capacity)?;
    let mut index = 0;
    for &s in src {
        let mut offset = 0;
        while offset < s.len {
            let len = (s.len - offset).min(u32::from(max));
            let part = Segment::new(s.addr.offset(u64::from(offset)), len);
            output[index] = Descriptor::new(part, if index + 1 == n { last } else { Flags::NONE });
            index += 1;
            offset += len;
        }
    }
    Ok(n)
}

/// One retired descriptor in original FIFO order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Original request, including the full posted capacity.
    pub descriptor: Descriptor,
    /// Bytes actually transferred. May be short on the producer.
    pub bytes: u16,
    /// Completed descriptor flags including hardware EOT.
    pub flags: Flags,
}

/// Independently queued pair of system-mode pipes.
///
/// The caller owns and synchronizes payloads and command memory. On
/// error or cancellation keep mappings pinned until the engine stops
/// successfully or is isolated externally. A provider owns descriptor
/// storage, its thresholds, address width policy and interrupt routing.
/// Every submitted descriptor returns once, in order within its pipe.
/// Stopping the engine cancels and discards all outstanding completions.
pub trait Engine {
    /// Provider error.
    type Error: BusError;
    /// Activate the assigned pair.
    fn start<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Remaining descriptor slots. Returns zero when inactive.
    fn free(&self, pipe: Pipe) -> usize;
    /// Publish a complete batch in one pipe. Metadata is copied.
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        pipe: Pipe,
        descriptors: &[Descriptor],
    ) -> core::result::Result<(), Self::Error>;
    /// Take at most one completion. A successful result returns payload
    /// ownership for that entry. Synchronize before CPU use.
    fn poll<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        pipe: Pipe,
    ) -> core::result::Result<Option<Completion>, Self::Error>;
    /// Cancel all remaining work and confirm the engine is quiescent.
    fn stop<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
impl<E: Engine + ?Sized> Engine for &mut E {
    type Error = E::Error;
    fn start<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).start(h)
    }
    fn free(&self, pipe: Pipe) -> usize {
        (**self).free(pipe)
    }
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        pipe: Pipe,
        descriptors: &[Descriptor],
    ) -> core::result::Result<(), Self::Error> {
        (**self).submit(b, pipe, descriptors)
    }
    fn poll<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        pipe: Pipe,
    ) -> core::result::Result<Option<Completion>, Self::Error> {
        (**self).poll(b, pipe)
    }
    fn stop<H: Hal + ?Sized>(
        &mut self,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>> {
        (**self).stop(h)
    }
}
