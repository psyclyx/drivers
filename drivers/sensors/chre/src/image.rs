//! Caller-owned nanoapp header and fragmented transfer.
//! build/build_template.mk, host/common/fragmented_load_transaction.cc.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    error::{FRAGMENT, LENGTH, STATE},
    wire::{Load, LoadResult},
};
use hw::ByteSource;

/// Version-one header length.
pub const HEADER: usize = 40;
/// Version-one NANO magic bytes.
pub const MAGIC: u32 = 0x4f4e_414e;
/// Signed image flag.
pub const SIGNED: u32 = 1;
/// Encrypted image flag.
pub const ENCRYPTED: u32 = 2;
/// Capable of running from tightly coupled memory.
pub const TCM: u32 = 4;
/// Fragment size selected by a default AOSP host with 32 KiB transport packets.
pub const DEFAULT_FRAGMENT: usize = 30 * 1024;

/// Metadata from a nanoapp header. This is a structural decoder. The
/// platform owns authorization and firmware validation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Application ID.
    pub app: u64,
    /// Application version.
    pub version: u32,
    /// Image flags.
    pub flags: u32,
    /// Hardware hub type.
    pub hardware: u64,
    /// Required CHRE API, major and minor in the upper two bytes.
    pub target_api: u32,
}
impl Header {
    /// Parse the 40-byte standard header from the beginning of a buffer.
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < HEADER || data.u32_at(4) != MAGIC {
            return Err(Error::Invalid(Invalid::Header));
        }
        let version = data.u32_at(0);
        if version != 1 {
            return Err(Error::Unsupported(Unsupported::Header(version)));
        }
        Ok(Self {
            app: data.u64_at(8),
            version: data.u32_at(16),
            flags: data.u32_at(20),
            hardware: data.u64_at(24),
            target_api: u32::from(data[32]) << 24 | u32::from(data[33]) << 16,
        })
    }
}
/// An externally supplied image without a header in its binary field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image<'a> {
    /// Standard header or metadata from the platform.
    pub header: Header,
    /// All bytes to transmit, excluding the header.
    pub bytes: &'a [u8],
}
impl<'a> Image<'a> {
    /// Split a contiguous header and binary.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let header = Header::parse(data)?;
        if data.len() == HEADER {
            return Err(LENGTH);
        }
        Ok(Self {
            header,
            bytes: &data[HEADER..],
        })
    }
}
/// One application load. The cursor advances only after acknowledgement
/// of both the transaction ID and the exact fragment number.
#[derive(Debug)]
#[must_use]
pub struct Loader<'a> {
    image: Image<'a>,
    pub(crate) binding: Option<crate::Binding>,
    transaction: u32,
    size: usize,
    offset: usize,
    fragment: u32,
    early: bool,
    failed: bool,
}
impl<'a> Loader<'a> {
    /// Largest eight-byte multiple fitting the worst-case first fragment
    /// emitted by this codec. The 104 reserved bytes cover both tables,
    /// local vtables, the binary vector prefix, root offset and alignment.
    pub const fn capacity(mtu: usize) -> usize {
        mtu.saturating_sub(104) & !7
    }
    /// Start at fragment one. Select a transfer size no larger than
    /// [`Self::capacity`] for the transport. Early acknowledgement covers
    /// placement of the last fragment before linking and startup.
    pub fn new(image: Image<'a>, transaction: u32, size: usize, early: bool) -> Result<Self> {
        if image.bytes.is_empty() || image.bytes.len() > u32::MAX as usize || size == 0 {
            return Err(LENGTH);
        }
        Ok(Self {
            image,
            binding: None,
            transaction,
            size,
            offset: 0,
            fragment: 1,
            early,
            failed: false,
        })
    }
    /// Total acknowledged binary bytes so far.
    pub const fn offset(&self) -> usize {
        self.offset
    }
    /// Whether the final fragment was accepted.
    pub const fn complete(&self) -> bool {
        self.offset == self.image.bytes.len()
    }
    /// Whether the hub rejected the transfer.
    pub const fn failed(&self) -> bool {
        self.failed
    }
    /// Next request, preserving the same bytes until acknowledged.
    pub fn request(&self) -> Option<Load<'a>> {
        if self.complete() || self.failed {
            return None;
        }
        let rest = &self.image.bytes[self.offset..];
        let binary = &rest[..rest.len().min(self.size)];
        let h = self.image.header;
        let first = self.fragment == 1;
        Some(Load {
            transaction: self.transaction,
            app: h.app,
            binary,
            fragment: self.fragment,
            early: self.early,
            file: None,
            version: if first { h.version } else { 0 },
            flags: if first { h.flags } else { 0 },
            target_api: if first { h.target_api } else { 0 },
            total: if first {
                self.image.bytes.len() as u32
            } else {
                0
            },
        })
    }
    /// Confirm this fragment. A mismatched response leaves progress intact.
    pub fn accept(&mut self, reply: LoadResult) -> Result<()> {
        let current = self.request().ok_or(STATE)?;
        if current.transaction != reply.transaction || current.fragment != reply.fragment {
            return Err(FRAGMENT);
        }
        if !reply.success {
            self.failed = true;
            return Err(Error::Device(Fault::Load(reply.fragment)));
        }
        self.offset += current.binary.len();
        if !self.complete() {
            self.fragment = self.fragment.checked_add(1).ok_or(FRAGMENT)?;
        }
        Ok(())
    }
}
