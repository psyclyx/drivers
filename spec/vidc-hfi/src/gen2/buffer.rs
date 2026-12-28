use crate::{Error, Result};

/// Role of a buffer, `enum hfi_buffer_type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Kind {
    /// Compressed stream.
    Bitstream = 1,
    /// Picture.
    Raw = 2,
    /// Metadata records.
    Metadata = 3,
    /// System cache slice.
    Subcache = 4,
    /// Intra block copy reference.
    Partial = 5,
    /// Reference picture.
    Dpb = 6,
    /// Entropy-decoded stream.
    Bin = 7,
    /// Line buffers.
    Line = 8,
    /// Rate-control state.
    Arp = 9,
    /// Motion vectors.
    Comv = 10,
    /// Command lists.
    NonComv = 11,
    /// Persistent state.
    Persist = 12,
    /// Scaled input.
    Vpss = 13,
}
impl Kind {
    pub(crate) const fn from_raw(raw: u32) -> Result<Self> {
        Ok(match raw {
            1 => Self::Bitstream,
            2 => Self::Raw,
            3 => Self::Metadata,
            4 => Self::Subcache,
            5 => Self::Partial,
            6 => Self::Dpb,
            7 => Self::Bin,
            8 => Self::Line,
            9 => Self::Arp,
            10 => Self::Comv,
            11 => Self::NonComv,
            12 => Self::Persist,
            13 => Self::Vpss,
            _ => return Err(Error::Unknown),
        })
    }
}

/// One buffer handed over or returned, `struct hfi_buffer`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer {
    /// Role.
    pub kind: Kind,
    /// Slot number chosen by the host.
    pub index: u32,
    /// Device address of the allocation.
    pub address: u64,
    /// Offset of this buffer inside the allocation.
    pub offset: u32,
    /// Capacity in bytes.
    pub size: u32,
    /// First payload byte.
    pub start: u32,
    /// Payload bytes.
    pub bytes: u32,
    /// Opaque tag returned with the matching picture.
    pub timestamp: u64,
    /// `buffer_host` or `buffer_firmware` bits.
    pub flags: u32,
    /// Role within a metadata or cache buffer.
    pub subtype: u32,
}
impl Buffer {
    /// Encoded length in words.
    pub const WORDS: usize = 16;
    /// An empty buffer.
    pub const fn new(kind: Kind, index: u32, address: u64, size: u32) -> Self {
        Self {
            kind,
            index,
            address,
            offset: 0,
            size,
            start: 0,
            bytes: 0,
            timestamp: 0,
            flags: 0,
            subtype: 0,
        }
    }
    /// Add an offset and a length to the payload description.
    pub const fn payload(mut self, start: u32, bytes: u32) -> Self {
        self.start = start;
        self.bytes = bytes;
        self
    }
    /// Payload lies inside the buffer.
    pub const fn valid(&self) -> bool {
        self.start <= self.size && self.bytes <= self.size - self.start
    }
    /// Payload words.
    pub const fn encode(&self) -> [u32; Self::WORDS] {
        [
            self.kind as u32,
            self.index,
            self.address as u32,
            (self.address >> 32) as u32,
            self.offset,
            self.size,
            self.start,
            self.bytes,
            self.timestamp as u32,
            (self.timestamp >> 32) as u32,
            self.flags,
            self.subtype,
            0,
            0,
            0,
            0,
        ]
    }
    /// Read payload words. The caller still compares address and range with
    /// the buffer it owns.
    pub const fn decode(words: &[u32]) -> Result<Self> {
        if words.len() < Self::WORDS {
            return Err(Error::Length);
        }
        let kind = match Kind::from_raw(words[0]) {
            Ok(kind) => kind,
            Err(error) => return Err(error),
        };
        Ok(Self {
            kind,
            index: words[1],
            address: words[2] as u64 | (words[3] as u64) << 32,
            offset: words[4],
            size: words[5],
            start: words[6],
            bytes: words[7],
            timestamp: words[8] as u64 | (words[9] as u64) << 32,
            flags: words[10],
            subtype: words[11],
        })
    }
}
