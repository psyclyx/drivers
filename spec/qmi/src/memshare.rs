//! Dynamic heap memory service version one.
//!
//! The Linux generic service uses one contiguous region per request.
//! The wire format permits up to 64 packed address and length pairs.
//! A parsed address conveys no authority to map, grant or free memory.
//!
//! linux: drivers/soc/qcom/memshare/heap_mem_ext_v01.c,
//! heap_mem_ext_v01.h and msm_memshare.h.
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// Memory sharing service ID.
pub const SERVICE: u32 = 0x34;
/// Service version.
pub const VERSION: u8 = 1;
/// Linux service instance.
pub const INSTANCE: u32 = 1;
/// Generic allocation.
pub const ALLOCATE: u16 = 0x22;
/// Generic release.
pub const FREE: u16 = 0x23;
/// Query the configured maximum.
pub const QUERY: u16 = 0x24;
/// Address entries in a maximum-sized request.
pub const BLOCKS: usize = 64;
/// Largest generic free request including QMI header.
pub const MAX_REQUEST: usize = crate::HEADER + 4 + BLOCKS * 12 + 14;
/// Largest generic allocation response including QMI header.
pub const MAX_RESPONSE: usize = crate::HEADER + 7 + 7 + 4 + BLOCKS * 12;
/// Largest allocation response containing a single contiguous block.
pub const SINGLE_RESPONSE: usize = crate::HEADER + 7 + 7 + 4 + 12;

/// Heap requester.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Processor {
    /// Modem subsystem.
    Modem = 0,
    /// Audio DSP.
    Audio = 1,
    /// Wireless subsystem.
    Wireless = 2,
}

impl Processor {
    /// Decode a processor identifier.
    pub const fn parse(raw: u32, tag: u8) -> ServiceResult<Self> {
        match raw {
            0 => Ok(Self::Modem),
            1 => Ok(Self::Audio),
            2 => Ok(Self::Wireless),
            _ => Err(ServiceError::Value(tag)),
        }
    }
}
/// Power-of-two alignment, from two bytes through four KiB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alignment(u8);
impl Alignment {
    /// Decode the zero-based QMI enumeration.
    pub const fn parse(raw: u32) -> ServiceResult<Self> {
        if raw <= 11 {
            Ok(Self(raw as u8))
        } else {
            Err(ServiceError::Value(0x11))
        }
    }
    /// Convert an alignment in bytes.
    pub const fn new(bytes: u32) -> Option<Self> {
        if bytes >= 2 && bytes <= 4096 && bytes.is_power_of_two() {
            Some(Self((bytes.trailing_zeros() - 1) as u8))
        } else {
            None
        }
    }
    /// Requested alignment in bytes.
    pub const fn bytes(self) -> u32 {
        2 << self.0
    }
    /// Raw wire value.
    pub const fn raw(self) -> u32 {
        self.0 as u32
    }
}
/// One packed region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    /// Physical base.
    pub address: u64,
    /// Number of visible bytes.
    pub bytes: u32,
}

impl Block {
    /// End of a nonempty, nonwrapping extent.
    pub const fn end(self) -> Option<u64> {
        if self.bytes == 0 {
            None
        } else {
            self.address.checked_add(self.bytes as u64)
        }
    }
    fn decode(raw: &[u8]) -> Option<Self> {
        let (address, bytes) = raw.split_at_checked(8)?;
        Some(Self {
            address: u64::from_le_bytes(address.try_into().ok()?),
            bytes: u32::from_le_bytes(bytes.try_into().ok()?),
        })
    }
}
#[derive(Clone, Copy, Debug)]
enum Source<'a> {
    Packed(&'a [u8]),
    List(&'a [Block]),
}
/// Validated bounded array of packed region descriptors.
#[derive(Clone, Copy, Debug)]
pub struct Blocks<'a>(Source<'a>);
impl<'a> Blocks<'a> {
    /// Borrow typed descriptors without intermediate packing.
    pub fn new(entries: &'a [Block]) -> ServiceResult<Self> {
        if entries.len() > BLOCKS {
            return Err(ServiceError::Value(1));
        }
        Ok(Self(Source::List(entries)))
    }
    fn parse(value: &'a [u8], tag: u8) -> ServiceResult<Self> {
        Ok(Self(Source::Packed(service::counted(
            value,
            tag,
            BLOCKS as u8,
            12,
        )?)))
    }
    /// Number of descriptors.
    pub const fn len(self) -> usize {
        match self.0 {
            Source::List(v) => v.len(),
            Source::Packed(v) => v.len() / 12,
        }
    }
    /// Whether this array has no descriptors.
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Decode a single descriptor.
    pub fn get(self, index: usize) -> Option<Block> {
        match self.0 {
            Source::List(v) => v.get(index).copied(),
            Source::Packed(v) => Block::decode(v.as_chunks::<12>().0.get(index)?),
        }
    }
    /// Iterate borrowed descriptors in wire order.
    pub fn iter(self) -> impl Iterator<Item = Block> + 'a {
        (0..self.len()).filter_map(move |i| self.get(i))
    }
    fn write(self, w: &mut Builder<'_>, tag: u8) -> ServiceResult<()> {
        let value = service::reserve_array(w, tag, BLOCKS as u8, 12, self.len())?;
        for (out, b) in value.as_chunks_mut::<12>().0.iter_mut().zip(self.iter()) {
            out[..8].copy_from_slice(&b.address.to_le_bytes());
            out[8..].copy_from_slice(&b.bytes.to_le_bytes());
        }
        Ok(())
    }
}
impl PartialEq for Blocks<'_> {
    fn eq(&self, other: &Self) -> bool {
        self.iter().eq(other.iter())
    }
}
impl Eq for Blocks<'_> {}
/// Client identity within one processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    /// Client identifier.
    pub client: u32,
    /// Requesting processor.
    pub processor: Processor,
}

/// Generic allocation request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Allocate {
    /// Requested bytes.
    pub bytes: u32,
    /// Client key.
    pub key: Key,
    /// Client sequence for the reply.
    pub sequence: u32,
    /// Contiguous allocation preference.
    pub contiguous: Option<bool>,
    /// Minimum block alignment.
    pub alignment: Option<Alignment>,
}

/// Generic release request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Release<'a> {
    /// Allocated address descriptors.
    pub blocks: Blocks<'a>,
    /// Optional client.
    pub client: Option<u32>,
    /// Optional requesting processor.
    pub processor: Option<Processor>,
}

/// Maximum-size query.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Query {
    /// Client identifier.
    pub client: u32,
    /// Optional requesting processor.
    pub processor: Option<Processor>,
}

/// One generic heap operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    /// Allocate a region.
    Allocate(Allocate),
    /// Release one or more descriptors.
    Free(Release<'a>),
    /// Query capacity.
    Query(Query),
}

fn processor(msg: Message<'_>, tag: u8) -> ServiceResult<Option<Processor>> {
    msg.optional_u32(tag)?
        .map(|v| Processor::parse(v, tag))
        .transpose()
}
impl<'a> Request<'a> {
    /// Message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Allocate(_) => ALLOCATE,
            Self::Free(_) => FREE,
            Self::Query(_) => QUERY,
        }
    }
    /// Encode a complete request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Allocate(r) => {
                w.u32(1, r.bytes)?;
                w.u32(2, r.key.client)?;
                w.u32(3, r.key.processor as u32)?;
                w.u32(4, r.sequence)?;
                if let Some(v) = r.contiguous {
                    w.u8(0x10, u8::from(v))?;
                }
                if let Some(v) = r.alignment {
                    w.u32(0x11, v.raw())?;
                }
            }
            Self::Free(r) => {
                r.blocks.write(&mut w, 1)?;
                if let Some(v) = r.client {
                    w.u32(0x10, v)?;
                }
                if let Some(v) = r.processor {
                    w.u32(0x11, v as u32)?;
                }
            }
            Self::Query(r) => {
                w.u32(1, r.client)?;
                if let Some(v) = r.processor {
                    w.u32(0x10, v as u32)?;
                }
            }
        }
        Ok(w.finish()?)
    }
    /// Validate a received request, retaining references to address lists.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        match msg.header.id {
            ALLOCATE => {
                msg.validate(&[1, 2, 3, 4], &[0x10, 0x11])?;
                Ok(Self::Allocate(Allocate {
                    bytes: msg.u32(1)?,
                    key: Key {
                        client: msg.u32(2)?,
                        processor: Processor::parse(msg.u32(3)?, 3)?,
                    },
                    sequence: msg.u32(4)?,
                    contiguous: msg
                        .optional_u8(0x10)?
                        .map(|v| service::boolean(v, 0x10))
                        .transpose()?,
                    alignment: msg.optional_u32(0x11)?.map(Alignment::parse).transpose()?,
                }))
            }
            FREE => {
                msg.validate(&[1], &[0x10, 0x11])?;
                Ok(Self::Free(Release {
                    blocks: Blocks::parse(msg.bytes(1)?, 1)?,
                    client: msg.optional_u32(0x10)?,
                    processor: processor(msg, 0x11)?,
                }))
            }
            QUERY => {
                msg.validate(&[1], &[0x10])?;
                Ok(Self::Query(Query {
                    client: msg.u32(1)?,
                    processor: processor(msg, 0x10)?,
                }))
            }
            _ => Err(ServiceError::Unexpected(msg.header)),
        }
    }
}
/// Generic allocation response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Allocation<'a> {
    /// Service status.
    pub status: Status,
    /// Echoed client sequence.
    pub sequence: Option<u32>,
    /// Allocated descriptors.
    pub blocks: Option<Blocks<'a>>,
}

/// Size query response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capacity {
    /// Service status.
    pub status: Status,
    /// Configured maximum size.
    pub bytes: Option<u32>,
}

/// One generic heap response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response<'a> {
    /// Allocation result.
    Allocation(Allocation<'a>),
    /// Release result.
    Free(Status),
    /// Configured capacity.
    Capacity(Capacity),
}

impl<'a> Response<'a> {
    /// Message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Allocation(_) => ALLOCATE,
            Self::Free(_) => FREE,
            Self::Capacity(_) => QUERY,
        }
    }
    /// Extract common status.
    pub const fn status(self) -> Status {
        match self {
            Self::Allocation(r) => r.status,
            Self::Free(v) => v,
            Self::Capacity(r) => r.status,
        }
    }
    /// Encode a response to a matching request.
    pub fn write(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        if request.kind != Kind::Request || request.id != self.id() {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(self.status())?;
        match self {
            Self::Allocation(r) => {
                if let Some(v) = r.sequence {
                    w.u32(0x10, v)?;
                }
                if let Some(v) = r.blocks {
                    v.write(&mut w, 0x11)?;
                }
            }
            Self::Capacity(r) => {
                if let Some(v) = r.bytes {
                    w.u32(0x10, v)?;
                }
            }
            Self::Free(_) => {}
        }
        Ok(w.finish()?)
    }
    /// Validate and decode a response.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, msg.header.id)?;
        match msg.header.id {
            ALLOCATE => {
                msg.validate(&[RESPONSE], &[0x10, 0x11])?;
                Ok(Self::Allocation(Allocation {
                    status: msg.status()?,
                    sequence: msg.optional_u32(0x10)?,
                    blocks: msg.get(0x11)?.map(|v| Blocks::parse(v, 0x11)).transpose()?,
                }))
            }
            FREE => {
                msg.validate(&[RESPONSE], &[])?;
                Ok(Self::Free(msg.status()?))
            }
            QUERY => {
                msg.validate(&[RESPONSE], &[0x10])?;
                Ok(Self::Capacity(Capacity {
                    status: msg.status()?,
                    bytes: msg.optional_u32(0x10)?,
                }))
            }
            _ => Err(ServiceError::Unexpected(msg.header)),
        }
    }
}
