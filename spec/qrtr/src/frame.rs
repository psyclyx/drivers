//! Header versions and checked payload extents.
use crate::{Address, BROADCAST, CONTROL, Error, Kind, LEGACY, Result, word, write};
/// Wire version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Version {
    /// Original 32-byte header.
    V1 = 1,
    /// Compact 16-byte header with optional words.
    V2 = 3,
}

impl Version {
    /// Minimum header size.
    pub const fn size(self) -> usize {
        match self {
            Self::V1 => 32,
            Self::V2 => 16,
        }
    }
    fn read(b: &[u8]) -> Result<Self> {
        let v = match *b.first().ok_or(Error::Short)? {
            1 => Self::V1,
            3 => Self::V2,
            _ => return Err(Error::Version),
        };
        if b.len() < v.size() {
            return Err(Error::Short);
        }
        if v == Self::V1 && word(b, 0) != 1 {
            return Err(Error::Version);
        }
        Ok(v)
    }
}
/// Size on the link, including the zero to three pad bytes of a nonempty payload.
pub fn padded(size: usize) -> Result<usize> {
    if size == 0 || u32::try_from(size).is_err() {
        return Err(Error::Length);
    }
    Ok(size.checked_add(3).ok_or(Error::Length)? & !3)
}
/// Determine how much of a byte stream to collect. Only reads the fixed
/// portion of the header. Never returns a size that wraps on a 32-bit host.
pub fn peek_size(b: &[u8]) -> Result<usize> {
    let v = Version::read(b)?;
    let (off, len) = layout(v, b)?;
    off.checked_add(padded(len)?).ok_or(Error::Length)
}
fn layout(v: Version, b: &[u8]) -> Result<(usize, usize)> {
    let (off, len) = match v {
        Version::V1 => (32, word(b, 20)),
        Version::V2 => (16 + usize::from(b[3]), word(b, 4)),
    };
    if off & 3 != 0 {
        return Err(Error::Length);
    }
    Ok((off, usize::try_from(len).map_err(|_| Error::Length)?))
}
fn port(id: u32) -> u32 {
    if id == LEGACY || id == CONTROL & 0xffff {
        CONTROL
    } else {
        id
    }
}
fn short(b: &[u8], off: usize) -> u32 {
    u16::from_le_bytes([b[off], b[off + 1]]).into()
}
fn compact(addr: Address) -> Result<[u8; 4]> {
    let node = match addr.node {
        BROADCAST => u16::MAX,
        n if n < u32::from(u16::MAX) => u16::try_from(n).map_err(|_| Error::Address)?,
        _ => return Err(Error::Address),
    };
    let port = match addr.port {
        CONTROL => 0xfffeu16,
        p if p < 0xfffe => u16::try_from(p).map_err(|_| Error::Address)?,
        _ => return Err(Error::Address),
    };
    let [a, b] = node.to_le_bytes();
    let [c, d] = port.to_le_bytes();
    Ok([a, b, c, d])
}
fn expand(b: &[u8], off: usize) -> Address {
    let id = short(b, off);
    Address::new(
        if id == 0xffff { BROADCAST } else { id },
        port(short(b, off + 2)),
    )
}
fn wide(b: &[u8], off: usize) -> Address {
    let id = word(b, off + 4);
    Address::new(word(b, off), if id == LEGACY { CONTROL } else { id })
}
/// Routing fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Header format.
    pub version: Version,
    /// Payload type.
    pub kind: Kind,
    /// Sending socket.
    pub source: Address,
    /// Receiving socket.
    pub destination: Address,
    /// Request a RESUME_TX after delivery.
    pub confirm: bool,
}

impl Header {
    /// Construct a v1 header without a flow control request.
    pub const fn new(kind: Kind, source: Address, destination: Address) -> Self {
        Self {
            version: Version::V1,
            kind,
            source,
            destination,
            confirm: false,
        }
    }
    fn validate(self) -> Result<()> {
        if !matches!(self.kind, Kind::Data | Kind::ResumeTx) && self.destination.port != CONTROL {
            return Err(Error::Address);
        }
        Ok(())
    }
    /// Write this header, without options, in front of a payload of
    /// `len` bytes already at `version.size()`, and zero its padding.
    /// Nothing is written on an error.
    pub fn write(self, dst: &mut [u8], len: usize) -> Result<usize> {
        self.put(dst, &[], len)
    }
    /// Everything but the payload. Validate lengths and addresses before
    /// touching the output, then zero padding to avoid leaking stale data.
    fn put(self, dst: &mut [u8], options: &[u8], len: usize) -> Result<usize> {
        self.validate()?;
        let opt = u8::try_from(options.len()).map_err(|_| Error::Length)?;
        if opt & 3 != 0 || (self.version == Version::V1 && opt != 0) {
            return Err(Error::Length);
        }
        let off = self.version.size() + options.len();
        let total = off.checked_add(padded(len)?).ok_or(Error::Length)?;
        let count = u32::try_from(len).map_err(|_| Error::Length)?;
        let b = dst.get_mut(..total).ok_or(Error::Short)?;
        match self.version {
            Version::V1 => {
                if self.source.port == LEGACY || self.destination.port == LEGACY {
                    return Err(Error::Address);
                }
                write(b, 0, 1);
                write(b, 4, self.kind as u32);
                write(b, 8, self.source.node);
                write(b, 12, self.source.port);
                write(b, 16, u32::from(self.confirm));
                write(b, 20, count);
                write(b, 24, self.destination.node);
                write(b, 28, self.destination.port);
            }
            Version::V2 => {
                let source = compact(self.source)?;
                let dest = compact(self.destination)?;
                b[..4].copy_from_slice(&[3, self.kind as u8, u8::from(self.confirm), opt]);
                write(b, 4, count);
                b[8..12].copy_from_slice(&source);
                b[12..16].copy_from_slice(&dest);
                b[16..off].copy_from_slice(options);
            }
        }
        b[off + len..].fill(0);
        Ok(total)
    }
    /// Encode a complete frame without extended header words.
    pub fn encode(self, b: &mut [u8], payload: &[u8]) -> Result<usize> {
        Frame {
            header: self,
            options: &[],
            payload,
        }
        .encode(b)
    }
}
/// Exactly one checked datagram.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Common fields.
    pub header: Header,
    /// Extended header words on v2.
    pub options: &'a [u8],
    /// Message, excluding any link padding.
    pub payload: &'a [u8],
}

impl<'a> Frame<'a> {
    /// Decode one complete transport packet. Length includes any options
    /// and trailing pad bytes. The latter may have arbitrary values.
    pub fn parse(b: &'a [u8]) -> Result<Self> {
        let version = Version::read(b)?;
        let (off, len) = layout(version, b)?;
        if off.checked_add(padded(len)?) != Some(b.len()) {
            return Err(Error::Length);
        }
        let (kind, source, destination, confirm) = match version {
            Version::V1 => (word(b, 4), wide(b, 8), wide(b, 24), word(b, 16) != 0),
            Version::V2 => (u32::from(b[1]), expand(b, 8), expand(b, 12), b[2] & 1 != 0),
        };
        let header = Header {
            version,
            kind: kind.try_into()?,
            source,
            destination,
            confirm,
        };
        header.validate()?;
        Ok(Self {
            header,
            options: &b[version.size()..off],
            payload: &b[off..off + len],
        })
    }
    /// Write the full datagram. Nothing is written on an error.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let total = self.header.put(dst, self.options, self.payload.len())?;
        let off = self.header.version.size() + self.options.len();
        dst[off..off + self.payload.len()].copy_from_slice(self.payload);
        Ok(total)
    }
}
