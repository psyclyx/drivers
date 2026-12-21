//! Scatter/gather Internet checksums. RFC 1071.
use crate::{Error, Headers, Result, Transport, Version, packet::half};
use hw::ByteSource;
/// Folded network-order sum with odd-byte carry across buffer boundaries.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Sum {
    sum: u16,
    odd: bool,
}
impl Sum {
    /// Start with an existing folded sum of an even-length prefix.
    pub const fn new(seed: u16) -> Self {
        Self {
            sum: seed,
            odd: false,
        }
    }
    /// Add a contiguous slice, preserving byte order across odd splits.
    #[inline]
    pub fn add(&mut self, mut bytes: &[u8]) {
        if self.odd && !bytes.is_empty() {
            self.sum = fold(u32::from(self.sum) + u32::from(bytes[0]));
            self.odd = false;
            bytes = &bytes[1..];
        }
        for chunk in bytes.chunks(65536) {
            let (pairs, rest) = chunk.as_chunks::<2>();
            let sum = pairs.iter().fold(u32::from(self.sum), |s, p| {
                s + u32::from(u16::from_be_bytes(*p))
            });
            self.sum = fold(sum);
            if let Some(&v) = rest.first() {
                self.sum = fold(u32::from(self.sum) + (u32::from(v) << 8));
                self.odd = true;
            }
        }
    }
    /// Add a validated range from a DMA frame or slice.
    pub fn range(&mut self, src: &(impl ByteSource + ?Sized), at: usize, len: usize) -> Result<()> {
        if at > src.len() || len > src.len() - at {
            return Err(Error::Short);
        }
        let mut block = [0; 128];
        let mut consumed = 0;
        while consumed < len {
            let n = (len - consumed).min(block.len());
            src.read_into(at + consumed, &mut block[..n]);
            self.add(&block[..n]);
            consumed += n;
        }
        Ok(())
    }
    /// Uncomplemented folded sum including any odd trailing byte.
    pub const fn folded(self) -> u16 {
        self.sum
    }
    /// Checksum to store in a zeroed field.
    pub const fn checksum(self) -> u16 {
        !self.sum
    }
}
pub(crate) const fn fold(n: u32) -> u16 {
    let v = (n >> 16) + (n & 65535);
    ((v >> 16) + (v & 65535)) as u16
}
/// Uncomplemented TCP/UDP pseudo-header sum for a segment described by
/// the same header, with the supplied transport payload byte count.
pub fn pseudo(src: &(impl ByteSource + ?Sized), h: Headers, payload: usize) -> Result<u16> {
    let total = h.size(payload)?;
    let mut sum = Sum::new(h.transport() as u16);
    let (at, len) = match h.version() {
        Version::V4 => (12, 8),
        Version::V6 => (8, 32),
    };
    sum.range(src, at, len)?;
    sum.add(&((total - h.ip_len()) as u16).to_be_bytes());
    Ok(sum.folded())
}
/// Verification status of a complete TCP or UDP packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// IPv4 if present, and transport checksums both verified.
    Valid,
    /// IPv4 header checksum failed.
    Header,
    /// Transport checksum failed.
    Transport,
    /// IPv4 UDP without a checksum.
    Absent,
}
/// Verify both IP and transport while ignoring trailing link padding.
pub fn verify(src: &(impl ByteSource + ?Sized)) -> Result<Status> {
    let h = Headers::parse(src)?;
    if h.version() == Version::V4 {
        let mut sum = Sum::default();
        sum.range(src, 0, h.ip_len())?;
        if sum.checksum() != 0 {
            return Ok(Status::Header);
        }
    }
    if h.transport() == Transport::Udp && half(src, h.checksum()) == 0 {
        return Ok(if h.version() == Version::V4 {
            Status::Absent
        } else {
            Status::Transport
        });
    }
    let mut sum = Sum::new(pseudo(src, h, h.payload_len())?);
    sum.range(src, h.ip_len(), h.packet().total() - h.ip_len())?;
    Ok(if sum.checksum() == 0 {
        Status::Valid
    } else {
        Status::Transport
    })
}
