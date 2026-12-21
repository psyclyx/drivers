//! CSI-2 v3.0 logical packets before lane distribution or after merging.
//!
//! The wire slice starts at the first header byte. PHY sync words and
//! other signaling are excluded. D-PHY virtual channels use VCX when
//! needed. C-PHY headers include all replicated words, and long packets
//! end on whole stripes of 16-bit words. No allocation is required.
//!
//! Encode short packets with [Header::write], and long packets with
//! [Packet::write] or [Header::seal]. [Packet::read] performs strict
//! validation. Use [Packet::inspect] when the receiver reports bad
//! payload checksums while still forwarding the data.

use crate::{Lanes, PacketId};
mod header;
pub use header::{Header, Repair};
use mipi::crc;

/// Long packet footer and independent payload check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Checksum {
    /// Received low byte first on the wire.
    pub received: u16,
    /// Calculated from the payload alone.
    pub computed: u16,
}
impl Checksum {
    /// Agreement of the two checksums.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.received == self.computed
    }
}

/// Packet boundary or integrity failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Insufficient bytes, or a payload outside the 16-bit count.
    Length,
    /// Long-packet payload requested for a short data type.
    DataType,
    /// Unsupported virtual channel for the selected physical layer.
    Channel(u8),
    /// Uncorrectable D-PHY header syndrome.
    Ecc(u8),
    /// No valid C-PHY header copy.
    HeaderCrc,
    /// Two or more valid C-PHY copies differed.
    Conflict,
    /// Long packet checksum mismatch.
    Payload(Checksum),
    /// Nonzero C-PHY packet filler.
    Filler,
}

impl Header {
    /// Emit the header and any trailer around a payload already
    /// present at `lanes.header_bytes()`. Return the total bytes used.
    /// An invalid header or destination leaves the entire slice intact.
    pub fn seal(self, lanes: Lanes, dst: &mut [u8]) -> Result<usize, Error> {
        let size = self.packet_bytes(lanes);
        let out = dst.get_mut(..size).ok_or(Error::Length)?;
        let header = self.write(lanes, out)?;
        if let Some(n) = self.word_count() {
            let end = header + usize::from(n);
            let sum = crc(&out[header..end]);
            out[end..end + 2].copy_from_slice(&sum.to_le_bytes());
            out[end + 2..].fill(0);
        }
        Ok(size)
    }
}

/// One borrowed packet in a frame or packet trace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Corrected header, with short data or payload length.
    pub header: Header,
    /// Correction applied while decoding this header.
    pub repair: Repair,
    /// Long-packet payload, empty for a short packet.
    pub payload: &'a [u8],
    /// Only long packets have a footer.
    pub checksum: Option<Checksum>,
}

impl<'a> Packet<'a> {
    /// Copy and frame one long payload. The returned count includes
    /// the header, footer and any required filler. Validation precedes
    /// the first destination change.
    pub fn write(
        lanes: Lanes,
        id: PacketId,
        payload: &[u8],
        dst: &mut [u8],
    ) -> Result<usize, Error> {
        if id.dt().short() {
            return Err(Error::DataType);
        }
        let header = Header::new(id, u16::try_from(payload.len()).map_err(|_| Error::Length)?);
        header.validate(lanes)?;
        let size = header.packet_bytes(lanes);
        let out = dst.get_mut(..size).ok_or(Error::Length)?;
        let start = lanes.header_bytes();
        out[start..start + payload.len()].copy_from_slice(payload);
        header.seal(lanes, out)
    }

    /// Inspect one packet, reporting a bad payload CRC in `checksum`.
    /// Invalid headers, truncated data and filler errors fail the read.
    /// The second result begins with the next packet.
    #[inline]
    pub fn inspect(lanes: Lanes, bytes: &'a [u8]) -> Result<(Self, &'a [u8]), Error> {
        let (header, repair) = Header::read(lanes, bytes)?;
        let (src, next) = bytes
            .split_at_checked(header.packet_bytes(lanes))
            .ok_or(Error::Length)?;
        let mut packet = Self {
            header,
            repair,
            payload: &[],
            checksum: None,
        };
        if let Some(count) = header.word_count() {
            let start = lanes.header_bytes();
            let end = start + usize::from(count);
            packet.payload = &src[start..end];
            packet.checksum = Some(Checksum {
                received: u16::from_le_bytes([src[end], src[end + 1]]),
                computed: crc(packet.payload),
            });
            if src[end + 2..].iter().any(|&v| v != 0) {
                return Err(Error::Filler);
            }
        }
        Ok((packet, next))
    }

    /// Read a complete packet including payload verification.
    #[inline]
    pub fn read(lanes: Lanes, bytes: &'a [u8]) -> Result<(Self, &'a [u8]), Error> {
        let (packet, next) = Self::inspect(lanes, bytes)?;
        if let Some(sum) = packet.checksum
            && !sum.valid()
        {
            return Err(Error::Payload(sum));
        }
        Ok((packet, next))
    }
}
