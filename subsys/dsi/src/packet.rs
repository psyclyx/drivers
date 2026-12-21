//! MIPI DSI packets and response headers. linux: drm_mipi_dsi.c,
//! mipi_dsi_create_packet, include/video/mipi_display.h.
/// Processor-to-peripheral packet types.
pub mod ty {
    /// Vertical sync start.
    pub const VS_START: u8 = 0x01;
    /// Vertical sync end.
    pub const VS_END: u8 = 0x11;
    /// Horizontal sync start.
    pub const HS_START: u8 = 0x21;
    /// Horizontal sync end.
    pub const HS_END: u8 = 0x31;
    /// Color mode off.
    pub const COLOR_OFF: u8 = 0x02;
    /// Color mode on.
    pub const COLOR_ON: u8 = 0x12;
    /// Shut down peripheral.
    pub const SHUTDOWN: u8 = 0x22;
    /// Turn on peripheral.
    pub const TURN_ON: u8 = 0x32;
    /// Generic short write, zero parameters.
    pub const SHORT_0: u8 = 0x03;
    /// Generic short write, one parameter.
    pub const SHORT_1: u8 = 0x13;
    /// Generic short write, two parameters.
    pub const SHORT_2: u8 = 0x23;
    /// Generic read, zero parameters.
    pub const READ_0: u8 = 0x04;
    /// Generic read, one parameter.
    pub const READ_1: u8 = 0x14;
    /// Generic read, two parameters.
    pub const READ_2: u8 = 0x24;
    /// DCS short write.
    pub const DCS_SHORT: u8 = 0x05;
    /// DCS short write with parameter.
    pub const DCS_PARAM: u8 = 0x15;
    /// DCS read.
    pub const DCS_READ: u8 = 0x06;
    /// Compression mode.
    pub const COMPRESS: u8 = 0x07;
    /// End of transmission.
    pub const END: u8 = 0x08;
    /// Null packet.
    pub const NULL: u8 = 0x09;
    /// Picture parameter set.
    pub const PPS: u8 = 0x0a;
    /// Blanking.
    pub const BLANK: u8 = 0x19;
    /// Compressed pixel stream.
    pub const COMPRESSED: u8 = 0x0b;
    /// Generic long write.
    pub const LONG: u8 = 0x29;
    /// DCS long write.
    pub const DCS_LONG: u8 = 0x39;
    /// Maximum return length.
    pub const MAX_RETURN: u8 = 0x37;
    /// Packed 16-bit pixel stream.
    pub const RGB565: u8 = 0x0e;
    /// Packed 18-bit pixel stream.
    pub const RGB666: u8 = 0x1e;
    /// Loosely packed 18-bit pixel stream.
    pub const RGB666_LOOSE: u8 = 0x2e;
    /// Packed 24-bit pixel stream.
    pub const RGB888: u8 = 0x3e;
}
/// Wire or link error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Unknown data type.
    Type(u8),
    /// Invalid packet or reply length.
    Length,
    /// Unexpected read or write.
    Direction,
    /// Response addressed to a different peripheral.
    Channel,
    /// Peripheral ACK error report.
    Ack(u16),
    /// Header ECC mismatch.
    Ecc,
    /// Long packet payload checksum mismatch.
    Crc,
    /// Invalid display timing.
    Timing,
    /// Invalid lane count or mapping.
    Lanes,
    /// Inconsistent compression geometry.
    Compression,
}

/// Validated DSI virtual channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel(u8);
impl Channel {
    /// Validate a two-bit channel number.
    pub const fn new(value: u8) -> Option<Self> {
        if value < 4 { Some(Self(value)) } else { None }
    }
    /// Wire value.
    pub const fn index(self) -> u8 {
        self.0
    }
}
/// Transfer flags.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flags {
    /// Use low-power signaling.
    pub lp: bool,
    /// Request peripheral acknowledgment.
    pub ack: bool,
    /// End of a host batch.
    pub last: bool,
}

impl Flags {
    /// Single high-speed transaction.
    pub const HS: Self = Self {
        lp: false,
        ack: false,
        last: true,
    };
    /// Single low-power transaction.
    pub const LP: Self = Self {
        lp: true,
        ..Self::HS
    };
}
/// Borrowed message. A short packet includes its one or two data
/// bytes in the packet header. A long payload follows the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message<'a> {
    /// Destination.
    pub channel: Channel,
    /// Six-bit [`ty`] code.
    pub kind: u8,
    /// Bus options.
    pub flags: Flags,
    /// Transmit data.
    pub bytes: &'a [u8],
}
impl Message<'_> {
    /// Requires a bus turnaround for data.
    pub const fn read(self) -> bool {
        matches!(
            self.kind,
            ty::READ_0 | ty::READ_1 | ty::READ_2 | ty::DCS_READ
        )
    }
    /// Validate this request against a receive buffer and construct the
    /// three non-ECC bytes. DCS short writes with a trailing zero are
    /// accepted for firmware command tables.
    #[inline]
    pub fn header(self, rx_len: usize) -> Result<Header, Error> {
        if self.read() != (rx_len != 0) || self.read() && !self.flags.last {
            return Err(Error::Direction);
        }
        if self.bytes.len() > u16::MAX as usize || rx_len > u16::MAX as usize {
            return Err(Error::Length);
        }
        let len = self.bytes.len();
        let count = match self.kind {
            ty::SHORT_0 | ty::READ_0 => Some(0),
            ty::DCS_SHORT if matches!(self.bytes, [_, 0]) => Some(2),
            ty::SHORT_1 | ty::READ_1 | ty::DCS_READ | ty::DCS_SHORT => Some(1),
            ty::MAX_RETURN if self.bytes == [0, 0] => return Err(Error::Length),
            ty::SHORT_2 | ty::DCS_PARAM | ty::READ_2 | ty::COMPRESS | ty::MAX_RETURN => Some(2),
            ty::VS_START
            | ty::VS_END
            | ty::HS_START
            | ty::HS_END
            | ty::COLOR_OFF
            | ty::COLOR_ON
            | ty::SHUTDOWN
            | ty::TURN_ON
            | ty::END
                if len <= 2 =>
            {
                Some(len)
            }
            ty::PPS if len != dsc::SIZE => return Err(Error::Length),
            ty::DCS_LONG if len == 0 => return Err(Error::Length),
            ty::PPS
            | ty::LONG
            | ty::DCS_LONG
            | ty::NULL
            | ty::BLANK
            | ty::COMPRESSED
            | ty::RGB565
            | ty::RGB666
            | ty::RGB666_LOOSE
            | ty::RGB888 => None,
            other => return Err(Error::Type(other)),
        };
        let mut data = [0; 2];
        if let Some(n) = count {
            if n != len {
                return Err(Error::Length);
            }
            data[..len].copy_from_slice(self.bytes);
        } else {
            data = (len as u16).to_le_bytes();
        }
        Ok(Header {
            id: self.channel.index() << 6 | self.kind,
            data,
            long: count.is_none(),
        })
    }
}
/// Validated packet header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Channel and data type.
    pub id: u8,
    /// Short data or little-endian byte count.
    pub data: [u8; 2],
    /// Followed by a payload and CRC.
    pub long: bool,
}

impl Header {
    /// Low 24 bits for a FIFO performing hardware ECC generation.
    #[inline]
    pub const fn word(self) -> u32 {
        u32::from_le_bytes([self.id, self.data[0], self.data[1], 0])
    }
    /// Full wire header including Hamming ECC.
    #[inline]
    pub fn wire(self) -> [u8; 4] {
        [self.id, self.data[0], self.data[1], ecc(self.word())]
    }
    /// Payload size after the header.
    pub const fn payload(self) -> usize {
        if self.long {
            u16::from_le_bytes(self.data) as usize
        } else {
            0
        }
    }
}
// DSI uses only the low 24 header bits, even if the input comes
// from a full-width FIFO read including the ECC byte.
pub use mipi::{crc, ecc24 as ecc};
/// Response parsed from the first receive FIFO word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// Successful acknowledgment.
    Ack,
    /// End of transmission.
    End,
    /// Inline data. The second byte is valid only for a two-byte response.
    Short([u8; 2], u8),
    /// Data follows the header.
    Long(u16),
}
impl Response {
    /// Decode a hardware-checked response word. Validate the channel and
    /// distinguish DCS responses from generic reads.
    pub const fn decode(word: u32, vc: Channel, dcs: bool) -> Result<Self, Error> {
        let [id, a, b, _] = word.to_le_bytes();
        if id >> 6 != vc.index() {
            return Err(Error::Channel);
        }
        let value = u16::from_le_bytes([a, b]);
        match (id & 0x3f, dcs) {
            (2, _) if value == 0 => Ok(Self::Ack),
            (2, _) => Err(Error::Ack(value)),
            (8, _) => Ok(Self::End),
            (0x11, false) | (0x21, true) => Ok(Self::Short([a, b], 1)),
            (0x12, false) | (0x22, true) => Ok(Self::Short([a, b], 2)),
            (0x1a, false) | (0x1c, true) => Ok(Self::Long(value)),
            (other, _) => Err(Error::Type(other)),
        }
    }
    /// Parse a complete wire packet including ECC and any CRC. Return
    /// just the data, borrowing the original byte slice.
    pub fn parse(bytes: &[u8], vc: Channel, dcs: bool) -> Result<&[u8], Error> {
        let (head, tail) = bytes.split_first_chunk::<4>().ok_or(Error::Length)?;
        let word = u32::from_le_bytes(*head);
        if head[3] != ecc(word) {
            return Err(Error::Ecc);
        }
        match Self::decode(word, vc, dcs)? {
            Self::Short(_, n) if tail.is_empty() => Ok(&head[1..=usize::from(n)]),
            Self::Ack | Self::End if tail.is_empty() => Ok(&[]),
            Self::Long(n) if tail.len() == usize::from(n) + 2 => {
                let (payload, sum) = tail.split_at(usize::from(n));
                if crc(payload).to_le_bytes() != sum {
                    return Err(Error::Crc);
                }
                Ok(payload)
            }
            _ => Err(Error::Length),
        }
    }
}
