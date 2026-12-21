//! Listen stream module parameter formats.
use super::opcode as op;
use crate::{
    Error, Id, Layout as Header, Parameter, Result, Service,
    memory::External,
    pcm::Channels,
    wire::{Writer, get32, length32},
};
/// Parameter layout negotiated with firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Original, 16-bit size and no module instances.
    V1,
    /// 32-bit size and no module instances.
    V2,
    /// 32-bit size and 16-bit instance ID.
    V3,
}
impl Layout {
    const fn header(self) -> Header {
        match self {
            Self::V1 | Self::V2 => Header::Legacy,
            Self::V3 => Header::Instances,
        }
    }
    /// Number of bytes in a parameter header.
    pub const fn bytes(self) -> usize {
        self.header().bytes()
    }
    /// Select the corresponding SET_PARAMS opcode.
    pub const fn opcode(self) -> u32 {
        match self {
            Self::V1 => op::SET,
            Self::V2 => op::SET_V2,
            Self::V3 => op::SET_V3,
        }
    }
    fn size(self, w: &mut Writer<'_>, pos: usize, len: u32) -> Result<()> {
        if self == Self::V1 && len > u32::from(u16::MAX) {
            return Err(Error::Length);
        }
        w.put32(pos, len)
    }
    fn write(self, id: Id, len: u32, w: &mut Writer<'_>) -> Result<()> {
        let pos = id.prefix(self.header(), w)?;
        self.size(w, pos, len)
    }
    /// Encode only a header, e.g. for a model in a mapped window.
    pub fn prefix(self, id: Id, len: u32, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        self.write(id, len, &mut w)?;
        Ok(w.len())
    }
    /// Read a single record and return the remaining data.
    pub fn parse(self, bytes: &[u8]) -> Result<(Parameter<'_>, &[u8])> {
        Parameter::read(self.header(), bytes, self == Self::V1)
    }
    /// Check an already packed, nonempty sequence of parameters.
    pub fn validate(self, mut bytes: &[u8]) -> Result<()> {
        if bytes.is_empty() {
            return Err(Error::Length);
        }
        while !bytes.is_empty() {
            bytes = self.parse(bytes)?.1;
        }
        Ok(())
    }
}
/// Microphone PCM input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Media {
    /// Input frequency in Hz.
    pub rate: u32,
    /// Input sample width.
    pub bits: u16,
    /// Ordered AVS channel tags.
    pub channels: Channels,
}
impl Media {
    /// Input with the Linux LSM channel order. Selects front center
    /// for mono and side channels for four-channel input.
    pub fn standard(rate: u32, bits: u16, count: u8) -> Result<Self> {
        const ORDER: [u8; 9] = [1, 2, 3, 4, 5, 6, 8, 9, 7];
        let map = match count {
            1 => &[3][..],
            4 => &[1, 2, 4, 5][..],
            _ => ORDER.get(..usize::from(count)).ok_or(Error::Channel)?,
        };
        let media = Self {
            rate,
            bits,
            channels: Channels::new(map)?,
        };
        media.check(true)?;
        Ok(media)
    }
    /// Check the selected version of the media format parameter.
    pub fn check(self, v2: bool) -> Result<()> {
        if !matches!(self.rate, 16_000 | 48_000) || !matches!(self.bits, 16 | 24) {
            return Err(Error::Format);
        }
        if self.channels.count() > if v2 { 9 } else { 8 } {
            return Err(Error::Channel);
        }
        Ok(())
    }
    fn write(self, v2: bool, w: &mut Writer<'_>) -> Result<()> {
        self.check(v2)?;
        let count = u16::from(self.channels.count());
        w.u32(if v2 { 1 } else { 2 })?;
        w.u32(self.rate)?;
        if v2 {
            w.u16(self.bits)?;
            w.u16(count)?;
        } else {
            w.u16(count)?;
            w.u16(self.bits)?;
        }
        w.bytes(self.channels.order())?;
        if v2 {
            w.pad()
        } else {
            w.zero(8 - usize::from(count))
        }
    }
}
/// Voice verification mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Mode {
    /// Detect a keyword.
    Keyword = 1,
    /// Also verify the speaker.
    Verification = 3,
}
/// Typed LSM parameter value. Module and parameter IDs are selected
/// separately, as custom topologies may assign their own addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Property<'a> {
    /// Endpoint begin and end thresholds.
    Endpoint(u32, u32),
    /// Detection mode and whether to report rejected detections.
    Operation(Mode, bool),
    /// Microphone gain.
    Gain(u16),
    /// Input port and request for unprocessed samples.
    Connection(u16, bool),
    /// Polling enable.
    Poll(bool),
    /// Include the timestamp in detection events.
    Timestamp(bool),
    /// Generic event format and module-specific mode.
    EventType(bool, u32),
    /// Minimum confidence for each keyword and user.
    Confidence(&'a [u8]),
    /// Model ID and per-keyword levels for multi-model operation.
    MultiConfidence(u32, &'a [u32]),
    /// Look-ahead buffer enable.
    LabEnable(bool),
    /// Maximum host wakeup latency in milliseconds.
    LabConfig(u32),
    /// Input channel indices, with 255 standing for the best channel.
    LabChannels(&'a [u8]),
    /// Fixed eight-entry channel table.
    Media(Media),
    /// Variable channel table up to nine entries.
    MediaV2(Media),
    /// Custom data, including zero-length deregistration.
    Custom(&'a [u8]),
}
impl Property<'_> {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        match self {
            Self::Endpoint(begin, end) => {
                w.u32(1)?;
                w.u32(begin)?;
                w.u32(end)
            }
            Self::Operation(mode, report) => {
                w.u32(1)?;
                w.u16(mode as u16 | (u16::from(report) << 2))?;
                w.u16(0)
            }
            Self::Gain(gain) => {
                w.u32(1)?;
                w.u16(gain)?;
                w.u16(0)
            }
            Self::Connection(port, raw) => {
                w.u32(1)?;
                w.u16(port)?;
                w.u16(u16::from(raw))
            }
            Self::Poll(enabled) | Self::Timestamp(enabled) => {
                w.u32(1)?;
                w.u32(u32::from(enabled))
            }
            Self::LabEnable(enabled) => {
                w.u16(u16::from(enabled))?;
                w.u16(0)
            }
            Self::LabConfig(ms) => {
                w.u32(1)?;
                w.u32(ms)
            }
            Self::LabChannels(list) => {
                if !(1..=9).contains(&list.len()) || list.iter().any(|&v| v != u8::MAX && v >= 9) {
                    return Err(Error::Channel);
                }
                w.u32(1)?;
                w.u32(length32(list.len())?)?;
                w.bytes(list)?;
                w.pad()
            }
            Self::EventType(generic, mode) => {
                w.u32(1)?;
                w.u32(u32::from(generic))?;
                w.u32(mode)
            }
            Self::Confidence(levels) => {
                if !(1..=20).contains(&levels.len()) {
                    return Err(Error::Length);
                }
                w.bytes(&[levels.len() as u8])?;
                w.bytes(levels)?;
                w.pad()
            }
            Self::MultiConfidence(model, levels) => {
                if model == 0 {
                    return Err(Error::Field);
                }
                if !(1..=8).contains(&levels.len()) {
                    return Err(Error::Length);
                }
                w.u32(model)?;
                w.u32(length32(levels.len())?)?;
                for &level in levels {
                    w.u32(level)?;
                }
                Ok(())
            }
            Self::Media(m) => m.write(false, w),
            Self::MediaV2(m) => m.write(true, w),
            Self::Custom(bytes) => w.bytes(bytes),
        }
    }
}
/// Module address and one parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record<'a> {
    /// Parameter address.
    pub id: Id,
    /// Value to encode.
    pub property: Property<'a>,
}
impl Record<'_> {
    fn write(self, layout: Layout, w: &mut Writer<'_>) -> Result<()> {
        let pos = self.id.prefix(layout.header(), w)?;
        let start = w.len();
        self.property.write(w)?;
        layout.size(w, pos, length32(w.len() - start)?)
    }
    /// Encode a complete record for an external parameter block or an
    /// in-band command carrying multiple records.
    pub fn encode(self, layout: Layout, dst: &mut [u8]) -> Result<usize> {
        let mut w = Writer::new(dst);
        self.write(layout, &mut w)?;
        Ok(w.len())
    }
}
/// Body of a SET_PARAMS operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value<'a> {
    /// Encode a single record.
    One(Record<'a>),
    /// A packed sequence of records.
    Packed(&'a [u8]),
    /// A previously mapped parameter block.
    External(External),
}
impl Value<'_> {
    pub(super) fn write(self, layout: Layout, w: &mut Writer<'_>) -> Result<()> {
        let mut pos = w.len();
        if layout != Layout::V3 {
            w.u32(0)?;
        }
        if let Self::External(a) = self {
            a.write(Service::Lsm, w)?;
        } else {
            w.zero(12)?;
        }
        if layout == Layout::V3 {
            pos = w.len();
            w.u32(0)?;
        }
        let start = w.len();
        match self {
            Self::One(r) => r.write(layout, w)?,
            Self::Packed(bytes) => {
                layout.validate(bytes)?;
                w.bytes(bytes)?;
            }
            Self::External(a) => return w.put32(pos, a.data.bytes),
        }
        w.put32(pos, length32(w.len() - start)?)
    }
}
/// Query a module parameter in-band.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Get {
    /// Negotiated V2 or V3 header layout.
    pub layout: Layout,
    /// Parameter address.
    pub id: Id,
    /// Maximum result bytes excluding the parameter header.
    pub max_bytes: u32,
}
impl Get {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<(u32, u32)> {
        let ids = match self.layout {
            Layout::V1 => return Err(Error::Version),
            Layout::V2 => (op::GET_V2, op::GET_V2_RSP),
            Layout::V3 => (op::GET_V3, op::GET_V3_RSP),
        };
        w.zero(12)?;
        self.layout.write(self.id, self.max_bytes, w)?;
        Ok(ids)
    }
    /// Decode the status and verify the returned address and byte count.
    pub fn response(self, bytes: &[u8]) -> Result<core::result::Result<&[u8], u32>> {
        let status = get32(bytes, 0)?;
        if status != 0 {
            return Ok(Err(status));
        }
        let (p, tail) = self.layout.parse(&bytes[4..])?;
        if p.id != self.id {
            return Err(Error::Field);
        }
        if !tail.is_empty() || p.data.len() > self.max_bytes as usize {
            return Err(Error::Length);
        }
        Ok(Ok(p.data))
    }
}
