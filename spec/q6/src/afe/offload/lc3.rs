//! Packed low energy transport setup. The audio location map
//! and the COP v2 stream mask are distinct firmware structures.
use super::{Error, Result, Writer};

/// Fixed-size LC3 codec configuration. Codec details come from the
/// negotiated stream rather than from the SlimBus interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Air {
    /// Firmware API level.
    pub version: u32,
    /// Sampling frequency.
    pub rate: u32,
    /// Maximum octets per encoded frame.
    pub octets: u32,
    /// Codec frame duration code.
    pub duration: u32,
    /// Significant sample bits.
    pub depth: u32,
    /// Number of frame blocks per packet.
    pub blocks: u32,
    /// Default quality level.
    pub quality: u8,
    /// Negotiated vendor extensions.
    pub vendor: [u8; 16],
    /// Mode word at unaligned offset 41.
    pub mode: u32,
}
impl Air {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.rate == 0 || self.octets == 0 || self.blocks == 0 {
            return Err(Error::Field);
        }
        for value in [
            self.version,
            self.rate,
            self.octets,
            self.duration,
            self.depth,
            self.blocks,
        ] {
            w.u32(value)?;
        }
        w.bytes(&[self.quality])?;
        w.bytes(&self.vendor)?;
        w.u32(self.mode)
    }
}
/// A single channel assignment at the codec.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Location {
    /// Audio location mask from profile negotiation.
    pub mask: u32,
    /// Stream number.
    pub id: u8,
    /// Firmware direction code.
    pub direction: u8,
}
fn locations(w: &mut Writer<'_>, map: &[Location], capacity: usize) -> Result<()> {
    if map.is_empty() || map.len() > capacity {
        return Err(Error::Length);
    }
    w.u32(map.len() as u32)?;
    for slot in map {
        w.u32(slot.mask)?;
        w.bytes(&[slot.id, slot.direction])?;
    }
    w.zero(6 * (capacity - map.len()))
}
/// A stream on a COP v2 packetizer or depacketizer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Firmware stream ID.
    pub id: u32,
    /// Firmware direction code.
    pub direction: u32,
    /// All 64 channel bits, serialized least significant word first.
    pub mask: u64,
}
pub(super) fn streams(w: &mut Writer<'_>, map: &[Stream]) -> Result<()> {
    if map.len() > 2 {
        return Err(Error::Length);
    }
    w.u32(map.len() as u32)?;
    for stream in map {
        w.u32(stream.id)?;
        w.u32(stream.direction)?;
        w.u64(stream.mask)?;
    }
    w.zero((2 - map.len()) * 16)
}
/// Outgoing low-energy stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Encoder<'a> {
    /// To-air parameters.
    pub air: Air,
    /// One through sixteen location assignments.
    pub locations: &'a [Location],
    /// Up to two packet streams.
    pub streams: &'a [Stream],
}
impl Encoder<'_> {
    pub(super) fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        self.air.write(w)?;
        locations(w, self.locations, 16)
    }
}
/// Incoming low-energy stream, including any feedback channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decoder<'a> {
    /// From-air parameters.
    pub air: Air,
    /// Output channel selector.
    pub output: u32,
    /// Up to two location assignments, empty for feedback only.
    pub locations: &'a [Location],
    /// From-air streams.
    pub receive: &'a [Stream],
    /// To-air streams.
    pub transmit: &'a [Stream],
}
impl Decoder<'_> {
    pub(super) fn write(&self, w: &mut Writer<'_>) -> Result<()> {
        self.air.write(w)?;
        w.u32(self.output)?;
        locations(w, self.locations, 2)
    }
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(4)]
fn channel_selection_survives_both_words() {
    use crate::wire::get64;
    let mask: u64 = kani::any();
    let mut bytes = [0xff; 36];
    let stream = Stream {
        id: 1,
        direction: 1,
        mask,
    };
    streams(&mut Writer::new(&mut bytes), &[stream]).unwrap();
    assert!(get64(&bytes, 12).unwrap() == mask);
    assert!(get64(&bytes, 28).unwrap() == 0);
}
