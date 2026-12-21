//! Directional focus and sound activity reports.
use crate::{
    Error, Result,
    wire::{Writer, get16, get32, get64},
};
/// Sound focus sectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Focus {
    /// Starting angle of each sector.
    pub angles: [u16; 8],
    /// Sector enable bytes.
    pub enables: [u8; 8],
    /// Gain step.
    pub gain_step: u16,
}

impl Focus {
    /// Packed response size.
    pub const SIZE: usize = 26;
    /// Decode the fixed-size CVP response, retaining firmware sentinel values.
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() != Self::SIZE {
            return Err(Error::Length);
        }
        let mut angles = [0; 8];
        for (i, angle) in angles.iter_mut().enumerate() {
            *angle = get16(data, 2 * i)?;
        }
        let mut enables = [0; 8];
        enables.copy_from_slice(&data[16..24]);
        Ok(Self {
            angles,
            enables,
            gain_step: get16(data, 24)?,
        })
    }
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        for a in self.angles {
            w.u16(a)?;
        }
        w.bytes(&self.enables)?;
        w.u16(self.gain_step)
    }
}
/// Source tracking snapshot in shared memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Activity<'a> {
    /// Voice activity per sector.
    pub speech: &'a [u8; 8],
    /// Speech direction of arrival.
    pub talker: u16,
    /// Interferer directions.
    pub noise: [u16; 3],
    /// Polar activity by degree.
    pub strength: &'a [u8; 360],
}

impl<'a> Activity<'a> {
    /// Bytes in one source tracking snapshot.
    pub const SIZE: usize = 376;
    /// Borrow an acquired snapshot. Ignore trailing allocation padding.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let data = data.get(..Self::SIZE).ok_or(Error::Length)?;
        Ok(Self {
            speech: data.first_chunk().ok_or(Error::Length)?,
            talker: get16(data, 8)?,
            noise: [get16(data, 10)?, get16(data, 12)?, get16(data, 14)?],
            strength: data.last_chunk().ok_or(Error::Length)?,
        })
    }
}
/// Fluence neural source tracking record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Neural<'a> {
    /// Speech probability in Q20.
    pub probability: i32,
    /// Active speakers.
    pub speakers: [i16; 5],
    /// Polar activity by degree.
    pub strength: &'a [u8; 360],
    /// Session timestamp.
    pub time: u64,
}

impl<'a> Neural<'a> {
    /// Decode one extended activity record from firmware storage.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let mut speakers = [0; 5];
        for (i, s) in speakers.iter_mut().enumerate() {
            *s = get16(data, 4 + i * 2)?.cast_signed();
        }
        Ok(Self {
            probability: get32(data, 0)?.cast_signed(),
            speakers,
            strength: data
                .get(16..)
                .and_then(<[u8]>::first_chunk)
                .ok_or(Error::Length)?,
            time: get64(data, 376)?,
        })
    }
}
