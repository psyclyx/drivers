//! PCM capture and injection at vocoder tap points (IVPCM).
use super::{Direction, id};
use crate::{
    Error, Result,
    memory::Region,
    wire::{Writer, get16, get32, get64, length16, length32},
};
impl Direction {
    /// Default IVPCM tap ID.
    pub const fn tap(self) -> u32 {
        match self {
            Self::Tx => id::HOST_TX,
            Self::Rx => id::HOST_RX,
        }
    }
}
/// Host transfers relative to the vocoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Transfer {
    /// Capture output.
    Capture = 0,
    /// Supply input.
    Playback = 1,
    /// Capture and supply.
    Both = 2,
}

/// One host PCM tap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tap {
    /// Transmit or receive.
    pub path: Direction,
    /// Buffer directions.
    pub transfer: Transfer,
    /// Host rate, zero for automatic.
    pub rate: u16,
}

impl Tap {
    pub(super) fn start(handle: u32, taps: &[Self], w: &mut Writer<'_>) -> Result<()> {
        if handle == 0 {
            return Err(Error::Handle);
        }
        if taps.is_empty() || taps.len() > 2 || matches!(taps,[a,b] if a.path==b.path) {
            return Err(Error::Field);
        }
        w.u32(handle)?;
        w.u32(length32(taps.len())?)?;
        for t in taps {
            if !matches!(t.rate, 0 | 8000 | 16_000) {
                return Err(Error::Format);
            }
            w.u32(t.path.tap())?;
            w.u16(t.transfer as u16)?;
            w.u16(t.rate)?;
            w.u16(0)?;
        }
        Ok(())
    }
}
/// Host buffers to push after a PCM notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffers {
    /// Tap.
    pub path: Direction,
    /// Writable capture area.
    pub output: Option<Region>,
    /// Valid input samples. Zero bytes mean no data this period.
    pub input: Option<Region>,
    /// Negotiated sample rate.
    pub rate: u16,
    /// Number of input channels.
    pub channels: u16,
}

impl Buffers {
    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        let mask = u32::from(self.output.is_some()) | (u32::from(self.input.is_some()) << 1);
        if mask == 0 || self.output.is_some_and(|r| r.bytes == 0) {
            return Err(Error::Length);
        }
        if !matches!(self.rate, 8000 | 16_000) || self.input.is_some() && self.channels == 0 {
            return Err(Error::Format);
        }
        w.u32(self.path.tap())?;
        w.u32(mask)?;
        for data in [self.output, self.input] {
            let r = data.unwrap_or(Region {
                address: 0,
                bytes: 0,
            });
            r.address
                .checked_add(u64::from(r.bytes))
                .ok_or(Error::Address)?;
            w.u64(r.address)?;
            w.u16(length16(r.bytes as usize)?)?;
        }
        w.u16(self.rate)?;
        w.u16(self.channels)
    }
}
/// DSP buffer return, error or time tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notification {
    /// Tap.
    pub path: Direction,
    /// Notification bits.
    pub mask: u32,
    /// Returned capture address.
    pub output: u64,
    /// Returned injection address.
    pub input: u64,
    /// Recorded bytes.
    pub filled: u16,
    /// Requested buffer length.
    pub requested: u16,
    /// Current sampling rate.
    pub rate: u16,
    /// Output channel count.
    pub channels: u16,
}

impl Notification {
    /// Capture buffer returned.
    pub const OUTPUT: u32 = 1;
    /// Playback buffer returned.
    pub const INPUT: u32 = 2;
    /// Request next buffers for a frame boundary.
    pub const TICK: u32 = 4;
    /// Failed output operation.
    pub const OUTPUT_ERROR: u32 = 8;
    /// Failed input operation.
    pub const INPUT_ERROR: u32 = 16;
    /// Validate the tap, flags and packed length.
    pub fn parse(payload: &[u8]) -> Result<Self> {
        if payload.len() != 32 {
            return Err(Error::Length);
        }
        let path = match get32(payload, 0)? {
            id::HOST_TX => Direction::Tx,
            id::HOST_RX => Direction::Rx,
            _ => return Err(Error::Port),
        };
        let mask = get32(payload, 4)?;
        if mask == 0 || mask & !31 != 0 {
            return Err(Error::Field);
        }
        Ok(Self {
            path,
            mask,
            output: get64(payload, 8)?,
            input: get64(payload, 16)?,
            filled: get16(payload, 24)?,
            requested: get16(payload, 26)?,
            rate: get16(payload, 28)?,
            channels: get16(payload, 30)?,
        })
    }
    /// Whether the DSP has requested a new set of buffers.
    pub const fn tick(self) -> bool {
        self.mask & Self::TICK != 0
    }
}
