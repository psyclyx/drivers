//! Physical audio ports and the clocks consumed by external codecs.
//!
//! An AoC backend can run at a different rate and width from the AP
//! ring. Supply the backend media parameters and actual firmware slot
//! order. Run `serial_audio::Link::check` across connected endpoints
//! before programming clocks or changing routes. The AoC controls its
//! pins when the host enables the corresponding sink or source.
//!
//! linux: aoc_alsa_card.c i2s_hw_params, tdm_hw_params, set_pll_clk,
//! set_sys_clk and the back-end fixup.
use crate::{Error, Format, Invalid, Result};
use serial_audio::{Endpoint, Frame, Idle, Timing};

const FORMAT: Error = Error::Invalid(Invalid::Format);
const CLOCK: Error = Error::Invalid(Invalid::Clock);

/// Physical format for one backend direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Backend<'a> {
    /// Frames per second.
    pub rate_hz: u32,
    /// Container width in bits, including any sample padding.
    pub width: u8,
    /// Slot indices in channel order.
    pub slots: &'a [u8],
}

impl<'a> Backend<'a> {
    /// Construct a backend matching a PCM ring, including four-byte
    /// containers for 24-bit audio. For packed S24_3LE, provide 24 bits
    /// explicitly instead.
    pub fn pcm(format: Format, slots: &'a [u8]) -> Result<Self> {
        if usize::from(format.channels) != slots.len() {
            return Err(FORMAT);
        }
        let backend = Self {
            rate_hz: format.rate_hz,
            width: format.sample.container_bits(),
            slots,
        };
        backend.validate()?;
        Ok(backend)
    }
    fn validate(self) -> Result<()> {
        if !matches!(
            self.rate_hz,
            8000 | 11_025
                | 16_000
                | 22_050
                | 32_000
                | 44_100
                | 48_000
                | 88_200
                | 96_000
                | 176_400
                | 192_000
        ) || !matches!(self.width, 16 | 24 | 32)
            || !(1..=8).contains(&self.slots.len())
        {
            return Err(FORMAT);
        }
        Ok(())
    }
}
/// Physical TDM geometry from the active backend configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slots {
    /// Slots per frame.
    pub count: u8,
    /// Bit clocks per slot.
    pub width: u8,
}

/// Data format on a backend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// Two channels, one slot per physical sample.
    I2s,
    /// One-bit data delay after frame sync.
    DspA(Slots),
    /// No delay after frame sync.
    DspB(Slots),
}

/// Shared serial pin configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port {
    /// Framing and time division.
    pub protocol: Protocol,
    /// AoC supplies both clocks.
    pub provider: bool,
    /// Invert BCLK at the pins.
    pub invert_bit: bool,
    /// Invert frame sync at the pins.
    pub invert_frame: bool,
}

impl Port {
    fn layout(self, backend: Backend<'_>) -> Result<(Frame, u64)> {
        backend.validate()?;
        let (timing, slots) = match self.protocol {
            Protocol::I2s => (
                Timing::I2S,
                Slots {
                    count: backend.slots.len() as u8,
                    width: backend.width,
                },
            ),
            Protocol::DspA(s) => (Timing::DSP_A, s),
            Protocol::DspB(s) => (Timing::DSP_B, s),
        };
        if !matches!(slots.width, 16 | 24 | 32) || !(1..=8).contains(&slots.count) {
            return Err(FORMAT);
        }
        let timing = timing.polarity(self.invert_bit, self.invert_frame);
        let frame =
            Frame::new(timing, backend.rate_hz, slots.count, slots.width).map_err(|_| FORMAT)?;
        if !frame.fits(backend.width) {
            return Err(FORMAT);
        }
        let mask = frame
            .bitmap(backend.slots.iter().copied())
            .map_err(|_| FORMAT)?;
        Ok((frame, mask))
    }
    /// Derive the physical frame and active slot masks, including any
    /// return path. Two directions sharing clocks must agree on physical
    /// timing even when channel counts and valid sample widths differ.
    pub fn endpoint(
        self,
        playback: Option<Backend<'_>>,
        capture: Option<Backend<'_>>,
    ) -> Result<Endpoint> {
        let tx = playback.map(|stream| self.layout(stream)).transpose()?;
        let rx = capture.map(|stream| self.layout(stream)).transpose()?;
        let (frame, _) = tx.or(rx).ok_or(FORMAT)?;
        if rx.is_some_and(|(other, _)| other != frame) {
            return Err(FORMAT);
        }
        Ok(Endpoint {
            frame,
            provider: self.provider,
            tx: tx.map_or(0, |(_, slots)| slots),
            rx: rx.map_or(0, |(_, slots)| slots),
            idle: Idle::Drive,
        })
    }
}
/// Clock source before multiplication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Base {
    /// Sample rate for an MCLK-derived ratio.
    Frame,
    /// Serial bit clock.
    Bit,
    /// Fixed frequency in hertz, required for a PLL reference.
    Fixed(u32),
}

/// Clock multipliers for one CPU or codec DAI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    /// Frequency source.
    pub base: Base,
    /// Input multiplier.
    pub input: u32,
    /// Output multiplier.
    pub output: u32,
}

/// Resolved PLL request in hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pll {
    /// Input frequency.
    pub input: u32,
    /// Output frequency.
    pub output: u32,
}

impl Clock {
    fn frequency(self, frame: Frame, mul: u32) -> Result<u32> {
        let base = match self.base {
            Base::Frame => frame.rate(),
            Base::Bit => frame.bclk(),
            Base::Fixed(rate) => rate,
        };
        base.checked_mul(mul).filter(|&n| n != 0).ok_or(CLOCK)
    }
    /// CPU DAI system clock output in hertz.
    pub fn cpu(self, frame: Frame) -> Result<u32> {
        self.frequency(frame, self.output)
    }
    /// Codec DAI system clock input in hertz.
    pub fn codec(self, frame: Frame) -> Result<u32> {
        self.frequency(frame, self.input)
    }
    /// PLL input and output. Resolve both before touching any clocks.
    pub fn pll(self, frame: Frame) -> Result<Pll> {
        Ok(Pll {
            input: self.codec(frame)?,
            output: self.cpu(frame)?,
        })
    }
}
