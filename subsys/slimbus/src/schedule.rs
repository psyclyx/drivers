//! Presence rates, segment lengths and distribution codes.
//!
//! linux: `drivers/slimbus/stream.c` slim_presence_rate_table,
//! slim_stream_prepare and segdist_codes. See also
//! `drivers/slimbus/slimbus.c` slim_nextdefine_ch, slim_reservemsg_bw
//! and slim_reconfigure_now.
use crate::{Invalid, Result};

/// Cells per superframe. Each cell transports one bit.
pub const CELLS: u32 = 6144;
/// Four cells per slot.
pub const SLOTS: u16 = 1536;
/// The framing information and guide channel always occupy 18 slots.
pub const AVAILABLE: u16 = SLOTS - 18;
/// Table 66 of MIPI SLIMbus 2.0, indexed by presence rate code.
/// Zero entries have no assigned natural frequency.
pub const RATES: [u32; 24] = [
    0, 12_000, 24_000, 48_000, 96_000, 192_000, 384_000, 768_000, 0, 11_025, 22_050, 44_100,
    88_200, 176_400, 352_800, 705_600, 4000, 8000, 16_000, 32_000, 64_000, 128_000, 256_000,
    512_000,
];

/// Bus root clock at maximum clock gear.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Framer(u32);
impl Framer {
    /// Frequency in cells per second.
    pub fn new(root_hz: u32) -> Result<Self> {
        if root_hz == 0 {
            return Err(Invalid::Clock.into());
        }
        Ok(Self(root_hz))
    }
    /// Frequency in cells per second.
    #[must_use]
    pub const fn root_hz(self) -> u32 {
        self.0
    }
    /// Message bandwidth request rounded up to whole slots per superframe
    /// and saturated at one superframe. The manager decides whether the
    /// remaining capacity is sufficient.
    #[must_use]
    pub fn message_slots(self, bits_per_second: u32) -> u16 {
        if bits_per_second >= self.0 {
            return SLOTS;
        }
        (u64::from(bits_per_second) * u64::from(SLOTS)).div_ceil(u64::from(self.0)) as u16
    }
}

/// Direction relative to the device that owns the port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flow {
    /// Device transmits.
    Source,
    /// Device receives.
    Sink,
}
/// Data field format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Data {
    /// No format advertised.
    Undefined = 0,
    /// Linear PCM.
    Lpcm = 1,
    /// IEC 61_937 encoded audio.
    Iec61937 = 2,
    /// Packed pulse-density modulation.
    PackedPdm = 3,
}
/// Auxiliary field format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Aux {
    /// No auxiliary information.
    None = 0,
    /// IEC 60_958 ZCUV tunnelling.
    Iec60958 = 1,
}
/// Requested channel timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Timing {
    /// Prefer isochronous, then choose based on port direction.
    Auto,
    /// Require an exact whole number of representable segments per superframe.
    HardIso,
    /// Source controls presence.
    Pushed,
    /// Sink controls presence.
    Pulled,
}
/// Resolved protocol, independent of the manager's message encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transport {
    /// Every allocated segment carries a sample.
    Iso,
    /// The source indicates sample presence.
    Pushed,
    /// The sink requests samples.
    Pulled,
}
/// One sample on one channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Natural frequency in hertz.
    pub rate: u32,
    /// Bits per sample in whole four-bit slots.
    pub bits: u8,
    /// Data format.
    pub data: Data,
    /// Auxiliary format.
    pub aux: Aux,
    /// Transport requirement.
    pub timing: Timing,
}
impl Format {
    /// LPCM with direction-dependent fallback for fractional rates.
    #[must_use]
    pub const fn pcm(rate: u32, bits: u8) -> Self {
        Self {
            rate,
            bits,
            data: Data::Lpcm,
            aux: Aux::None,
            timing: Timing::Auto,
        }
    }
}

/// Validated demand of one channel at maximum clock gear.
/// The manager chooses the actual gear and offset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Schedule {
    framer: Framer,
    flow: Flow,
    format: Format,
    presence: u8,
    transport: Transport,
    exponent: u8,
    coefficient: u8,
}
impl Schedule {
    /// Compute the smallest valid segment count at least as high as
    /// the requested rate. The count is 1 or 3 times a power of two.
    pub fn new(framer: Framer, flow: Flow, format: Format) -> Result<Self> {
        if format.bits == 0 || !format.bits.is_multiple_of(4) || format.bits > 124 {
            return Err(Invalid::Width.into());
        }
        if format.rate == 0 {
            return Err(Invalid::Rate.into());
        }
        let presence = RATES
            .iter()
            .position(|&rate| rate == format.rate)
            .ok_or(Invalid::Rate)? as u8;
        let scaled = u64::from(format.rate) * u64::from(CELLS);
        let root = u64::from(framer.0);
        let required = scaled.div_ceil(root);
        if required > 768 {
            return Err(Invalid::Capacity.into());
        }
        let (coefficient, exponent) = coefficient(required as u16);
        let exact = (root * u64::from(coefficient)) << exponent == scaled;
        let transport = match format.timing {
            Timing::HardIso if !exact => return Err(Invalid::Timing.into()),
            Timing::HardIso => Transport::Iso,
            Timing::Auto if exact => Transport::Iso,
            Timing::Auto if flow == Flow::Source => Transport::Pulled,
            Timing::Auto | Timing::Pushed => Transport::Pushed,
            Timing::Pulled => Transport::Pulled,
        };
        let schedule = Self {
            framer,
            flow,
            format,
            presence,
            transport,
            exponent,
            coefficient,
        };
        if schedule.segment_slots() > 31 {
            return Err(Invalid::Width.into());
        }
        schedule.cost(1)?;
        Ok(schedule)
    }
    /// Framer used for this computation.
    #[must_use]
    pub const fn framer(self) -> Framer {
        self.framer
    }
    /// Port direction.
    #[must_use]
    pub const fn flow(self) -> Flow {
        self.flow
    }
    /// Sample format.
    #[must_use]
    pub const fn format(self) -> Format {
        self.format
    }
    /// Index into [`RATES`].
    #[must_use]
    pub const fn presence(self) -> u8 {
        self.presence
    }
    /// Selected segment protocol.
    #[must_use]
    pub const fn transport(self) -> Transport {
        self.transport
    }
    /// One or three.
    #[must_use]
    pub const fn coefficient(self) -> u8 {
        self.coefficient
    }
    /// Base-two exponent at the root clock.
    #[must_use]
    pub const fn exponent(self) -> u8 {
        self.exponent
    }
    /// Allocated segments per superframe.
    #[must_use]
    pub const fn multiplier(self) -> u16 {
        (self.coefficient as u16) << self.exponent
    }
    /// Slot interval between consecutive segments.
    #[must_use]
    pub const fn interval(self) -> u16 {
        SLOTS / self.multiplier()
    }
    /// Slots per segment, including the presence indication as needed.
    #[must_use]
    pub const fn segment_slots(self) -> u8 {
        self.format.bits / 4
            + if matches!(self.transport, Transport::Iso) {
                0
            } else {
                1
            }
    }
    /// Compute slot usage before submitting a group.
    pub fn cost(self, channels: usize) -> Result<u16> {
        if channels == 0 {
            return Err(Invalid::Count.into());
        }
        let each = self.multiplier() * u16::from(self.segment_slots());
        if channels > usize::from(AVAILABLE / each) {
            return Err(Invalid::Capacity.into());
        }
        Ok(each * channels as u16)
    }
    /// Encode a non-wrapping segment's offset at maximum gear. For
    /// coefficient one the upper two bits select a third of the interval.
    pub fn distribution(self, offset: u16) -> Result<u16> {
        if offset > self.interval() - u16::from(self.segment_slots()) {
            return Err(Invalid::Capacity.into());
        }
        let base = 0x200 >> self.exponent;
        let high = if self.coefficient == 3 {
            3
        } else {
            offset / base
        };
        Ok(high << 10 | base | offset & (base - 1))
    }
}

/// linux: slim_nextdefine_ch. The precondition bounds the loop to nine
/// reductions. Each step rounds a discarded odd bit up.
fn coefficient(mut segments: u16) -> (u8, u8) {
    debug_assert!((1..=768).contains(&segments));
    let mut exponent = 0;
    while segments > 3 || segments == 2 {
        segments = segments.div_ceil(2);
        exponent += 1;
    }
    (segments as u8, exponent)
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(11)]
fn multiplier_fits_and_covers() {
    let n: u16 = kani::any();
    kani::assume(n > 0 && n <= 768);
    let (c, e) = coefficient(n);
    assert!(c == 1 && e <= 9 || c == 3 && e <= 8);
    let actual = u16::from(c) << e;
    assert!(actual >= n && SLOTS % actual == 0);
    // Immediately preceding representable multiplier.
    let prev = if c == 1 {
        actual * 3 / 4
    } else {
        actual * 2 / 3
    };
    assert!(prev < n);
}
