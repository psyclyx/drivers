//! TPG 1.0.1 image geometry and packet words. Layout follows
//! `cam_top_tpg_get_format`, `cam_top_tpg_ver1_start` and
//! `cam_top_tpg101.h`. Payload names follow `csid_testgen_modes`
//! in mainline `camss-csid.c`.
use crate::{Invalid, Result, Unsupported};
use csi2::{Bayer, Lanes, Phy, Raw};
use hw::{Bound, time::us};

/// Control readback.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Enable or disable latching.
    pub enable: Bound,
}
impl Timeouts {
    /// Linux does not delay between the enable and version accesses.
    pub const LINUX: Self = Self {
        enable: Bound::new(us(0), us(0)),
    };
}

/// Generator timing relative to the active image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Blanking {
    /// Horizontal count, in generator clocks.
    pub horizontal: u16,
    /// Vertical line count.
    pub vertical: u16,
    /// Additional VBI configuration word.
    pub vbi: u32,
}
impl Blanking {
    /// Linux fallback values.
    pub const LINUX: Self = Self {
        horizontal: 500,
        vertical: 600,
        vbi: 0xafff,
    };
    /// Pack the VC_CFG1 fields.
    #[inline]
    pub fn word(self) -> Result<u32> {
        if self.horizontal > 4095 || self.vertical > 4095 {
            return Err(Invalid::Blanking.into());
        }
        Ok(u32::from(self.horizontal) | (u32::from(self.vertical) << 12))
    }
}

/// Shared bar rendering mode.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Bars {
    /// Ordinary color bars.
    #[default]
    Normal,
    /// Fixed monochrome bar selector used by the v1 driver.
    Single,
    /// Split pattern.
    Split,
}
impl Bars {
    /// Color-bar control register.
    #[must_use]
    pub const fn word(self) -> u32 {
        match self {
            Self::Normal => 0,
            Self::Single => 5,
            Self::Split => 32,
        }
    }
}
/// Payload for each data type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pattern {
    /// Incrementing ramp.
    Incrementing,
    /// Alternating 0x55 and 0xaa.
    Alternating,
    /// All zeros.
    Zeros,
    /// All ones.
    Ones,
    /// Seeded pseudo-random.
    Random,
    /// Repeated user byte.
    User(u8),
    /// Complex pattern.
    Complex,
    /// Color box.
    Box,
    /// Shared color bars.
    Bars,
}
impl Pattern {
    /// Payload mode with optional user data.
    #[must_use]
    pub const fn word(self) -> u32 {
        match self {
            Self::Incrementing => 0,
            Self::Alternating => 1,
            Self::Zeros => 2,
            Self::Ones => 3,
            Self::Random => 4,
            Self::User(v) => 5 | ((v as u32) << 4),
            Self::Complex => 6,
            Self::Box => 7,
            Self::Bars => 8,
        }
    }
}

/// One long-packet source on the common VC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    /// CSI data type and encoder precision.
    pub raw: Raw,
    /// Active samples per line.
    pub width: u16,
    /// Lines per frame.
    pub height: u16,
    /// Payload selector.
    pub pattern: Pattern,
}
impl Slot {
    /// Register words in geometry, data type and payload order.
    #[inline]
    pub fn words(self) -> Result<[u32; 3]> {
        let code = match self.raw {
            Raw::Bits6 => 0,
            Raw::Bits8 => 1,
            Raw::Bits10 => 2,
            Raw::Bits12 => 3,
            Raw::Bits14 => 4,
            Raw::Bits16 => 5,
            other => return Err(Unsupported::Format(other.bits()).into()),
        };
        if self.height == 0
            || self.height > 0x3fff
            || self.raw.word_count(u32::from(self.width)).is_none()
        {
            return Err(Invalid::Geometry.into());
        }
        Ok([
            u32::from(self.width) << 16 | u32::from(self.height),
            u32::from(self.raw.dt().bits()),
            (code << 16) | self.pattern.word(),
        ])
    }
}

/// Fixed generator program. The physical lane order is handled by the receiver.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Index of the generator in the shared TOP mux.
    pub index: u8,
    /// Signaling mode and active lane count.
    pub lanes: Lanes,
    /// Common virtual channel, 0 to 15.
    pub vc: u8,
    /// One to four distinct data types in consecutive slots.
    pub slots: [Option<Slot>; 4],
    /// Timing.
    pub blanking: Blanking,
    /// Pixel phase.
    pub bayer: Bayer,
    /// Shared color mode.
    pub bars: Bars,
    /// LFSR initial value.
    pub seed: u32,
    /// Optional hardware revision check.
    pub expected: Option<u32>,
    /// Enable and disable watchdog.
    pub timeouts: Timeouts,
}
impl Config {
    /// Single data type with Linux timing defaults.
    #[must_use]
    pub const fn new(index: u8, lanes: Lanes, vc: u8, first: Slot) -> Self {
        Self {
            index,
            lanes,
            vc,
            slots: [Some(first), None, None, None],
            blanking: Blanking::LINUX,
            bayer: Bayer::Rggb,
            bars: Bars::Normal,
            seed: 0x1234_5678,
            expected: None,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Fully validate the program before MMIO.
    pub fn plan(&self) -> Result<Plan> {
        let mux = 1u32
            .checked_shl(u32::from(self.index))
            .ok_or(Invalid::Index(self.index))?;
        if self.vc > 15 {
            return Err(Invalid::Channel(self.vc).into());
        }
        if self.seed == 0 {
            return Err(Invalid::Seed.into());
        }
        let b = self.timeouts.enable;
        if b.poll.is_zero() && !b.limit.is_zero() {
            return Err(Invalid::Interval.into());
        }
        let mut words = [[0; 3]; 4];
        let mut n = 0;
        let mut types = 0u64;
        for (i, slot) in self.slots.iter().enumerate() {
            if let Some(slot) = slot {
                let bit = 1u64 << slot.raw.dt().bits();
                if i != n || types & bit != 0 {
                    return Err(Invalid::Slots.into());
                }
                types |= bit;
                words[i] = slot.words()?;
                n += 1;
            }
        }
        let count = match n {
            1 => 0,
            2 => 3,
            3 => 1,
            4 => 2,
            _ => return Err(Invalid::Slots.into()),
        };
        Ok(Plan {
            mux,
            ctrl: 7
                | (u32::from(self.lanes.phy() == Phy::Cphy) << 3)
                | (u32::from(self.lanes.count() - 1) << 4),
            vc: [u32::from(self.vc) | (count << 8), self.blanking.word()?],
            slots: words,
            phase: match self.bayer {
                Bayer::Rggb => 0,
                Bayer::Grbg => 1,
                Bayer::Bggr => 2,
                Bayer::Gbrg => 3,
            },
        })
    }
}

/// Validated field encodings for diagnostics and tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Mask of the selected TOP bit.
    pub mux: u32,
    /// Source enable, frame packet enables, PHY and lanes.
    pub ctrl: u32,
    /// VC_CFG0 and VC_CFG1.
    pub vc: [u32; 2],
    /// Rows of geometry, data type and payload. Unused slots are zero.
    pub slots: [[u32; 3]; 4],
    /// Common generation configuration.
    pub phase: u32,
}
