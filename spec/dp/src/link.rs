//! Main-link settings and receiver capabilities.
use crate::{Error, Pattern, Result, dpcd};
use core::time::Duration;

/// Lane rate in units of 270 Mbit/s.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Rate {
    /// 1.62 Gbit/s.
    Rbr = 6,
    /// 2.7 Gbit/s.
    Hbr = 10,
    /// 5.4 Gbit/s.
    Hbr2 = 20,
    /// 8.1 Gbit/s.
    Hbr3 = 30,
}
impl Rate {
    /// Decode DP_MAX_LINK_RATE or DP_LINK_BW_SET.
    pub const fn parse(code: u8) -> Result<Self> {
        match code {
            6 => Ok(Self::Rbr),
            10 => Ok(Self::Hbr),
            20 => Ok(Self::Hbr2),
            30 => Ok(Self::Hbr3),
            _ => Err(Error::Rate(code)),
        }
    }
    /// 10-bit symbols per millisecond, per lane.
    #[must_use]
    pub const fn symbol_khz(self) -> u32 {
        self as u32 * 27_000
    }
    /// Next lower standardized lane rate.
    #[must_use]
    pub const fn lower(self) -> Option<Self> {
        match self {
            Self::Rbr => None,
            Self::Hbr => Some(Self::Rbr),
            Self::Hbr2 => Some(Self::Hbr),
            Self::Hbr3 => Some(Self::Hbr2),
        }
    }
}

/// Active lane count.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Lanes {
    /// One lane.
    One = 1,
    /// Two lanes.
    Two = 2,
    /// Four lanes.
    Four = 4,
}
impl Lanes {
    /// Decode a lane count with the capability flags removed.
    pub const fn parse(count: u8) -> Result<Self> {
        match count {
            1 => Ok(Self::One),
            2 => Ok(Self::Two),
            4 => Ok(Self::Four),
            _ => Err(Error::Lanes(count)),
        }
    }
    /// Mask of active logical lanes.
    #[must_use]
    pub const fn mask(self) -> u8 {
        (1 << self as u8) - 1
    }
    /// Number of entries in a per-lane buffer.
    #[must_use]
    pub const fn count(self) -> usize {
        self as usize
    }
}

/// Transport settings shared by transmitter, PHY and receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    /// Per-lane bit rate.
    pub rate: Rate,
    /// Number of active lanes.
    pub lanes: Lanes,
    /// Enhanced framing.
    pub enhanced: bool,
    /// Spread spectrum clocking.
    pub spread: bool,
    /// Forward error correction.
    pub fec: bool,
}
impl Link {
    /// Basic link with all optional features disabled.
    #[must_use]
    pub const fn new(rate: Rate, lanes: Lanes) -> Self {
        Self {
            rate,
            lanes,
            enhanced: false,
            spread: false,
            fec: false,
        }
    }
    /// DP_LINK_BW_SET and DP_LANE_COUNT_SET.
    #[must_use]
    pub const fn config(self) -> [u8; 2] {
        [
            self.rate as u8,
            (self.lanes as u8) | ((self.enhanced as u8) << 7),
        ]
    }
    /// DP_DOWNSPREAD_CTRL and DP_MAIN_LINK_CHANNEL_CODING_SET.
    #[must_use]
    pub const fn coding(self) -> [u8; 2] {
        [(self.spread as u8) << 4, 1]
    }
    /// Maximum payload kbit/s after coding and, optionally, FEC.
    /// Blanking and secondary data also consume link bandwidth.
    #[must_use]
    pub const fn payload_kbps(self) -> u32 {
        let raw = self.rate.symbol_khz() * 8 * self.lanes as u32;
        if self.fec { raw / 1000 * 976 } else { raw }
    }
    /// An upper bound on whether a stream fits. Callers apply additional
    /// guard intervals, blanking constraints and audio overhead separately.
    #[must_use]
    pub const fn fits(self, pixel_khz: u32, bits_per_pixel: u8) -> bool {
        pixel_khz != 0
            && bits_per_pixel != 0
            && pixel_khz <= self.payload_kbps() / bits_per_pixel as u32
    }
    /// Next combination when lowering rate first, then halving lane count
    /// and starting again at `maximum`. The sequence always terminates.
    #[must_use]
    pub const fn lower(self, maximum: Rate) -> Option<Self> {
        if let Some(rate) = self.rate.lower() {
            return Some(Self { rate, ..self });
        }
        let lanes = match self.lanes {
            Lanes::One => return None,
            Lanes::Two => Lanes::One,
            Lanes::Four => Lanes::Two,
        };
        Some(Self {
            lanes,
            rate: maximum,
            ..self
        })
    }
}

/// Receiver capabilities in the first fifteen DPCD bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sink {
    /// BCD DPCD revision.
    pub rev: u8,
    /// Maximum supported lane rate.
    pub rate: Rate,
    /// Maximum number of lanes.
    pub lanes: Lanes,
    /// Supports training pattern 3.
    pub tps3: bool,
    /// Supports training pattern 4.
    pub tps4: bool,
    /// Supports enhanced framing.
    pub enhanced: bool,
    /// Supports 0.5% downspread.
    pub spread: bool,
    /// Can train without AUX handshakes.
    pub fast_training: bool,
    /// A downstream port is present.
    pub branch: bool,
    /// Number of downstream ports.
    pub ports: u8,
    /// DP_TRAINING_AUX_RD_INTERVAL, excluding its extension flag.
    pub interval: u8,
    /// Additional receiver capabilities at 0x2200.
    pub extended: bool,
}
impl Sink {
    /// Parse the receiver capability block for either an SST sink or branch.
    pub fn parse(raw: &[u8]) -> Result<Self> {
        if raw.len() < dpcd::CAP_SIZE {
            return Err(Error::Short);
        }
        let rev = raw[0];
        if !(0x10..=0x14).contains(&rev) && !(0x20..=0x21).contains(&rev) {
            return Err(Error::Revision(rev));
        }
        Ok(Self {
            rev,
            rate: Rate::parse(raw[1])?,
            lanes: Lanes::parse(raw[2] & 31)?,
            tps3: rev >= 0x12 && raw[2] & 64 != 0,
            tps4: rev >= 0x14 && raw[3] & 128 != 0,
            enhanced: rev >= 0x11 && raw[2] & 128 != 0,
            spread: raw[3] & 1 != 0,
            fast_training: raw[3] & 64 != 0,
            branch: raw[5] & 1 != 0,
            ports: raw[7] & 15,
            interval: raw[14] & 127,
            extended: raw[14] & 128 != 0,
        })
    }
    /// Intersect source limits with the receiver block. Pass the separately
    /// probed FEC capability bit in `fec`.
    #[must_use]
    pub fn negotiate(self, source: Link, fec: bool) -> Link {
        Link {
            rate: source.rate.min(self.rate),
            lanes: source.lanes.min(self.lanes),
            enhanced: source.enhanced && self.enhanced,
            spread: source.spread && self.spread,
            fec: source.fec && self.rev >= 0x14 && fec,
        }
    }
    /// Strongest available equalization pattern.
    #[must_use]
    pub const fn equalizer(self) -> Pattern {
        if self.tps4 {
            Pattern::Tps4
        } else if self.tps3 {
            Pattern::Tps3
        } else {
            Pattern::Tps2
        }
    }
    /// Delay before a receiver status read with legacy channel coding.
    /// Reserved intervals are capped at the longest defined interval.
    /// linux: `drm_dp_helper.c` __read_delay.
    #[must_use]
    pub const fn delay(self, clock_recovery: bool) -> Duration {
        if clock_recovery && (self.rev >= 0x14 || self.interval == 0) {
            return Duration::from_micros(100);
        }
        match self.interval {
            0 => Duration::from_micros(400),
            1..=4 => Duration::from_millis(4 * self.interval as u64),
            _ => Duration::from_millis(16),
        }
    }
}
