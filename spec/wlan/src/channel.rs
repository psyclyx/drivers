//! Frequency conversion and channel geometry.
//! linux: `net/wireless/util.c` ieee80211_channel_to_freq_khz,
//! ieee80211_freq_khz_to_channel, `net/wireless/chan.c`
//! cfg80211_chandef_valid and valid_puncturing_bitmap.

/// WLAN frequency families.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Band {
    /// 2.4 GHz.
    Ghz2,
    /// 5 GHz including the 4.9 GHz channel numbering exception.
    Ghz5,
    /// 6 GHz.
    Ghz6,
}

/// An exact channel or center frequency expressed by channel number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Channel {
    band: Band,
    number: u8,
}
impl Channel {
    /// Accept an unambiguous channel number. Number 2 in the 6 GHz
    /// band is the special 5935 MHz channel.
    pub const fn new(band: Band, number: u8) -> Option<Self> {
        if number == 0
            || number
                > match band {
                    Band::Ghz2 => 14,
                    Band::Ghz5 => 196,
                    Band::Ghz6 => 253,
                }
        {
            return None;
        }
        Some(Self { band, number })
    }
    /// Exact inverse of [`Self::mhz`]. Rejects in-between frequencies.
    pub const fn from_mhz(mhz: u16) -> Option<Self> {
        let (band, n) = match mhz {
            2484 => (Band::Ghz2, 14),
            2412..=2472 => (Band::Ghz2, (mhz - 2407) / 5),
            4910..=4980 => (Band::Ghz5, (mhz - 4000) / 5),
            5005..=5905 => (Band::Ghz5, (mhz - 5000) / 5),
            5935 => (Band::Ghz6, 2),
            5955..=7215 => (Band::Ghz6, (mhz - 5950) / 5),
            _ => return None,
        };
        let channel = Self {
            band,
            number: n as u8,
        };
        if channel.mhz() == mhz {
            Some(channel)
        } else {
            None
        }
    }
    /// Frequency family.
    pub const fn band(self) -> Band {
        self.band
    }
    /// Nonzero channel number.
    pub const fn number(self) -> u8 {
        self.number
    }
    /// Center frequency, MHz.
    pub const fn mhz(self) -> u16 {
        let n = self.number as u16;
        match (self.band, n) {
            (Band::Ghz2, 14) => 2484,
            (Band::Ghz2, _) => 2407 + n * 5,
            (Band::Ghz5, 182..=196) => 4000 + n * 5,
            (Band::Ghz5, _) => 5000 + n * 5,
            (Band::Ghz6, 2) => 5935,
            (Band::Ghz6, _) => 5950 + n * 5,
        }
    }
    /// Six GHz preferred scanning channel.
    pub const fn preferred(self) -> bool {
        matches!(self.band, Band::Ghz6) && self.number % 16 == 5
    }
}

/// Channel width including noncontiguous 80+80 MHz.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Width {
    /// 20 MHz.
    Mhz20,
    /// 40 MHz.
    Mhz40,
    /// 80 MHz.
    Mhz80,
    /// Two nonadjacent 80 MHz segments.
    Mhz80P80,
    /// Contiguous 160 MHz.
    Mhz160,
    /// Contiguous 320 MHz.
    Mhz320,
}
impl Width {
    /// Nominal bandwidth before puncturing.
    pub const fn mhz(self) -> u16 {
        match self {
            Self::Mhz20 => 20,
            Self::Mhz40 => 40,
            Self::Mhz80 => 80,
            Self::Mhz80P80 | Self::Mhz160 => 160,
            Self::Mhz320 => 320,
        }
    }
    /// Bandwidth of the segment containing the primary channel.
    pub const fn segment(self) -> u16 {
        if matches!(self, Self::Mhz80P80) {
            80
        } else {
            self.mhz()
        }
    }
    /// Permitted puncturing patterns for a contiguous channel.
    /// The least significant bit represents the lowest 20 MHz slot.
    pub const fn valid_mask(self, primary: u8, mask: u16) -> bool {
        if primary as u16 >= self.segment() / 20 || mask & (1 << primary) != 0 {
            return false;
        }
        if mask == 0 {
            return true;
        }
        match self {
            Self::Mhz80 => mask < 16 && mask.is_power_of_two(),
            Self::Mhz160 => {
                mask < 256 && (mask.is_power_of_two() || matches!(mask, 0x03 | 0x0c | 0x30 | 0xc0))
            }
            Self::Mhz320 => matches!(
                mask,
                0x0003
                    | 0x000c
                    | 0x0030
                    | 0x00c0
                    | 0x0300
                    | 0x0c00
                    | 0x3000
                    | 0xc000
                    | 0x000f
                    | 0x00f0
                    | 0x0f00
                    | 0xf000
                    | 0xfc00
                    | 0xf300
                    | 0xf0c0
                    | 0xf030
                    | 0xf00c
                    | 0xf003
                    | 0xc00f
                    | 0x300f
                    | 0x0c0f
                    | 0x030f
                    | 0x00cf
                    | 0x003f
            ),
            _ => false,
        }
    }
}

/// Validated channel geometry. This describes spectrum only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Definition {
    primary: Channel,
    center: Channel,
    second: Option<Channel>,
    width: Width,
    position: u8,
    punctured: u16,
}

fn valid_center(channel: Channel, mhz: u16) -> bool {
    let center = channel.mhz();
    match channel.band {
        Band::Ghz2 => mhz == 20 || (mhz == 40 && (2422..=2462).contains(&center)),
        Band::Ghz5 => {
            mhz <= 160
                && ((center - mhz / 2 >= 4900 && center + mhz / 2 <= 4990)
                    || (center - mhz / 2 >= 4995 && center + mhz / 2 <= 5915))
        }
        Band::Ghz6 if center == 5935 => mhz == 20,
        Band::Ghz6 => {
            let low = center - mhz / 2;
            let step = if mhz == 320 { 160 } else { mhz };
            low >= 5945 && center + mhz / 2 <= 7225 && (low - 5945).is_multiple_of(step)
        }
    }
}
impl Definition {
    /// Validate the primary, center frequencies and puncturing bitmap.
    /// For 80+80 the primary must be in the first segment.
    pub fn new(
        primary: Channel,
        center: Channel,
        second: Option<Channel>,
        width: Width,
        punctured: u16,
    ) -> Option<Self> {
        let bw = width.segment();
        if primary.band != center.band || !valid_center(center, bw) {
            return None;
        }
        match (width, second) {
            (Width::Mhz80P80, Some(other))
                if other.band == center.band
                    && valid_center(other, bw)
                    && other.mhz().abs_diff(center.mhz()) > 80 => {}
            (Width::Mhz80P80, _) | (_, Some(_)) => return None,
            _ => {}
        }
        let first = center.mhz() - bw / 2 + 10;
        let delta = primary.mhz().checked_sub(first)?;
        if !delta.is_multiple_of(20) || delta >= bw {
            return None;
        }
        let position = (delta / 20) as u8;
        if !width.valid_mask(position, punctured) {
            return None;
        }
        Some(Self {
            primary,
            center,
            second,
            width,
            position,
            punctured,
        })
    }
    /// Unpunctured 20 MHz definition.
    pub fn single(channel: Channel) -> Option<Self> {
        Self::new(channel, channel, None, Width::Mhz20, 0)
    }
    /// Control channel.
    pub const fn primary(self) -> Channel {
        self.primary
    }
    /// Center of the first segment.
    pub const fn center(self) -> Channel {
        self.center
    }
    /// Other 80 MHz center for 80+80.
    pub const fn second(self) -> Option<Channel> {
        self.second
    }
    /// Nominal width.
    pub const fn width(self) -> Width {
        self.width
    }
    /// Primary index in the lowest-frequency-first 20 MHz sequence.
    pub const fn position(self) -> u8 {
        self.position
    }
    /// Punctured subchannels.
    pub const fn punctured(self) -> u16 {
        self.punctured
    }
    /// Active subchannels in segment order.
    pub fn channels(self) -> impl Iterator<Item = Channel> {
        let bw = self.width.segment();
        [Some(self.center), self.second]
            .into_iter()
            .flatten()
            .flat_map(move |center| {
                (0..bw / 20).filter_map(move |i| {
                    if self.punctured & (1 << i) != 0 {
                        return None;
                    }
                    Channel::from_mhz(center.mhz() - bw / 2 + 10 + i * 20)
                })
            })
    }
}
