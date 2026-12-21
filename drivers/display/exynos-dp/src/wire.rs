//! Timing arithmetic, channel status, and information-frame bodies.
//! linux: `cal_9865/dp_reg.c`, `cal_common/dp_cal.h` and `dp_audio/dp_dma.c`.
use crate::{Invalid, Link, Mode, Result, Unsupported};
use hw::BusAddr;

/// HPD, HDCP, GTC and the three AUX clock divisors.
/// linux: OSC_CLK_DIV_* in `cal_9865/regs-dp.h`.
#[must_use]
pub const fn divisors(mhz: u16) -> Option<[u32; 6]> {
    if mhz < 2 || mhz > 256 {
        return None;
    }
    let n = mhz as u32;
    Some([n * 2000, n * 10 - 1, n * 1000 - 1, n - 1, n / 2 - 1, n * 10])
}

/// Bits per color component.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Depth {
    /// Six-bit components.
    Six = 0,
    /// Eight-bit components.
    Eight = 1,
    /// Ten-bit components.
    Ten = 2,
}
impl Depth {
    /// Total bits per RGB pixel.
    #[must_use]
    pub const fn bpp(self) -> u8 {
        18 + (self as u8) * 6
    }
}

/// Video source. Test patterns replace the upstream pixel stream.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Picture {
    /// Normal display engine.
    Raster,
    /// Hardware color bars.
    Bars,
    /// White, gray and black bars.
    Wgb,
    /// Moving white bar.
    Moving,
    /// CTS color ramp.
    Ramp,
    /// CTS alternating vertical lines.
    Lines,
    /// CTS color square, full range.
    Square,
    /// CTS color square, limited range.
    LimitedSquare,
}

/// Input format of a single progressive RGB stream.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Video {
    /// Pixel clock, sync edges and totals.
    pub mode: Mode,
    /// Bits per component.
    pub depth: Depth,
    /// Limited-range RGB input.
    pub limited: bool,
    /// CTA video identification code, zero when unspecified.
    pub vic: u8,
    /// Source of pixels.
    pub picture: Picture,
}
impl Video {
    /// Full-range video with unspecified CTA code.
    #[must_use]
    pub const fn rgb(mode: Mode, depth: Depth) -> Self {
        Self {
            mode,
            depth,
            limited: false,
            vic: 0,
            picture: Picture::Raster,
        }
    }
    /// Input range, including CTS pattern overrides.
    #[must_use]
    pub const fn limited(self) -> bool {
        match self.picture {
            Picture::LimitedSquare => true,
            Picture::Lines | Picture::Ramp | Picture::Square => false,
            _ => self.limited,
        }
    }
    /// Validate ordered sync edges and calculate the transport settings.
    pub fn transport(self, link: Link) -> Result<Transport> {
        let m = self.mode;
        if m.interlace {
            return Err(Unsupported::Interlace.into());
        }
        if !m.valid_raster() || m.clock_khz < 4 || self.vic > 127 {
            return Err(Invalid::Mode.into());
        }
        Transport::new(link, m.clock_khz, self.depth)
    }
    /// AVI payload without the HDMI header or checksum. The caller
    /// selects the VIC. The active aspect is derived from the raster.
    #[must_use]
    pub const fn avi(self) -> [u8; 13] {
        let w = self.mode.hdisplay as u32;
        let h = self.mode.vdisplay as u32;
        let aspect = if w * 9 == h * 16 {
            2
        } else if w * 3 == h * 4 {
            1
        } else {
            0
        };
        let mut data = [0; 13];
        data[0] = 0x12;
        data[1] = (aspect << 4) | 8;
        data[2] = if self.limited() { 4 } else { 8 };
        data[3] = self.vic;
        data
    }
}
/// Source product description, supplied by the caller.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Product {
    /// Eight ASCII vendor bytes.
    pub vendor: [u8; 8],
    /// Sixteen ASCII product bytes.
    pub product: [u8; 16],
    /// Source device information byte.
    pub source: u8,
}
impl Product {
    /// SPD payload including the source information byte.
    #[must_use]
    pub fn packet(self) -> [u8; 25] {
        let mut out = [0; 25];
        out[..8].copy_from_slice(&self.vendor);
        out[8..24].copy_from_slice(&self.product);
        out[24] = self.source;
        out
    }
}
/// Link symbol rate in Hz with the average 0.25% spread adjustment.
#[must_use]
pub const fn symbol_hz(link: Link) -> u32 {
    let raw = link.rate.symbol_khz() * 1000;
    if link.spread {
        raw / 10_000 * 9975
    } else {
        raw
    }
}
/// Fixed-point active symbols per 32-symbol transfer unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transport {
    /// MVID and NVID in kHz.
    pub mn: [u32; 2],
    /// Whole symbols.
    pub whole: u32,
    /// Remainder in billionths of a symbol.
    pub fraction: u32,
    /// Mapping FIFO start threshold.
    pub threshold: u32,
}
impl Transport {
    /// linux: dp_reg_set_video_clock and dp_reg_set_active_symbol. Retain
    /// the kHz fraction through division and scale the remainder separately
    /// to bound intermediates. Reserve FEC overhead before computing TU.
    pub fn new(link: Link, khz: u32, depth: Depth) -> Result<Self> {
        let ls = symbol_hz(link) / 1000;
        let mut bandwidth = u64::from(ls) * 8 * link.lanes as u64;
        if link.fec {
            bandwidth = bandwidth * 976 / 1000;
        }
        let stream = u64::from(khz) * u64::from(depth.bpp());
        if stream == 0 || stream > bandwidth {
            return Err(Invalid::Bandwidth.into());
        }
        let whole = u32::try_from(stream * 32 / bandwidth).map_err(|_| Invalid::Bandwidth)?;
        let fraction = u32::try_from((stream * 32 % bandwidth) * 1_000_000_000 / bandwidth)
            .map_err(|_| Invalid::Bandwidth)?;
        let threshold = match whole {
            0..=2 => 7,
            3..=5 => 8,
            _ => 9,
        };
        Ok(Self {
            mn: [khz, ls],
            whole,
            fraction,
            threshold,
        })
    }
}

/// 8b/10b compliance patterns, distinct from training patterns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quality {
    /// Normal operation.
    Normal,
    /// Repeating D10.2.
    D10_2,
    /// Symbol error measurement.
    ErrorCount,
    /// Pseudo-random sequence.
    Prbs7,
    /// Host or receiver supplied pattern, low byte first.
    Custom([u8; 10]),
    /// HBR2 eye diagram pattern.
    Cp2520,
}
impl Quality {
    /// PCS_TEST_PATTERN_CONTROL and scrambling bypass.
    #[must_use]
    pub const fn encode(self) -> (u32, bool) {
        match self {
            Self::Normal => (0, false),
            Self::D10_2 => (1, true),
            Self::ErrorCount => (2, false),
            Self::Prbs7 => (3, true),
            Self::Custom(_) => (4, true),
            Self::Cp2520 => (5, false),
        }
    }
}

/// PCM clock index used by the link transmitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Sampling {
    /// 32 kHz.
    Hz32000,
    /// 44.1 kHz.
    Hz44100,
    /// 48 kHz.
    Hz48000,
    /// 88.2 kHz.
    Hz88200,
    /// 96 kHz.
    Hz96000,
    /// 176.4 kHz.
    Hz176400,
    /// 192 kHz.
    Hz192000,
}
impl Sampling {
    /// Sample clock in Hz.
    #[must_use]
    pub const fn hz(self) -> u32 {
        [32_000, 44_100, 48_000, 88_200, 96_000, 176_400, 192_000][self as usize]
    }
    /// Asynchronous M and N. Round the 512 × sample clock ratio for
    /// N=32768 directly, avoiding the transposed HBR/96 kHz table entry.
    #[must_use]
    pub fn mn(self, link: Link) -> [u32; 2] {
        let ls = u64::from(link.rate.symbol_khz()) * 1000;
        let m = (u64::from(self.hz()) * 512 * 32768 + ls / 2) / ls;
        [u32::try_from(m).unwrap_or(u32::MAX), 32768]
    }
}
/// PCM container and number of significant bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Two 16-bit samples per DMA word.
    Packed16,
    /// 16 bits in a 32-bit word.
    Word16,
    /// 20 bits in a 32-bit word.
    Word20,
    /// 24 bits in a 32-bit word.
    Word24,
}
impl Format {
    /// PCM_SIZE.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::Packed16 | Self::Word16 => 0,
            Self::Word20 => 1,
            Self::Word24 => 2,
        }
    }
    /// WORD_LENGTH and WORD_MAX.
    #[must_use]
    pub const fn status(self) -> u32 {
        match self {
            Self::Packed16 | Self::Word16 => 2,
            Self::Word20 => 10,
            Self::Word24 => 11,
        }
    }
}

/// Interleaved linear PCM playback format.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Audio {
    /// Sample rate.
    pub rate: Sampling,
    /// Number of significant bits and container size.
    pub format: Format,
    /// Channel count, 2 through 8.
    pub channels: u8,
    /// CTA speaker allocation byte.
    pub allocation: u8,
}
impl Audio {
    /// Conventional stereo channel assignment.
    #[must_use]
    pub const fn stereo(rate: Sampling, format: Format) -> Self {
        Self {
            rate,
            format,
            channels: 2,
            allocation: 0,
        }
    }
    /// DMA request geometry. Every PCM frame must contain a whole
    /// number of 32-bit FIFO entries.
    pub fn fifo(self, addr: BusAddr) -> Result<dma::Peripheral> {
        if !(2..=8).contains(&self.channels) {
            return Err(Invalid::Format.into());
        }
        let burst = if self.format == Format::Packed16 {
            if !self.channels.is_multiple_of(2) {
                return Err(Invalid::Format.into());
            }
            self.channels / 2
        } else {
            self.channels
        };
        Ok(dma::Peripheral {
            addr,
            width: 4,
            burst,
        })
    }
    /// Audio information-frame payload. Signal the actual channel count,
    /// frequency and sample size to downstream converters.
    pub fn packet(self) -> Result<[u8; 10]> {
        self.fifo(BusAddr(0))?;
        let mut data = [0; 10];
        data[0] = 0x10 | (self.channels - 1);
        data[1] = ((self.rate as u8 + 1) << 2) | (self.format.code() + 1);
        data[3] = self.allocation;
        Ok(data)
    }
    /// Check one CTA extension for a matching LPCM short audio
    /// descriptor or basic stereo capability. A malformed data block
    /// cannot extend into the detailed timings or checksum.
    #[must_use]
    pub fn supported(self, cta: &[u8; 128]) -> bool {
        if cta[0] != 2 || self.packet().is_err() {
            return false;
        }
        let end = match cta[2] {
            0 => 4,
            n @ 4..=127 => usize::from(n),
            _ => return false,
        };
        let mut blocks = &cta[4..end];
        let mut found = cta[3] & 0x40 != 0
            && self.channels == 2
            && self.rate as u8 <= Sampling::Hz48000 as u8
            && self.format.code() == 0;
        while let Some((&tag, rest)) = blocks.split_first() {
            let Some((data, next)) = rest.split_at_checked(usize::from(tag & 31)) else {
                return false;
            };
            if tag >> 5 == 1 {
                let (descriptors, tail) = data.as_chunks::<3>();
                if !tail.is_empty() {
                    return false;
                }
                found |= descriptors.iter().any(|sad| {
                    sad[0] >> 3 == 1
                        && (sad[0] & 7) + 1 >= self.channels
                        && sad[1] & (1 << self.rate as u8) != 0
                        && sad[2] & (1 << self.format.code()) != 0
                });
            }
            blocks = next;
        }
        found
    }
}
