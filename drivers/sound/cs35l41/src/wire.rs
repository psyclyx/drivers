//! Clock, boost, PCM and routing fields from cs35l41.c and cs35l41.h.
use crate::{Error, Invalid, Options, Result, Unsupported};
use serial_audio::{Endpoint, Frame, Idle, Timing};
/// Multi-device boost configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sharing {
    /// One inductor per amplifier.
    Independent,
    /// Drives the shared boost supply.
    Active,
    /// Uses the active channel's supply.
    Passive,
}

/// Physical converter components and limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Boost {
    /// Inductance in nH.
    pub inductor_nh: u16,
    /// Output capacitance in µF.
    pub capacitor_uf: u16,
    /// Peak current limit, rounded down in 50 mA steps.
    pub peak_ma: u16,
    /// Optional boost voltage, rounded down in 50 mV steps.
    pub voltage_mv: Option<u16>,
    /// Multi-device arrangement.
    pub sharing: Sharing,
}

/// Boost register fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Converter {
    /// Packed K1 and K2.
    pub coefficient: u16,
    /// Slope and inductor index.
    pub slope: u16,
    /// Peak-current field.
    pub peak: u8,
    /// Optional voltage code.
    pub voltage: Option<u8>,
}

impl Boost {
    /// Mixer current code, rounded down in 50 mA steps. The application
    /// may only select levels within its configured hardware ceiling.
    /// linux: cs35l41_bp_current_limit_put.
    pub const fn limit(self, peak_ma: u16) -> Option<u8> {
        if peak_ma < 800 || peak_ma > 4500 || peak_ma > self.peak_ma {
            return None;
        }
        Some(((peak_ma - 800) / 50) as u8)
    }
    /// linux: cs35l41_boost_config, cs35l41_handle_of_data.
    pub const fn encode(self) -> Option<Converter> {
        let (index, slope) = match self.inductor_nh {
            1000 => (0, 0x7500),
            1200 => (1, 0x6b00),
            1500 => (2, 0x3b00),
            2200 => (3, 0x2800),
            _ => return None,
        };
        let coefficient = match self.capacitor_uf {
            0 => return None,
            1..=19 if index < 2 => 0x2424,
            1..=19 => 0x4840,
            20..=50 => 0x4932,
            51..=100 => 0x6632,
            101..=200 => 0xa34f,
            _ => 0xea57,
        };
        if self.peak_ma < 1600 || self.peak_ma > 4500 {
            return None;
        }
        let voltage = match self.voltage_mv {
            Some(mv @ 2550..=11000) => Some(((mv - 2550) / 50 + 1) as u8),
            Some(_) => return None,
            None => None,
        };
        Some(Converter {
            coefficient,
            slope: slope | index,
            peak: ((self.peak_ma - 1600) / 50 + 16) as u8,
            voltage,
        })
    }
}
/// PLL source selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reference {
    /// Serial bit clock.
    Serial = 0,
    /// Frame clock.
    Frame = 1,
    /// Internal reference.
    SelfClock = 3,
    /// PDM input.
    Pdm = 4,
    /// MCLK pin.
    Master = 5,
}

/// PLL input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    /// Reference signal.
    pub source: Reference,
    /// Input frequency.
    pub hz: u32,
}

/// PLL frequency code and frame monitor windows.
/// linux: cs35l41_pll_sysclk, cs35l41_fs_mon and cs35l41_dai_set_sysclk.
pub const fn clocks(hz: u32) -> Option<(u8, u32)> {
    let (code, fs1, fs2) = match hz {
        32_768 => (0, 2254, 3754),
        8_000 => (1, 9220, 15364),
        11_025 => (2, 6148, 10244),
        12_000 => (3, 6148, 10244),
        16_000 => (4, 4612, 7684),
        22_050 => (5, 3076, 5124),
        24_000 => (6, 3076, 5124),
        32_000 => (7, 2308, 3844),
        44_100 => (8, 1540, 2564),
        48_000 => (9, 1540, 2564),
        88_200 => (10, 772, 1284),
        96_000 => (11, 772, 1284),
        128_000 => (12, 580, 964),
        176_400 => (13, 388, 644),
        192_000 => (14, 388, 644),
        256_000 => (15, 292, 484),
        352_800 => (16, 196, 324),
        384_000 => (17, 196, 324),
        512_000 => (18, 148, 244),
        705_600 => (19, 100, 164),
        750_000 => (20, 100, 164),
        768_000 => (21, 100, 164),
        1_000_000 => (22, 76, 124),
        1_024_000 => (23, 76, 124),
        1_200_000 => (24, 64, 104),
        1_411_200 => (25, 52, 84),
        1_500_000 => (26, 52, 84),
        1_536_000 => (27, 52, 84),
        2_000_000 => (28, 40, 64),
        2_048_000 => (29, 40, 64),
        2_400_000 => (30, 34, 54),
        2_822_400 => (31, 28, 44),
        3_000_000 => (32, 28, 44),
        3_072_000 => (33, 28, 44),
        3_200_000 => (34, 27, 42),
        4_000_000 => (35, 22, 34),
        4_096_000 => (36, 22, 34),
        4_800_000 => (37, 19, 29),
        5_644_800 => (38, 16, 24),
        6_000_000 => (39, 16, 24),
        6_144_000 => (40, 16, 24),
        6_250_000 => (41, 16, 36),
        6_400_000 => (42, 16, 36),
        6_500_000 => (43, 16, 36),
        6_750_000 => (44, 16, 36),
        7_526_400 => (45, 16, 36),
        8_000_000 => (46, 16, 36),
        8_192_000 => (47, 16, 36),
        9_600_000 => (48, 16, 36),
        11_289_600 => (49, 16, 36),
        12_000_000 => (50, 16, 36),
        12_288_000 => (51, 16, 36),
        12_500_000 => (52, 16, 36),
        12_800_000 => (53, 16, 36),
        13_000_000 => (54, 16, 36),
        13_500_000 => (55, 16, 36),
        19_200_000 => (56, 16, 36),
        22_579_200 => (57, 16, 36),
        24_000_000 => (58, 16, 36),
        24_576_000 => (59, 16, 36),
        25_000_000 => (60, 16, 36),
        25_600_000 => (61, 16, 36),
        26_000_000 => (62, 16, 36),
        27_000_000 => (63, 16, 36),
        _ => return None,
    };
    Some((code, fs1 | ((fs2 << 12) & 0x00ff_f800)))
}
/// GLOBAL_FS field. linux: cs35l41_fs_rates.
pub const fn rate(hz: u32) -> Option<u8> {
    Some(match hz {
        12_000 => 1,
        24_000 => 2,
        48_000 => 3,
        96_000 => 4,
        192_000 => 5,
        11_025 => 9,
        22_050 => 10,
        44_100 => 11,
        88_200 => 12,
        176_400 => 13,
        8_000 => 17,
        16_000 => 18,
        32_000 => 19,
        _ => return None,
    })
}
/// ASP monitor source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// Drive zeros on an enabled lane.
    Zero = 0,
    /// First received channel.
    Rx1 = 0x08,
    /// Second received channel.
    Rx2 = 0x09,
    /// Speaker voltage.
    Voltage = 0x18,
    /// Speaker current.
    Current = 0x19,
    /// VP.
    Supply = 0x28,
    /// VBST.
    Boost = 0x29,
    /// First DSP output.
    Dsp1 = 0x32,
    /// Second DSP output.
    Dsp2 = 0x33,
}

impl Source {
    /// ADCs needed for direct monitor capture.
    pub const fn monitor(self) -> u32 {
        match self {
            Self::Voltage => 1 << 12,
            Self::Current => 1 << 13,
            Self::Supply => 1 << 8,
            Self::Boost => 1 << 9,
            _ => 0,
        }
    }
}
/// Audio serial protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// DSP A with a one-bit delay.
    DspA,
    /// Two-slot I²S.
    I2s,
}

/// Main signal path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// Direct ASP RX1 without DSP.
    Direct,
    /// DSP TX1 through CSPL.
    Protected,
    /// Capture only. Amplifier disabled.
    Monitor,
}

/// One enabled ASP output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tx {
    /// Slot in a frame.
    pub slot: u8,
    /// Monitor or DSP signal.
    pub source: Source,
}

/// ASP stream and clocking.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// PCM sample rate in Hz.
    pub rate_hz: u32,
    /// Physical slot width in bits.
    pub width: u8,
    /// Valid input bits, capped at 24 inside the IC.
    pub word: u8,
    /// Slots per frame.
    pub slots: u8,
    /// Slot numbers for RX1 and RX2.
    pub rx: [u8; 2],
    /// Transmit lanes, disabled when absent.
    pub tx: [Option<Tx>; 4],
    /// DSP A or I²S.
    pub protocol: Format,
    /// Drive SCLK and LRCLK.
    pub master: bool,
    /// Invert bit clock.
    pub invert_bit: bool,
    /// Invert frame clock.
    pub invert_frame: bool,
    /// PLL reference.
    pub reference: Clock,
}

/// Validated ASP register image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fields {
    /// PLL code.
    pub clock: u8,
    /// Frame monitor.
    pub monitor: u32,
    /// Sample rate code.
    pub rate: u8,
    /// SP_FORMAT fields.
    pub format: u32,
    /// Serial audio word length.
    pub word: u8,
    /// Receive slot word.
    pub rx: u32,
    /// Transmit slot word.
    pub tx: u32,
    /// Enabled transmit lanes.
    pub lanes: u32,
    /// Required monitor ADCs.
    pub adcs: u32,
    /// A transmit lane requires the DSP.
    pub dsp: bool,
}

impl Stream {
    /// Validate the complete stream before touching the PLL.
    /// linux: cs35l41_pcm_hw_params, cs35l41_set_dai_fmt.
    pub fn fields(self) -> Result<Fields> {
        self.compile().map(|(fields, _)| fields)
    }
    /// Check the same PLL and ASP constraints as [`Self::fields`], and
    /// return this amplifier's serial pin usage. Use the actual configured
    /// [`Options`]. The return wire is conservatively considered driven
    /// unless SDOUT releases all unused slots and releases the line during
    /// power transitions. For a physically disconnected SDOUT the caller
    /// can omit its transmit slots and set idle to high impedance.
    pub fn endpoint(self, options: &Options) -> Result<Endpoint> {
        let (_, mut ep) = self.compile()?;
        ep.idle = match options.hiz {
            Some(3) => Idle::Release,
            Some(2) if ep.tx == 0 => Idle::Release,
            None | Some(0..=2) => Idle::Drive,
            Some(_) => return Err(Error::Invalid(Invalid::Frame)),
        };
        Ok(ep)
    }
    fn compile(self) -> Result<(Fields, Endpoint)> {
        let frame = Error::Invalid(Invalid::Frame);
        if !matches!(self.width, 16 | 24 | 32) || !matches!(self.word, 16 | 24 | 32) {
            return Err(frame);
        }
        let rate = rate(self.rate_hz).ok_or(Error::Unsupported(Unsupported::Rate(self.rate_hz)))?;
        let timing = match self.protocol {
            Format::I2s => Timing::I2S,
            Format::DspA => Timing::DSP_A,
        }
        .polarity(self.invert_bit, self.invert_frame);
        let geometry =
            Frame::new(timing, self.rate_hz, self.slots, self.width).map_err(|_| frame)?;
        if !geometry.fits(self.word) {
            return Err(frame);
        }
        let receive = geometry.bitmap(self.rx).map_err(|_| frame)?;
        let serial = geometry.bclk();
        let reference = self.reference;
        if (reference.source == Reference::Serial && reference.hz != serial)
            || (reference.source == Reference::Frame && reference.hz != self.rate_hz)
        {
            return Err(frame);
        }
        let clock = clocks(reference.hz)
            .ok_or(Error::Unsupported(Unsupported::Clock(reference.hz)))?
            .0;
        let monitor = if serial > 6_144_000 {
            0x0002_4010
        } else {
            clocks(serial)
                .ok_or(Error::Unsupported(Unsupported::Clock(serial)))?
                .1
        };
        let width = u32::from(self.width);
        let format = width << 24
            | width << 16
            | if self.protocol == Format::I2s {
                0x200
            } else {
                0
            }
            | if self.master { 0x11 } else { 0 }
            | u32::from(self.invert_frame) << 2
            | u32::from(self.invert_bit) << 6;
        let rx = u32::from(self.rx[0]) | u32::from(self.rx[1]) << 8;
        let mut tx = 0;
        let mut adcs = 0;
        let mut lanes = 0;
        let mut occupied = 0u64;
        let mut dsp = false;
        for (i, lane) in self.tx.into_iter().enumerate() {
            if let Some(lane) = lane {
                occupied = geometry.add(occupied, lane.slot).map_err(|_| frame)?;
                tx |= u32::from(lane.slot) << (8 * i);
                lanes |= 1 << i;
                adcs |= lane.source.monitor();
                dsp |= matches!(lane.source, Source::Dsp1 | Source::Dsp2);
            }
        }
        Ok((
            Fields {
                clock,
                monitor,
                rate,
                format,
                word: self.word.min(24),
                rx,
                tx,
                lanes,
                adcs,
                dsp,
            },
            Endpoint {
                frame: geometry,
                provider: self.master,
                tx: occupied,
                rx: receive,
                idle: Idle::Drive,
            },
        ))
    }
}
/// Digital volume and analogue gain. linux: cs35l41_set_vol,
/// AMP PCM Gain. Volume is in eighths of a dB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    /// None selects digital silence. Supported range −102 through +12 dB.
    pub volume: Option<i16>,
    /// AMP PCM Gain selector, 0 through 20.
    pub gain: u8,
}
impl Level {
    /// Map a mixer position from 0 (silence) through 913 (+12 dB).
    /// linux: CS35L41_ZERO_PCM_VOL and cs35l41_set_vol.
    pub const fn from_mixer(position: u16, gain: u8) -> Option<Self> {
        if position > 913 || gain > 20 {
            return None;
        }
        Some(Self {
            volume: if position == 0 {
                None
            } else {
                Some(position.cast_signed() - 817)
            },
            gain,
        })
    }
    /// Mixer position from 0 through 913 for a representable setting.
    pub const fn mixer(self) -> Option<u16> {
        if self.encode().is_none() {
            return None;
        }
        Some(match self.volume {
            None => 0,
            Some(volume) => (volume + 817).cast_unsigned(),
        })
    }
    /// Packed volume and gain fields.
    #[inline]
    pub const fn encode(self) -> Option<(u32, u32)> {
        if self.gain > 20 {
            return None;
        }
        let raw = match self.volume {
            None => 0x4cf,
            Some(db @ -816..=96) => db.cast_unsigned() & 0x7ff,
            _ => return None,
        };
        Some(((raw as u32) << 3, (self.gain as u32) << 5))
    }
}
