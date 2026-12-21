//! Silicon, firmware and analogue encodings. linux: cs40l26.h,
//! cs40l26_part_num_resolve, cs40l26_get_fw_params and the
//! cs40l26_*_config routines.
use crate::{Error, Result, Unsupported};
use cirrus_dsp::Register;
/// Supported metal revisions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Revision {
    /// Initial silicon.
    A1 = 0xa1,
    /// B0 silicon.
    B0 = 0xb0,
    /// L27 B1.
    B1 = 0xb1,
    /// L27 B2, relocated ROM variables.
    B2 = 0xb2,
}

/// Chip identification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Part {
    /// Low 24 DEVID bits.
    pub device: u32,
    /// REVID.
    pub revision: Revision,
}

/// Fixed pre-upload controls in X memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rom {
    /// PM state.
    pub state: Register,
    /// PM state locks.
    pub locks: Register,
    /// PM timer ticks.
    pub timeouts: Register,
    /// HALO state.
    pub halo: Register,
    /// Event map base.
    pub events: Register,
    /// ROM wavetable pointer.
    pub vibegen: Register,
    /// Original active sequence terminator.
    pub active_end: Register,
    /// Original power-on sequence terminator.
    pub power_end: Register,
}

impl Part {
    /// Resolve the combined device and revision. Never apply patches
    /// to unrecognized silicon.
    pub fn decode(device: u32, rev: u32) -> Result<Self> {
        let device = device & 0x00ff_ffff;
        let rev = rev & 255;
        let revision = match (device, rev) {
            (0x0040_a260 | 0x0040_a270, 0xa1) => Revision::A1,
            (0x0040_a260 | 0x0040_a270, 0xb0) => Revision::B0,
            (0x0040_a270, 0xb1) => Revision::B1,
            (0x0040_a270, 0xb2) => Revision::B2,
            _ => return Err(Error::Unsupported(Unsupported::Chip((device << 8) | rev))),
        };
        Ok(Self { device, revision })
    }
    /// Address map used before reading the HALO symbol directory.
    pub const fn rom(self) -> Rom {
        match self.revision {
            Revision::B2 => Rom {
                state: Register::new(0x0280_1f98),
                locks: Register::new(0x0280_1fa0),
                timeouts: Register::new(0x0280_1f78),
                halo: Register::new(0x0280_6af8),
                events: Register::new(0x0280_6fb0),
                vibegen: Register::new(0x0280_2f50),
                active_end: Register::new(0x0280_21b4),
                power_end: Register::new(0x0280_2018),
            },
            _ => Rom {
                state: Register::new(0x0280_0370),
                locks: Register::new(0x0280_0378),
                timeouts: Register::new(0x0280_0350),
                halo: Register::new(0x0280_0fa8),
                events: Register::new(0x0280_6fc4),
                vibegen: Register::new(0x0280_2154),
                active_end: Register::new(0x0280_058c),
                power_end: Register::new(0x0280_03e8),
            },
        }
    }
}
/// Haptics firmware ID.
pub const HAPTICS: u32 = 0x0018_00d4;
/// Calibration firmware ID.
pub const CALIBRATION: u32 = 0x0018_00da;
/// DSP algorithm identifiers. Coefficient lookup uses the low 16 bits.
pub mod algorithm {
    /// A2H firmware algorithm.
    pub const A2H: u32 = 0x0004_0110;
    /// BUZZGEN firmware algorithm.
    pub const BUZZGEN: u32 = 0x0001_f202;
    /// DYNAMIC_F0 firmware algorithm.
    pub const DYNAMIC_F0: u32 = 0x0001_f21b;
    /// EVENT_HANDLER firmware algorithm.
    pub const EVENT_HANDLER: u32 = 0x0001_f200;
    /// F0_EST firmware algorithm.
    pub const F0_EST: u32 = 0x0001_f20c;
    /// GPIO firmware algorithm.
    pub const GPIO: u32 = 0x0001_f201;
    /// MAILBOX firmware algorithm.
    pub const MAILBOX: u32 = 0x0001_f203;
    /// MDSYNC firmware algorithm.
    pub const MDSYNC: u32 = 0x0001_f20f;
    /// PM firmware algorithm.
    pub const PM: u32 = 0x0001_f206;
    /// SVC firmware algorithm.
    pub const SVC: u32 = 0x0001_f207;
    /// VIBEGEN firmware algorithm.
    pub const VIBEGEN: u32 = 0x0001_00bd;
    /// LOGGER firmware algorithm.
    pub const LOGGER: u32 = 0x0004_013d;
    /// EVENT_LOGGER firmware algorithm.
    pub const EVENT_LOGGER: u32 = 0x0004_f222;
    /// EXT firmware algorithm.
    pub const EXT: u32 = 0x0004_013c;
    /// DVL firmware algorithm.
    pub const DVL: u32 = 0x0004_0140;
    /// EP firmware algorithm.
    pub const EP: u32 = 0x0004_0141;
    /// LS firmware algorithm.
    pub const LS: u32 = 0x000a_0144;
    /// LF0T firmware algorithm.
    pub const LF0T: u32 = 0x0004_0143;
}
/// Validated firmware family and branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirmwareInfo {
    /// Firmware ID.
    pub id: u32,
    /// Major, minor and patch packed in 24 bits.
    pub revision: u32,
    /// Firmware sends command-port trigger events.
    pub reports_playback: bool,
}

impl FirmwareInfo {
    /// Apply the minimum revision for each supported firmware branch.
    pub fn decode(id: u32, revision: u32) -> Result<Self> {
        let major = revision >> 16;
        let min = match (id, major) {
            (HAPTICS, 7) => 0x0007_022b,
            (HAPTICS, 0x27) => 0x0027_0216,
            (CALIBRATION, 1) => 0x0001_0123,
            (CALIBRATION, 0x21) => 0x0021_010d,
            (CALIBRATION | HAPTICS, 10) => 0x000a_0000,
            (CALIBRATION | HAPTICS, _) => {
                return Err(Error::Unsupported(Unsupported::Version(revision)));
            }
            _ => return Err(Error::Unsupported(Unsupported::Firmware(id))),
        };
        if revision < min {
            return Err(Error::Unsupported(Unsupported::Version(revision)));
        }
        Ok(Self {
            id,
            revision,
            reports_playback: !matches!(major, 0x21 | 0x27),
        })
    }
    /// Location of relocated RAM extension controls.
    pub const fn extension(self) -> u32 {
        if self.revision >= 0x0008_0102 {
            self.id
        } else {
            algorithm::EXT
        }
    }
}
/// HALO power state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pm {
    /// Hibernating.
    Hibernate = 0,
    /// Shut down.
    Shutdown = 1,
    /// Ready to change power state.
    Standby = 2,
    /// Active.
    Active = 3,
}

impl Pm {
    /// Decode the PM state register.
    pub const fn decode(value: u32) -> Option<Self> {
        match value {
            0 => Some(Self::Hibernate),
            1 => Some(Self::Shutdown),
            2 => Some(Self::Standby),
            3 => Some(Self::Active),
            _ => None,
        }
    }
}
/// PM timeout in 32.768 kHz ticks, rounded down.
pub const fn ticks(ms: u16, standby: bool) -> Option<u32> {
    if ms > 10_000 || (standby && ms < 100) {
        None
    } else {
        Some(ms as u32 * 32_768 / 1000)
    }
}
/// Elapsed hibernate time command. The firmware reserves bit 23 for overflow.
pub const fn elapsed(ms: u128) -> u32 {
    0x0e00_0000
        | if ms > 0x007f_ffff {
            0x0080_0000
        } else {
            ms as u32
        }
}
/// Converter and output-stage limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// 800,000 to 4,800,000 µA.
    pub peak_ua: u32,
    /// 2,500,000 to 11,000,000 µV.
    pub boost_uv: u32,
    /// 250,000 to 11,000,000 µV.
    pub clip_uv: u32,
    /// Enable discontinuous conduction.
    pub dcm: bool,
    /// Keep boost explicit mode on pre-B2 silicon.
    pub explicit: bool,
}

/// Encoded limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Codes {
    /// Peak current in steps of 50 mA above 800 mA.
    pub peak: u8,
    /// Boost voltage in steps of 50 mV above 2500 mV.
    pub boost: u8,
    /// Clip level in steps of 250 mV.
    pub clip: u8,
}

impl Limits {
    /// Round down to the closest setting within each supplied limit.
    pub const fn codes(self) -> Option<Codes> {
        if self.peak_ua < 800_000
            || self.peak_ua > 4_800_000
            || self.boost_uv < 2_500_000
            || self.boost_uv > 11_000_000
            || self.clip_uv < 250_000
            || self.clip_uv > 11_000_000
        {
            return None;
        }
        Some(Codes {
            peak: (self.peak_ua / 50_000 - 16) as u8,
            boost: ((self.boost_uv - 2_500_000) / 50_000) as u8,
            clip: (self.clip_uv / 250_000) as u8,
        })
    }
}
/// Brownout monitor input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    /// VP supply.
    Vp,
    /// Boost converter.
    Vbst,
}

/// Brownout prevention response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Brownout {
    /// Supply threshold in µV.
    pub threshold_uv: u32,
    /// Maximum attenuation, 0 to 15 dB.
    pub max_db: u8,
    /// Attack step selector, 0 to 7.
    pub step: u8,
    /// Attack rate selector, 0 to 7.
    pub attack: u8,
    /// Hold selector, 0 to 3.
    pub wait: u8,
    /// Release rate selector, 0 to 7.
    pub release: u8,
}

impl Brownout {
    /// Linux response defaults with an explicit supply threshold.
    pub const fn linux(threshold_uv: u32) -> Self {
        Self {
            threshold_uv,
            max_db: 9,
            step: 1,
            attack: 2,
            wait: 1,
            release: 5,
        }
    }
    /// Encode the low 24 bits. Preserve the upper byte from hardware.
    pub const fn encode(self, rail: Rail) -> Option<u32> {
        let code = match self.threshold_uv {
            uv @ 2_497_000..=3_874_000 if matches!(rail, Rail::Vp) => uv / 47_000 - 51,
            uv @ 109_000..=3_445_000 if matches!(rail, Rail::Vbst) => uv / 55_000 + 1,
            _ => return None,
        };
        if self.max_db > 15 || self.step > 7 || self.attack > 7 || self.wait > 3 || self.release > 7
        {
            return None;
        }
        Some(
            code | ((self.max_db as u32) << 8)
                | ((self.step as u32) << 12)
                | ((self.attack as u32) << 16)
                | ((self.wait as u32) << 19)
                | ((self.release as u32) << 21),
        )
    }
}
/// Output DC watchdog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Watchdog {
    /// Threshold in 2.5% units, 1 to 40.
    pub threshold: u8,
    /// Duration selector from 0 to 7.
    pub duration: u8,
    /// Mute on detection.
    pub mute: bool,
}

impl Watchdog {
    /// ALIVE_DCIN_WD register.
    pub const fn encode(self) -> Option<u16> {
        if self.threshold < 1 || self.threshold > 40 || self.duration > 7 {
            return None;
        }
        Some(
            1 | ((self.threshold as u16) << 1)
                | ((self.duration as u16) << 7)
                | if self.mute { 3 << 10 } else { 0 },
        )
    }
}
/// Digital noise gate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate {
    /// Threshold selector.
    pub threshold: u8,
    /// Hold selector.
    pub delay: u8,
    /// Gate enable.
    pub enable: bool,
}

impl Gate {
    /// Linux noise gate defaults.
    pub const LINUX: Self = Self {
        threshold: 3,
        delay: 3,
        enable: false,
    };
    /// Main NG_CONFIG or auxiliary MIXER_NGATE_CH1_CFG.
    pub const fn encode(self, aux: bool) -> Option<u32> {
        if self.threshold > 7 || self.delay > if aux { 15 } else { 7 } {
            return None;
        }
        let shift = if aux { 8 } else { 4 };
        Some(
            (self.threshold as u32)
                | ((self.delay as u32) << shift)
                | ((self.enable as u32) << (shift * 2)),
        )
    }
}
/// Optional transducer calibration in firmware units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trim {
    /// Resonant frequency, Q10.14.
    pub f0: Option<u32>,
    /// DC resistance.
    pub redc: Option<u32>,
    /// Pre-B2 quality factor.
    pub q: Option<u32>,
}

impl Trim {
    /// Check each supplied calibration value.
    pub const fn valid(self) -> bool {
        matches!(self.f0, None | Some(0x000c_8000..=0x007f_c000))
            && matches!(self.redc, None | Some(1..=0x00ff_ffff))
            && matches!(self.q, None | Some(0..=0x007f_ffff))
    }
}
/// Gain percentage to Q21.2 attenuation. linux: cs40l26_attn_q21_2_vals.
pub const fn attenuation(percent: u8) -> Option<u16> {
    const TABLE: [u16; 101] = [
        400, 160, 136, 122, 112, 104, 98, 92, 88, 84, 80, 77, 74, 71, 68, 66, 64, 62, 60, 58, 56,
        54, 53, 51, 50, 48, 47, 45, 44, 43, 42, 41, 40, 39, 37, 36, 35, 35, 34, 33, 32, 31, 30, 29,
        29, 28, 27, 26, 26, 25, 24, 23, 23, 22, 21, 21, 20, 20, 19, 18, 18, 17, 17, 16, 16, 15, 14,
        14, 13, 13, 12, 12, 11, 11, 10, 10, 10, 9, 9, 8, 8, 7, 7, 6, 6, 6, 5, 5, 4, 4, 4, 3, 3, 3,
        2, 2, 1, 1, 1, 0, 0,
    ];
    if percent > 100 {
        None
    } else {
        Some(TABLE[percent as usize])
    }
}
