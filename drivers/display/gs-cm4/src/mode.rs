//! CM4 panel data. linux: cm4_modes, cm4_lp_modes, cm4_btr_configs,
//! cm4_get_panel_rev and cm4_set_panel_feat_frequency.
use crate::{Error, Invalid, Result, Unsupported};
use dsi::{Channel, Format, Link, Traffic};
/// Panel scaler setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resolution {
    /// 1280 × 2856.
    Wqhd,
    /// 960 × 2142.
    Fhd,
}

impl Resolution {
    /// Active image width and height.
    pub const fn size(self) -> (u16, u16) {
        match self {
            Self::Wqhd => (1280, 2856),
            Self::Fhd => (960, 2142),
        }
    }
    /// Full addressable area in this scaler mode.
    pub const fn bounds(self) -> fb::Rect {
        let (w, h) = self.size();
        fb::Rect::from_size(w as u32, h as u32)
    }

    /// Expand damage to the full display width and complete DSC slice rows.
    /// Reject empty or out-of-bounds damage before doing any rounding.
    /// linux: exynos_partial_adjust_region.
    pub fn damage(self, dirty: fb::Rect) -> Result<fb::Rect> {
        let bounds = self.bounds();
        if bounds.intersect(&dirty) != Some(dirty) {
            return Err(Error::Invalid(Invalid::Region));
        }
        let step = i32::from(self.compression().geometry.slice_height);
        Ok(fb::Rect {
            y1: dirty.y1 / step * step,
            y2: (dirty.y2 + step - 1) / step * step,
            ..bounds
        })
    }

    /// DSC 1.2 with the original RGB range table.
    pub const fn compression(self) -> dsc::Config {
        let (width, height) = self.size();
        dsc::Config {
            geometry: dsc::Geometry {
                width,
                height,
                slice_width: width / 2,
                slice_height: 42,
            },
            version: dsc::Version::V1_2,
            profile: dsc::Profile::PreScr,
            id: 0,
        }
    }
}
/// Supported scan rates in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Rate {
    /// Static image.
    Hz1 = 1,
    /// Slow idle.
    Hz10 = 10,
    /// Low power.
    Hz30 = 30,
    /// Standard refresh.
    Hz60 = 60,
    /// Intermediate high-speed mode.
    Hz80 = 80,
    /// Peak scan rate.
    Hz120 = 120,
}

/// Tearing effect rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Te {
    /// One pulse per peak frame.
    Hz120,
    /// Two pulses per peak frame.
    Hz240,
}

/// Supported display timings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scan {
    /// Manual refresh.
    Fixed(Rate),
    /// Variable refresh with a 120 Hz peak.
    Variable(Te),
    /// Always-on 30 Hz timing.
    LowPower,
}

/// Panel resolution and refresh.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mode {
    /// Native or scaled.
    pub resolution: Resolution,
    /// Refresh mode.
    pub scan: Scan,
}

impl Mode {
    /// Peak transfer rate for this DSI mode.
    pub const fn rate(self) -> Rate {
        match self.scan {
            Scan::Fixed(r) => r,
            Scan::LowPower => Rate::Hz30,
            Scan::Variable(_) => Rate::Hz120,
        }
    }
    /// Whether this mode uses the always-on command set.
    pub const fn low_power(self) -> bool {
        matches!(self.scan, Scan::LowPower)
    }
    /// Required command-mode link for the host and scanout engine.
    /// Budget transfers for at least the host's minimum supported frame
    /// rate when using the factory 1 Hz and 10 Hz fixed timings.
    pub fn link(self, channel: Channel) -> Link {
        let (w, h) = self.resolution.size();
        let ht = w + 150;
        let vt = h + if self.resolution == Resolution::Wqhd {
            44
        } else {
            48
        };
        let pixel_hz = u32::from(ht) * u32::from(vt) * u32::from(self.rate() as u8);
        let timing = dsi::Mode {
            clock_khz: pixel_hz / 1000,
            hdisplay: w,
            hsync_start: w + 80,
            hsync_end: w + if self.low_power() { 106 } else { 104 },
            htotal: ht,
            vdisplay: h,
            vsync_start: h + 12,
            vsync_end: h + 16,
            vtotal: vt,
            interlace: false,
            phsync: false,
            pvsync: false,
            width_mm: 66,
            height_mm: 147,
        };
        Link {
            mode: timing,
            channel,
            lanes: 4,
            format: Format::Rgb888,
            traffic: Traffic::Command,
            continuous: false,
            eot: true,
            compression: Some(self.resolution.compression()),
        }
    }
    /// TE pulse width, in microseconds.
    pub const fn te_us(self, op: Operation) -> u16 {
        match (self.scan, op) {
            (Scan::LowPower, _) => 1096,
            (Scan::Fixed(Rate::Hz60) | Scan::Variable(_), Operation::Normal) => 1633,
            (Scan::Fixed(Rate::Hz60), Operation::High) => 8500,
            _ => 273,
        }
    }
    /// Required idle interval at each TE in microseconds.
    pub const IDLE_US: u16 = 350;
    /// Allowed TE frequency variation in percent.
    pub const VARIATION: u8 = 1;
}
/// Display driver operating speed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// 60 Hz maximum.
    Normal,
    /// 120 Hz maximum.
    High,
}

/// Automatic frame insertion floor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Idle {
    /// Idle at 1 Hz.
    Hz1,
    /// Idle at 10 Hz.
    Hz10,
    /// Idle at 30 Hz.
    Hz30,
}

impl Idle {
    /// Round the requested minimum up to a supported idle rate.
    pub const fn minimum(hz: u8) -> Option<Self> {
        match hz {
            0 | 1 => Some(Self::Hz1),
            2..=10 => Some(Self::Hz10),
            11..=30 => Some(Self::Hz30),
            _ => None,
        }
    }
    /// Panel register rate.
    pub const fn rate(self) -> Rate {
        match self {
            Self::Hz1 => Rate::Hz1,
            Self::Hz10 => Rate::Hz10,
            Self::Hz30 => Rate::Hz30,
        }
    }
}
/// Manual or automatic frame insertion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Insertion {
    /// No frame insertion. The default VRR floor is one hertz.
    Off,
    /// Request a VRR floor without enabling frame insertion.
    Floor(Rate),
    /// Set a minimum rate and allow explicit insertions.
    Manual(Rate),
    /// Hardware idle transitions.
    Auto(Idle),
}

/// Auxiliary timing output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Te2 {
    /// Fixed rate.
    Fixed(Te),
    /// Track the active panel rate.
    Changeable,
}

/// High brightness and image retention compensation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hbm {
    /// Normal current.
    Off,
    /// High brightness with standard compensation.
    On,
    /// High brightness using the alternate compensation curve.
    FlatZ,
}

/// Adaptive current limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Acl {
    /// No limit.
    Off = 0,
    /// Standard limit.
    Normal = 1,
    /// Enhanced limit.
    Enhanced = 2,
}

/// Coupled panel settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Features {
    /// Panel operating speed.
    pub operation: Operation,
    /// Frame insertion mode.
    pub insertion: Insertion,
    /// Allow early high-speed return.
    pub early_exit: bool,
    /// Permit a variable main TE rate.
    pub changeable_te: bool,
    /// Auxiliary TE output.
    pub te2: Te2,
    /// High brightness.
    pub hbm: Hbm,
    /// Smooth brightness transitions.
    pub dimming: bool,
    /// Requested adaptive current limit.
    pub acl: Acl,
}

impl Features {
    /// Peak high-speed mode with fixed 120 Hz TE2.
    pub const LINUX: Self = Self {
        operation: Operation::High,
        insertion: Insertion::Off,
        early_exit: true,
        changeable_te: false,
        te2: Te2::Fixed(Te::Hz120),
        hbm: Hbm::Off,
        dimming: false,
        acl: Acl::Off,
    };
    /// Normal mode brightness control byte.
    pub const fn control(self) -> u8 {
        0x20 | if matches!(self.hbm, Hbm::Off) {
            0
        } else {
            0xc0
        } | if self.dimming { 8 } else { 0 }
    }
}
/// Requested visible mode, drive and backlight settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// Display timing.
    pub mode: Mode,
    /// Coupled drive options.
    pub features: Features,
    /// Requested 12-bit brightness. See [`Self::dbv`] for the wire value.
    pub brightness: u16,
}

impl Settings {
    /// Construct a high-speed configuration with standard brightness.
    pub const fn new(mode: Mode) -> Self {
        Self {
            mode,
            features: Features::LINUX,
            brightness: 1209,
        }
    }
    /// Reject combinations without a register sequence.
    pub fn validate(self) -> Result<()> {
        if self.brightness > 4095 {
            return Err(Error::Invalid(Invalid::Level));
        }
        let f = self.features;
        let max = self.mode.rate();
        let bad = Error::Invalid(Invalid::Mode);
        if f.operation == Operation::Normal && max as u8 > 60 {
            return Err(bad);
        }
        if self.mode.low_power() {
            if !matches!(
                f.insertion,
                Insertion::Off | Insertion::Auto(Idle::Hz1 | Idle::Hz10)
            ) {
                return Err(bad);
            }
        } else {
            match f.insertion {
                Insertion::Manual(rate) | Insertion::Floor(rate)
                    if (rate as u8 > max as u8 || !matches!(self.mode.scan, Scan::Variable(_))) =>
                {
                    return Err(bad);
                }
                Insertion::Auto(_) if !matches!(max, Rate::Hz60 | Rate::Hz120) => return Err(bad),
                _ => {}
            }
        }
        Ok(())
    }
    /// Resolve minimum refresh and automatic insertion as in Linux
    /// `cm4_update_refresh_ctrl_feat`. Applies to the production variable
    /// refresh and always-on modes. The display owner still controls
    /// whether to send an explicit frame via `Controller::insert_frame`.
    pub fn with_refresh(mut self, minimum: Rate, auto: bool) -> Result<Self> {
        self.features.insertion = match self.mode.scan {
            Scan::Fixed(_) => return Err(Error::Invalid(Invalid::Mode)),
            Scan::LowPower => match (auto, minimum) {
                (true, Rate::Hz1) => Insertion::Auto(Idle::Hz1),
                (true, Rate::Hz10) => Insertion::Auto(Idle::Hz10),
                _ => Insertion::Off,
            },
            Scan::Variable(_) => match (auto, minimum) {
                (_, Rate::Hz120) | (false, _) => Insertion::Floor(minimum),
                (true, Rate::Hz1) => Insertion::Manual(Rate::Hz1),
                (true, Rate::Hz10) => Insertion::Auto(Idle::Hz10),
                (true, Rate::Hz30) => Insertion::Auto(Idle::Hz30),
                // This stepping table cannot idle at 60 Hz. The
                // changeable TE2 output has a different fallback.
                (true, Rate::Hz60) => Insertion::Auto(if self.features.te2 == Te2::Changeable {
                    Idle::Hz30
                } else {
                    Idle::Hz1
                }),
                (true, Rate::Hz80) => return Err(Error::Invalid(Invalid::Mode)),
            },
        };
        self.validate()?;
        Ok(self)
    }
    /// DCS brightness after normal-mode minimum clamping or always-on
    /// binning. Zero in active mode uses the pixel-off command instead.
    /// Validate the requested range with [`Self::validate`] first.
    /// Linux `gs_update_backlight_status` and `cm4_set_brightness`.
    #[must_use]
    pub const fn dbv(self, rev: Revision) -> Option<u16> {
        if self.mode.low_power() {
            return Some(binned(self.brightness));
        }
        let minimum = rev.levels().0;
        match self.brightness {
            0 => None,
            v if v < minimum => Some(minimum),
            v => Some(v),
        }
    }
    /// Manual scan rate sent to register 60h.
    pub const fn refresh(self) -> Rate {
        match self.features.insertion {
            Insertion::Manual(rate) | Insertion::Floor(rate) => rate,
            Insertion::Off if matches!(self.mode.scan, Scan::Variable(_)) => Rate::Hz1,
            _ => self.mode.rate(),
        }
    }
}
/// Panel FFC tables in Mbps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum LaneRate {
    /// Default oscillator compensation.
    Standard = 1368,
    /// Alternate oscillator compensation.
    Alternate = 1288,
}

impl TryFrom<u16> for LaneRate {
    type Error = Error;
    fn try_from(n: u16) -> Result<Self> {
        match n {
            1368 => Ok(Self::Standard),
            1288 => Ok(Self::Alternate),
            _ => Err(Error::Unsupported(Unsupported::Lane(n))),
        }
    }
}
/// Command variations selected by display revision.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Revision {
    /// First prototype.
    Proto1 = 0,
    /// Second prototype.
    Proto11 = 1,
    /// Third prototype.
    Proto12 = 2,
    /// Engineering validation.
    Evt1 = 8,
    /// Engineering validation 1.1.
    Evt11 = 9,
    /// Engineering validation 1.2.
    Evt12 = 10,
    /// Design validation.
    Dvt1 = 12,
    /// Design validation 1.1.
    Dvt11 = 13,
    /// Production validation.
    Pvt = 16,
    /// Mass production.
    Mp = 20,
    /// Use the current production settings.
    Latest = 255,
}

impl Revision {
    /// Decode the display build field, including the early EVT ID override.
    pub const fn from_id(id: u32) -> Self {
        let code = id.to_le_bytes()[1];
        let rev = if id == 0x22a4_040a {
            8
        } else {
            (code & 0xe0) >> 3 | (code & 0xc) >> 2
        };
        match rev {
            0 => Self::Proto1,
            1 => Self::Proto11,
            2 => Self::Proto12,
            8 => Self::Evt1,
            9 => Self::Evt11,
            10 => Self::Evt12,
            12 => Self::Dvt1,
            13 => Self::Dvt11,
            16 => Self::Pvt,
            20 => Self::Mp,
            _ => Self::Latest,
        }
    }
    /// Minimum normal level, maximum normal level and peak nits.
    pub const fn levels(self) -> (u16, u16, u16) {
        match self {
            Self::Proto1 => (186, 3406, 1800),
            Self::Proto11 => (184, 3427, 1850),
            _ => (176, 3271, 2050),
        }
    }
    /// Whole-degree compensation code from the measured temperature in
    /// milli-Celsius. Newer panels encode 10 degrees lower.
    pub fn compensation(self, milli_c: i32) -> u8 {
        let rounded = (i64::from(milli_c) + 500) / 1000;
        let offset = if self > Self::Proto11 { 10 } else { 0 };
        u8::try_from((rounded - offset).clamp(10, 49)).unwrap_or(49)
    }
}
/// Always-on brightness bin in DDIC units.
pub const fn binned(level: u16) -> u16 {
    match level {
        0..=240 => 0xb0,
        241..=686 => 0x16d,
        _ => 0x2f6,
    }
}
/// DBI adjustment for a commit sequence. The counter may wrap.
pub const fn dbi(rate: Rate, frame: u8) -> u8 {
    match rate {
        Rate::Hz120 => frame & 1,
        Rate::Hz80 => {
            if frame.is_multiple_of(4) {
                0
            } else {
                1
            }
        }
        _ => 60 / rate as u8,
    }
}
/// Convert the 10-bit on-pixel ratio to a percentage.
pub const fn opr(raw: u16) -> Option<u8> {
    if raw > 1023 {
        return None;
    }
    Some(((raw as u32 * 100 + 511) / 1023) as u8)
}
