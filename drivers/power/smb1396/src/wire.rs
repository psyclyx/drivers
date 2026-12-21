//! Converter limits and hardware feedback. All current values are µA.
use crate::{
    Invalid, Result,
    regs::{
        CFLY_HARD_FAULT_LATCH_STS, DIV2_CFLY_SS_DONE_STS, DIV2_EN_SLAVE, DIV2_ILIM_STS,
        DIV2_IREV_LATCH, DIV2_IREV_LATCH_STS, DIV2_WIN_OV_STS, DIV2_WIN_UV_STS, EN_SWITCHER,
        IIN_SS_DAC_VALUE_MASK, INPUT_USB_IN, INPUT_WLS_IN, PERPH0, PERPH1, PRE_EN_DCDC, SMB_EN,
        TEMP_SHDWN, TEMP_SHUTDOWN_STS, USB_IN_OVLO, USB_IN_OVLO_STS, USB_IN_UVLO, USB_IN_UVLO_STS,
        VOL_UV_LATCH_STS, WLS_IN_OVLO_STS, WLS_IN_UVLO_STS,
    },
};
/// DAC step.
pub const STEP: u32 = 50_000;
/// Maximum supported input current per pump.
pub const MAX_UA: u32 = 5_000_000;
/// Minimum supported input current.
pub const MIN_UA: u32 = 1_000_000;
/// Interrupt summary page order on the SMB1396.
pub const IRQ_PAGES: [u8; 3] = [6, PERPH0, PERPH1];

/// Input current envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Per-converter minimum.
    pub minimum_ua: u32,
    /// Per-converter maximum.
    pub maximum_ua: u32,
}

impl Limits {
    /// Full chip envelope. Apply the system constraints before using it.
    pub const DEVICE: Self = Self {
        minimum_ua: MIN_UA,
        maximum_ua: MAX_UA,
    };
    /// Minimum and maximum must admit at least one DAC setting.
    pub const fn valid(self) -> bool {
        self.minimum_ua >= MIN_UA
            && self.maximum_ua <= MAX_UA
            && self.minimum_ua.div_ceil(STEP) <= self.maximum_ua / STEP
    }
    /// Apply Linux's 105 percent ILIM trim before clipping to the source
    /// ceiling and pump limits. Split only if both DAC settings meet the
    /// minimum. linux: smb1398_div2_cp_ilim_vote_cb.
    pub fn plan(self, request: Request, paired: bool) -> Result<Plan> {
        if !self.valid() {
            return Err(Invalid::Current.into());
        }
        let adjusted = u64::from(request.target_ua) * 105 / 100;
        let total = adjusted.min(u64::from(request.budget_ua)) as u32;
        let dual =
            paired && request.allow_secondary && (total / 2 / STEP) * STEP >= self.minimum_ua;
        let per = if dual { total / 2 } else { total };
        let clipped = per.min(self.maximum_ua) / STEP * STEP;
        if clipped < self.minimum_ua {
            return Ok(Plan::OFF);
        }
        Ok(Plan {
            primary_ua: clipped,
            secondary_ua: if dual { clipped } else { 0 },
        })
    }
}
/// Effective vote and negotiated input constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Requested input before trim.
    pub target_ua: u32,
    /// Hard upper limit across the pair.
    pub budget_ua: u32,
    /// Source and taper state allow the secondary.
    pub allow_secondary: bool,
}

/// Upstream current vote source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Charge current limit when connected to VBAT.
    Battery(u32),
    /// PPS advertised current in VPH topology.
    Pps(u32),
    /// Settled AICL value.
    QuickCharge3(u32),
    /// Wireless current maximum.
    Wireless(u32),
    /// Externally resolved input vote.
    Direct(u32),
}

impl Request {
    /// Linux source vote, independently bounded by the available input
    /// budget. linux: smb1398_configure_ilim, smb1398_status_change_work.
    pub fn for_path(path: Path, budget_ua: u32) -> Self {
        let target_ua = match path {
            Path::Battery(ua) => ua / 2,
            Path::Pps(ua) => (u64::from(ua) * 10 / 8).min(u64::from(u32::MAX)) as u32,
            Path::QuickCharge3(ua) | Path::Wireless(ua) | Path::Direct(ua) => ua,
        };
        Self {
            target_ua,
            budget_ua,
            allow_secondary: !matches!(path, Path::QuickCharge3(_)),
        }
    }
}
/// Actual quantized limits, zero for disabled channels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Primary current limit.
    pub primary_ua: u32,
    /// Secondary current limit.
    pub secondary_ua: u32,
}

impl Plan {
    /// Neither converter enabled.
    pub const OFF: Self = Self {
        primary_ua: 0,
        secondary_ua: 0,
    };
    /// Is the primary converter requested?
    pub const fn enabled(self) -> bool {
        self.primary_ua != 0
    }
    /// Are both converters requested?
    pub const fn dual(self) -> bool {
        self.secondary_ua != 0
    }
}
/// Decode one input current field.
pub const fn input(raw: u8) -> u32 {
    (raw & IIN_SS_DAC_VALUE_MASK) as u32 * STEP
}
/// linux: calculate_div2_cp_isns_ua, using the ADC's SMB1398 scale.
/// Reject a disconnected or out-of-range sample.
pub fn current(processed: i32) -> Result<i32> {
    let ua = 2_850_000 + i64::from(processed) * 340 / 32;
    if !(0..=i64::from(input(127))).contains(&ua) {
        return Err(Invalid::Sample.into());
    }
    Ok(ua as i32)
}
/// Live or latched peripheral lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Irq {
    /// PERPH0 thermal, voltage and reverse current lines.
    pub first: u8,
    /// PERPH1 current and voltage window lines.
    pub second: u8,
}

impl Irq {
    /// Linux power supply IRQ_STATUS.
    pub const fn summary(self) -> u8 {
        let mut out = 0;
        if self.second & DIV2_ILIM_STS != 0 {
            out |= 0x40;
        }
        if self.first & DIV2_IREV_LATCH_STS != 0 {
            out |= 8;
        }
        if self.first & TEMP_SHUTDOWN_STS != 0 {
            out |= 4;
        }
        if self.first & (USB_IN_OVLO_STS | USB_IN_UVLO_STS) != 0 {
            out |= 2;
        }
        if self.second & (DIV2_WIN_OV_STS | DIV2_WIN_UV_STS) != 0 {
            out |= 1;
        }
        out
    }
    /// Merge latched and live bits.
    pub const fn union(self, other: Self) -> Self {
        Self {
            first: self.first | other.first,
            second: self.second | other.second,
        }
    }
}
/// One converter readout.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Status {
    /// INPUT_STATUS.
    pub inputs: u8,
    /// MISC_SL_SWITCH_EN.
    pub enable: u8,
    /// MODE_STATUS.
    pub mode: u8,
    /// SWITCHER_OFF_WIN_STATUS.
    pub window: u8,
    /// SWITCHER_OFF_VIN_STATUS.
    pub vin: u8,
    /// SWITCHER_OFF_FAULT.
    pub fault: u8,
    /// BUCK_CC_CV_STATE.
    pub buck: u8,
    /// INPUT_CURRENT_REGULATION.
    pub regulation: u8,
    /// Live interrupt levels.
    pub lines: Irq,
    /// Input current DAC value.
    pub limit_ua: u32,
}

impl Status {
    /// External hardware permission.
    pub const fn available(self) -> bool {
        self.mode & SMB_EN != 0
    }
    /// linux: smb1398_get_enable_status.
    pub const fn switching(self) -> bool {
        self.mode & PRE_EN_DCDC != 0 && self.enable & EN_SWITCHER != 0
    }
    /// Secondary enabled at the primary.
    pub const fn paired(self) -> bool {
        self.mode & DIV2_EN_SLAVE != 0
    }
    /// Power supply CP_STATUS1 format.
    pub const fn status1(self) -> u8 {
        let bits = self.lines.second;
        (bits & DIV2_ILIM_STS) | ((bits & DIV2_WIN_UV_STS) >> 5) | ((bits & DIV2_WIN_OV_STS) >> 7)
    }
    /// Power supply CP_STATUS2 format.
    pub const fn status2(self) -> u8 {
        let off = self.mode & PRE_EN_DCDC == 0 && self.lines.second & DIV2_CFLY_SS_DONE_STS == 0;
        (self.mode & SMB_EN)
            | ((self.vin & USB_IN_OVLO) << 3)
            | ((self.vin & USB_IN_UVLO) << 4)
            | ((self.fault & (DIV2_IREV_LATCH | TEMP_SHDWN)) << 1)
            | (off as u8)
    }
    /// Status bits that prevent a new enable. Keep UVLO and OVLO of the
    /// unused input separate. Ignore inactive switcher window indicators.
    pub const fn protection(self) -> u8 {
        let mut mask =
            CFLY_HARD_FAULT_LATCH_STS | TEMP_SHUTDOWN_STS | VOL_UV_LATCH_STS | DIV2_IREV_LATCH_STS;
        if self.inputs & INPUT_USB_IN != 0 {
            mask |= USB_IN_OVLO_STS | USB_IN_UVLO_STS;
        }
        if self.inputs & INPUT_WLS_IN != 0 {
            mask |= WLS_IN_OVLO_STS | WLS_IN_UVLO_STS;
        }
        self.lines.first & mask
    }
}
