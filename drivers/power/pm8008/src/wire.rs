//! PM8008 voltage maps, load thresholds and STATUS1.
//! linux: qcom_pm8008-regulator.c reg_data, pm8008_register_ldo.
use crate::regs::{
    LDO_MODE_LPM, LDO_MODE_NPM, LDO_PAGE, MODE_STATE_BYPASS, MODE_STATE_LPM, MODE_STATE_MASK,
    MODE_STATE_NPM, STEP_RATE_MASK, VREG_OCP_BIT, VREG_READY_BIT,
};
use regulator::{Faults, LinearRange, Selection, Status};
/// PM8008 output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Rail {
    /// NLDO1.
    L1,
    /// NLDO2.
    L2,
    /// PLDO3.
    L3,
    /// PLDO4.
    L4,
    /// PLDO5.
    L5,
    /// PLDO6.
    L6,
    /// PLDO7.
    L7,
}

/// Upstream supply groups.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Supply {
    /// Common NLDO supply.
    L1L2,
    /// First PLDO pair.
    L3L4,
    /// LDO5 supply.
    L5,
    /// LDO6 supply.
    L6,
    /// LDO7 supply.
    L7,
}

impl Rail {
    /// Output order in all rail arrays.
    pub const ALL: [Self; 7] = [
        Self::L1,
        Self::L2,
        Self::L3,
        Self::L4,
        Self::L5,
        Self::L6,
        Self::L7,
    ];
    /// Output number on the package.
    pub const fn number(self) -> u8 {
        1 + self as u8
    }
    /// QPNP page on the regulator slave.
    pub const fn page(self) -> u8 {
        LDO_PAGE + self as u8
    }
    /// Bit for this output in an OCP report.
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }
    /// Parent input the caller must keep powered.
    pub const fn supply(self) -> Supply {
        match self {
            Self::L1 | Self::L2 => Supply::L1L2,
            Self::L3 | Self::L4 => Supply::L3L4,
            Self::L5 => Supply::L5,
            Self::L6 => Supply::L6,
            Self::L7 => Supply::L7,
        }
    }
    /// Linux selector numbering. The hardware stores the voltage in mV.
    pub const fn range(self) -> LinearRange {
        match self {
            Self::L1 | Self::L2 => LinearRange::new(528_000, 0, 122, 8000),
            _ => LinearRange::new(1_504_000, 0, 237, 8000),
        }
    }
}
/// Constraints supplied by the board or regulator framework.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Inclusive minimum in µV.
    pub min_uv: u32,
    /// Inclusive maximum in µV.
    pub max_uv: u32,
    /// Minimum parent headroom in µV.
    pub dropout_uv: u32,
    /// Minimum load for normal mode in µA.
    pub hpm_min_ua: u32,
}

impl Limits {
    /// Linux downstream defaults before applying regulator constraints.
    pub const fn linux(rail: Rail) -> Self {
        let nldo = matches!(rail, Rail::L1 | Rail::L2);
        Self {
            min_uv: rail.range().min_uv,
            max_uv: if nldo { 1_504_000 } else { 3_400_000 },
            dropout_uv: match rail.supply() {
                Supply::L1L2 => 225_000,
                Supply::L3L4 => 200_000,
                _ => 300_000,
            },
            hpm_min_ua: if nldo { 30_000 } else { 10_000 },
        }
    }
    /// Lowest representable voltage after applying both pairs of bounds.
    /// linux: pm8008_write_voltage.
    pub fn select(self, rail: Rail, min_uv: u32, max_uv: u32) -> Option<Selection> {
        rail.range()
            .map(self.min_uv.max(min_uv), self.max_uv.min(max_uv))
    }
    /// Minimum upstream supply voltage for this load.
    pub const fn input_uv(self, uv: u32) -> Option<u32> {
        uv.checked_add(self.dropout_uv)
    }
    /// linux: pm8008_regulator_set_load.
    pub const fn drive(self, ua: u32) -> Drive {
        if ua >= self.hpm_min_ua {
            Drive::Normal
        } else {
            Drive::Idle
        }
    }
}
/// Software request for the primary mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// Low power.
    Idle,
    /// High power.
    Normal,
}

impl Drive {
    /// MODE_CTL1 field value.
    pub const fn code(self) -> u8 {
        match self {
            Self::Idle => LDO_MODE_LPM,
            Self::Normal => LDO_MODE_NPM,
        }
    }
}
/// Voltage ramp rate in µV per microsecond.
pub const fn slew(stepper: u8) -> u32 {
    38_400 >> (stepper & STEP_RATE_MASK)
}
/// Instantaneous output condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// Regulator output.
    pub status: Status,
    /// Actual drive if regulating in a known mode.
    pub mode: Option<Drive>,
    /// Current hardware indications.
    pub faults: Faults,
}

impl Reading {
    /// Decode STATUS1 without assuming requested and actual mode agree.
    pub fn decode(enable: bool, status: u8) -> Self {
        let mut faults = Faults::NONE;
        if status & VREG_OCP_BIT != 0 {
            faults |= Faults::OVER_CURRENT;
        }
        if enable && status & VREG_READY_BIT == 0 {
            faults |= Faults::REGULATION_OUT;
        }
        let m = status & MODE_STATE_MASK;
        let status = if !enable {
            Status::Off
        } else if faults != Faults::NONE {
            Status::Error
        } else if m == MODE_STATE_BYPASS {
            Status::Bypass
        } else {
            Status::On
        };
        let mode = if status == Status::On {
            match m {
                MODE_STATE_NPM => Some(Drive::Normal),
                MODE_STATE_LPM => Some(Drive::Idle),
                _ => None,
            }
        } else {
            None
        };
        Self {
            status,
            mode,
            faults,
        }
    }
}
