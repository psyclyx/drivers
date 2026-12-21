//! PM6150L sequencer and current-limit settings.
//! linux: qpnp_lcdb_init_bst, qpnp_lcdb_init_ldo, qpnp_lcdb_init_ncp.
use crate::{
    Invalid, Result,
    regs::{
        DIS_PULLDOWN_BIT, EN_PS_BIT, LCDB_BST_ILIM_CTL, LCDB_BST_PD_CTL, LCDB_BST_SS_CTL,
        LCDB_LDO_ILIM_CTL1, LCDB_LDO_ILIM_CTL2, LCDB_LDO_PD_CTL, LCDB_LDO_SOFT_START_CTL,
        LCDB_NCP_ILIM_CTL1, LCDB_NCP_ILIM_CTL2, LCDB_NCP_PD_CTL, LCDB_NCP_SOFT_START_CTL,
        PD_STRENGTH_BIT,
    },
};
/// Power transition delay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Delay {
    /// No extra delay.
    None,
    /// One millisecond.
    Ms1,
    /// Four milliseconds.
    Ms4,
    /// Eight milliseconds.
    Ms8,
}

/// Converter soft start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SoftStart {
    /// Immediate.
    None,
    /// Half a millisecond.
    Us500,
    /// One millisecond.
    Ms1,
    /// Two milliseconds.
    Ms2,
}

/// Discharge path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pull {
    /// No pull-down.
    Disabled,
    /// Weak pull-down.
    Weak,
    /// Strong pull-down.
    Strong,
}

impl Pull {
    /// Pull-down control field.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Disabled => DIS_PULLDOWN_BIT,
            Self::Weak => 0,
            Self::Strong => PD_STRENGTH_BIT,
        }
    }
}
/// Pulse skipping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Skip {
    /// Force continuous switching.
    Disabled,
    /// Threshold 50 mA.
    Ma50,
    /// Threshold 60 mA.
    Ma60,
    /// Threshold 70 mA.
    Ma70,
    /// Threshold 80 mA.
    Ma80,
}

impl Skip {
    /// PS_CTL bits.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Disabled => 0,
            Self::Ma50 => EN_PS_BIT,
            Self::Ma60 => EN_PS_BIT | 1,
            Self::Ma70 => EN_PS_BIT | 2,
            Self::Ma80 => EN_PS_BIT | 3,
        }
    }
}
/// Touch wake interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum WakePeriod {
    /// Four milliseconds.
    Ms4,
    /// Eight milliseconds.
    Ms8,
    /// Sixteen milliseconds.
    Ms16,
    /// Thirty-two milliseconds.
    Ms32,
}

/// Touch-wake timing fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wake {
    /// Active time.
    pub on: WakePeriod,
    /// Off time.
    pub off: WakePeriod,
}

impl Wake {
    /// AUTO_TOUCH_WAKE_CTL timing bits.
    pub const fn bits(self) -> u8 {
        self.on as u8 | ((self.off as u8) << 2)
    }
}
/// Optional stage overrides, preserving firmware values by default.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StageSettings {
    /// Upper current bound, rounded down in mA.
    pub limit_ma: Option<u16>,
    /// Pull-down control.
    pub pull: Option<Pull>,
    /// Startup duration.
    pub soft_start: Option<SoftStart>,
}

/// Options applied with the module off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Profile {
    /// Boost converter.
    pub boost: StageSettings,
    /// LDO.
    pub ldo: StageSettings,
    /// Negative charge pump.
    pub ncp: StageSettings,
    /// Boost pulse skipping.
    pub skip: Option<Skip>,
    /// Negative rail follows the LDO magnitude.
    pub symmetry: Option<bool>,
    /// Power sequence code from zero through four.
    pub sequence: Option<u8>,
    /// Power-on delay.
    pub up: Option<Delay>,
    /// Power-off delay.
    pub down: Option<Delay>,
    /// Optional auto touch wake intervals.
    pub wake: Option<Wake>,
}

/// Encode an upper current limit by stage. linux: qpnp_lcdb_init_bst,
/// qpnp_lcdb_init_ldo and qpnp_lcdb_init_ncp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// Boost input.
    Boost,
    /// Positive rail.
    Ldo,
    /// Negative rail.
    Ncp,
}
impl Stage {
    /// Current limit field at or below the requested value.
    pub const fn code(self, ma: u16) -> Option<u8> {
        match (self, ma) {
            (Self::Boost, 200..=1600) => Some((ma / 200 - 1) as u8),
            (Self::Ldo, 110..=460) => Some(((ma - 110) / 50) as u8),
            (Self::Ncp, 260..=459) => Some(0),
            (Self::Ncp, 460..=639) => Some(1),
            (Self::Ncp, 640..=809) => Some(2),
            (Self::Ncp, 810) => Some(3),
            _ => None,
        }
    }
}
pub(crate) struct Bank {
    pub(crate) settings: StageSettings,
    pub(crate) pull: u8,
    pub(crate) soft: u8,
    pub(crate) limit: u8,
    pub(crate) mask: u8,
    pub(crate) secondary: Option<u8>,
    pub(crate) code: Option<u8>,
}
impl Profile {
    pub(crate) fn banks(self) -> Result<[Bank; 3]> {
        if self.sequence.is_some_and(|v| v > 4) {
            return Err(Invalid::Profile.into());
        }
        let bank = |kind: Stage, settings: StageSettings, pull, soft, limit, mask, secondary| {
            let code = if let Some(ma) = settings.limit_ma {
                Some(kind.code(ma).ok_or(Invalid::Profile)?)
            } else {
                None
            };
            Ok::<_, Invalid>(Bank {
                settings,
                pull,
                soft,
                limit,
                mask,
                secondary,
                code,
            })
        };
        Ok([
            bank(
                Stage::Boost,
                self.boost,
                LCDB_BST_PD_CTL,
                LCDB_BST_SS_CTL,
                LCDB_BST_ILIM_CTL,
                7,
                None,
            )?,
            bank(
                Stage::Ldo,
                self.ldo,
                LCDB_LDO_PD_CTL,
                LCDB_LDO_SOFT_START_CTL,
                LCDB_LDO_ILIM_CTL1,
                7,
                Some(LCDB_LDO_ILIM_CTL2),
            )?,
            bank(
                Stage::Ncp,
                self.ncp,
                LCDB_NCP_PD_CTL,
                LCDB_NCP_SOFT_START_CTL,
                LCDB_NCP_ILIM_CTL1,
                3,
                Some(LCDB_NCP_ILIM_CTL2),
            )?,
        ])
    }
}
