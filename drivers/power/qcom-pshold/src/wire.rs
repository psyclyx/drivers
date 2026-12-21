//! linux: msm_restart_prepare, qpnp_pon_reset_config and
//! include/dt-bindings/input/qcom,qpnp-power-on.h.
use spmi::Peripheral;
/// System power transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Restart the application processor.
    Warm,
    /// Shut down the application processor and PMICs.
    Shutdown,
    /// Cycle the application processor and PMICs.
    Hard,
}

/// PMIC POWER_OFF_TYPE values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Action {
    /// Warm reset.
    Warm = 1,
    /// Shutdown.
    Shutdown = 4,
    /// DVDD shutdown.
    DvddShutdown = 5,
    /// Hard reset.
    Hard = 7,
    /// DVDD hard reset.
    DvddHard = 8,
}
/// Actions for one hardware input, absent for a disabled route.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Routes {
    /// Warm restart.
    pub warm: Option<Action>,
    /// System shutdown.
    pub shutdown: Option<Action>,
    /// Hard restart.
    pub hard: Option<Action>,
}

impl Routes {
    /// Direct mapping when the firmware supplies no override.
    pub const LINUX: Self = Self {
        warm: Some(Action::Warm),
        shutdown: Some(Action::Shutdown),
        hard: Some(Action::Hard),
    };
    /// Resolve a request for this input.
    #[must_use]
    pub const fn action(self, mode: Mode) -> Option<Action> {
        match mode {
            Mode::Warm => self.warm,
            Mode::Hard => self.hard,
            Mode::Shutdown => self.shutdown,
        }
    }
}
/// One system or secondary PMIC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pmic {
    /// PON page.
    pub page: Peripheral,
    /// PS_HOLD behavior.
    pub hold: Routes,
    /// Optional RESIN behavior on a secondary PMIC.
    pub resin: Option<Routes>,
}

impl Pmic {
    /// Standard PS_HOLD behavior with RESIN left alone.
    #[must_use]
    pub const fn new(page: Peripheral) -> Self {
        Self {
            page,
            hold: Routes::LINUX,
            resin: None,
        }
    }
}
/// Firmware restart reason.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// Ordinary restart.
    Normal,
    /// Bootloader interface.
    Bootloader,
    /// Recovery boot.
    Recovery,
    /// RTC restart.
    Rtc,
    /// Verified storage fault.
    VerityCorrupted,
    /// Verified storage enforcement.
    VerityEnforcing,
    /// Keys-cleared indication.
    KeysClear,
    /// Vendor byte.
    Oem(u8),
}

impl Reason {
    /// Full retained IMEM word.
    #[inline]
    #[must_use]
    pub const fn imem(self) -> u32 {
        let code = match self {
            Self::Normal => 1,
            Self::Bootloader => 0,
            Self::Recovery => 2,
            Self::Rtc => 3,
            Self::VerityCorrupted => 8,
            Self::VerityEnforcing => 9,
            Self::KeysClear => 10,
            Self::Oem(id) => return 0x6f65_6d00 | id as u32,
        };
        0x7766_5500 | code
    }
    /// PON_RESTART_REASON. Zero is the unknown reason.
    #[inline]
    #[must_use]
    pub const fn stored(self) -> u8 {
        match self {
            Self::Normal | Self::Oem(_) => 0,
            Self::Bootloader => 2,
            Self::Recovery => 1,
            Self::Rtc => 3,
            Self::VerityCorrupted => 4,
            Self::VerityEnforcing => 5,
            Self::KeysClear => 6,
        }
    }
    /// Parse an IMEM word.
    #[must_use]
    pub const fn decode(word: u32) -> Option<Self> {
        Some(match word {
            0x7766_5500 => Self::Bootloader,
            0x7766_5501 => Self::Normal,
            0x7766_5502 => Self::Recovery,
            0x7766_5503 => Self::Rtc,
            0x7766_5508 => Self::VerityCorrupted,
            0x7766_5509 => Self::VerityEnforcing,
            0x7766_550a => Self::KeysClear,
            0x6f65_6d00..=0x6f65_6dff => Self::Oem(word as u8),
            _ => return None,
        })
    }
}
/// Requested PMIC mode and boot indication.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Power transition.
    pub mode: Mode,
    /// Reason to publish on restart, absent to leave both records alone.
    pub reason: Option<Reason>,
}

impl Request {
    /// Full system power off.
    pub const SHUTDOWN: Self = Self {
        mode: Mode::Shutdown,
        reason: None,
    };
    /// linux: msm_restart_prepare. Use a warm reset when forced or
    /// when a requested reason would be lost on power cycling.
    #[must_use]
    pub const fn reboot(reason: Option<Reason>, forced_warm: bool, retained: bool) -> Self {
        Self {
            mode: if forced_warm || (!retained && reason.is_some()) {
                Mode::Warm
            } else {
                Mode::Hard
            },
            reason,
        }
    }
}
/// linux: __qcom_scm_deassert_ps_hold uses one zero argument and
/// the atomic dispatcher. Firmware status is the call result.
#[must_use]
pub const fn deassert() -> scm::Request {
    scm::Request::new(scm::service::PWR_DEASSERT_PS_HOLD, [scm::Arg::Value(0)])
        .with_mode(scm::Mode::Fast)
}

/// Gen2 power-on trigger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Trigger {
    /// Sudden momentary power loss.
    MomentaryLoss,
    /// RTC alarm.
    Rtc,
    /// DC charger insertion.
    DcCharger,
    /// USB charger insertion.
    UsbCharger,
    /// Other PMIC.
    Pon1,
    /// Cable insertion.
    Cable,
    /// Power key.
    PowerKey,
}

impl Trigger {
    /// Trigger enable register and mask. linux: qpnp_pon_trigger_config.
    #[must_use]
    pub const fn field(self) -> (u8, u8) {
        match self {
            Self::MomentaryLoss => (crate::regs::SMPL_CTL, 0x80),
            _ => (crate::regs::TRIGGER_EN, 1 << (self as u8 + 1)),
        }
    }
}
