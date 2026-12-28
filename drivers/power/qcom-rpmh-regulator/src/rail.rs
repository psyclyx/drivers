//! Rail descriptions and the registers behind them.
//! linux: drivers/regulator/rpmh-regulator.c.
use crate::{Invalid, Result, Unsupported};
use cmd_db::{Accelerator, Db, accelerator, aux::Levels};
use hw::ByteSource;
use regulator::demand::Demand;

/// Voltage in mV on a VRM resource, level on an ARC and enable on a PBS.
/// linux: enum rpmh_regulator_reg_index.
pub const VOLTAGE: usize = 0;
/// Enable of a VRM or XOB resource.
pub const ENABLE: usize = 1;
/// PMIC mode of a VRM resource.
pub const MODE: usize = 2;
/// Headroom in mV of a VRM resource.
pub const HEADROOM: usize = 3;
/// linux: RPMH_VRM_MAX_UV.
pub const MAX_UV: u32 = 8_191_000;
/// linux: RPMH_VRM_HEADROOM_MAX_UV.
pub const HEADROOM_MAX_UV: u32 = 511_000;

/// PMIC regulator family. linux: enum rpmh_regulator_hw_type, PMIC5 on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// `pmic5-ldo`.
    Ldo5,
    /// `pmic7-ldo`.
    Ldo7,
    /// `pmic5-hfsmps` and `pmic7-hfsmps`.
    HfSmps,
    /// `pmic5-ftsmps` and `pmic7-ftsmps`.
    FtSmps,
    /// `pmic5-bob` and `pmic7-bob`.
    Bob,
}
/// Generic operating mode. linux: RPMH_REGULATOR_MODE_*.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Input passed through.
    Pass,
    /// Retention.
    Retention,
    /// Low power.
    Low,
    /// Chosen by the regulator.
    Auto,
    /// High power.
    High,
}
impl Class {
    /// Register value of a mode, or `None` where the family lacks it.
    /// linux: rpmh_regulator_mode_map.
    pub const fn mode(self, m: Mode) -> Option<u8> {
        Some(match (self, m) {
            (Self::Ldo5 | Self::Bob, Mode::Pass) => 2,
            (Self::Ldo5 | Self::Ldo7 | Self::HfSmps | Self::FtSmps, Mode::Retention) => 3,
            (Self::Ldo5 | Self::Ldo7 | Self::HfSmps | Self::Bob, Mode::Low) => 4,
            (Self::Ldo7, Mode::Auto) => 5,
            (Self::HfSmps | Self::Bob, Mode::Auto) => 6,
            (_, Mode::High) => 7,
            _ => return None,
        })
    }
}

/// Settings of a VRM regulator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vrm {
    /// `regulator-min-microvolt` and `regulator-max-microvolt`.
    pub range: (u32, u32),
    /// `qcom,init-voltage`, used until a client asks for a voltage.
    pub initial_uv: Option<u32>,
    /// `qcom,init-headroom-voltage`.
    pub headroom_uv: Option<u32>,
    /// `qcom,regulator-type`. Without it the mode is never written.
    pub class: Option<Class>,
    /// `qcom,supported-modes` and `qcom,mode-threshold-currents`: the
    /// lower mode, the higher one and the load in µA that needs it.
    pub modes: Option<(Mode, Mode, u32)>,
    /// `qcom,init-mode`, used until a client names a load.
    pub initial_mode: Option<Mode>,
    /// `qcom,disable-mode`, applied while the regulator is off.
    pub disabled_mode: Option<Mode>,
}
impl Vrm {
    /// Only a voltage range.
    pub const fn new(min: u32, max: u32, initial: u32) -> Self {
        Self {
            range: (min, max),
            initial_uv: Some(initial),
            headroom_uv: None,
            class: None,
            modes: None,
            initial_mode: None,
            disabled_mode: None,
        }
    }
    /// Add the modes of an LDO or SMPS. It starts in `initial`.
    #[must_use]
    pub const fn modes(
        self,
        class: Class,
        low: Mode,
        high: Mode,
        from_ua: u32,
        initial: Mode,
    ) -> Self {
        Self {
            class: Some(class),
            modes: Some((low, high, from_ua)),
            initial_mode: Some(initial),
            ..self
        }
    }
    fn raw(&self, m: Mode) -> Result<u32> {
        self.class
            .and_then(|c| c.mode(m))
            .map(u32::from)
            .ok_or(Invalid::Config.into())
    }
    fn valid(&self) -> Result<()> {
        let (min, max) = self.range;
        // linux: rpmh_regulator_init_vreg.
        let range = min <= max && max <= MAX_UV && min.div_ceil(1000) <= max / 1000;
        let initial = self.initial_uv.is_none_or(|v| (min..=max).contains(&v));
        let headroom = self.headroom_uv.is_none_or(|v| v <= HEADROOM_MAX_UV);
        if !(range && initial && headroom) {
            return Err(Invalid::Config.into());
        }
        if let Some((low, high, _)) = self.modes
            && self.raw(low)? >= self.raw(high)?
        {
            return Err(Invalid::Config.into());
        }
        for m in [self.initial_mode, self.disabled_mode]
            .into_iter()
            .flatten()
        {
            self.raw(m)?;
        }
        Ok(())
    }
}

/// Which accelerator serves a rail, and what it knows about it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Shared rail with voltage corners, `qcom,rpmh-arc-regulator`.
    Arc {
        /// `qcom,init-voltage-level`, the floor until the first request.
        initial: u16,
        /// `regulator-min-microvolt`: the lowest corner clients may use.
        min: u16,
    },
    /// Regulator with a voltage, `qcom,rpmh-vrm-regulator`.
    Vrm(Vrm),
    /// Load switch, `qcom,rpmh-xob-regulator`.
    Xob,
    /// PMIC sequence with an enable, `qcom,rpmh-pbs-regulator`.
    Pbs,
}
/// One rail of a platform table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rail {
    /// `qcom,resource-name`.
    pub name: &'static str,
    /// Accelerator and limits.
    pub kind: Kind,
    /// `qcom,always-wait-for-ack`.
    pub ack: bool,
}
impl Rail {
    /// A rail that waits only when a value rises.
    pub const fn new(name: &'static str, kind: Kind) -> Self {
        Self {
            name,
            kind,
            ack: false,
        }
    }
}

/// Register values of one power set. `None` has never been requested.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registers(pub [Option<u32>; 4]);

/// A rail bound to its address.
#[derive(Clone, Copy, Debug)]
pub struct Bound {
    pub(crate) addr: u32,
    pub(crate) rail: Rail,
    levels: Option<Levels>,
}
impl Bound {
    /// Look a rail up and check its description.
    /// linux: rpmh_regulator_probe.
    pub fn new<S: ByteSource>(rail: Rail, db: &Db<S>) -> Result<Self> {
        let e = db.get(rail.name).ok_or(Unsupported::Absent)?;
        let want = match rail.kind {
            Kind::Arc { .. } => Accelerator::Arc,
            _ => Accelerator::Vrm,
        };
        if accelerator(e.addr) != Some(want) {
            return Err(Unsupported::Accelerator.into());
        }
        let mut levels = None;
        match rail.kind {
            Kind::Arc { initial, min } => {
                let l = Levels::read(db, &e).ok_or(Invalid::Config)?;
                for corner in [initial, min] {
                    l.at_least(corner).ok_or(Invalid::Level(corner))?;
                }
                levels = Some(l);
            }
            Kind::Vrm(v) => v.valid()?,
            Kind::Xob | Kind::Pbs => {}
        }
        Ok(Self {
            addr: e.addr,
            rail,
            levels,
        })
    }
    /// The rail can be turned off. An ARC rail without a zero corner
    /// cannot. linux: rpmh_regulator_init_vreg.
    pub fn can_disable(&self) -> bool {
        self.levels.is_none_or(|l| l.corners()[0] == 0)
    }
    /// Registers for a corner, zero for off.
    pub(crate) fn corner(&self, corner: u16) -> Result<Registers> {
        let (Kind::Arc { min, .. }, Some(l)) = (self.rail.kind, self.levels) else {
            return Err(Unsupported::Demand.into());
        };
        let i = match corner {
            0 => 0,
            c => l.at_least(c.max(min)).ok_or(Invalid::Level(c))?,
        };
        Ok(Registers([Some(u32::from(i)), None, None, None]))
    }
    /// Registers for the merged demands of all clients.
    /// linux: rpmh_regulator_vrm_set_voltage, rpmh_regulator_vrm_set_load.
    pub(crate) fn demand(&self, d: Demand) -> Result<Registers> {
        let on = Some(u32::from(d.enabled));
        let mut r = Registers::default();
        match self.rail.kind {
            Kind::Arc { .. } => return Err(Unsupported::Demand.into()),
            Kind::Xob => r.0[ENABLE] = on,
            Kind::Pbs => r.0[VOLTAGE] = on,
            Kind::Vrm(v) => {
                r.0[ENABLE] = on;
                r.0[HEADROOM] = v.headroom_uv.map(|uv| uv / 1000);
                r.0[VOLTAGE] = match d.voltage {
                    Some((min, max)) => {
                        let mv = min.max(v.range.0).div_ceil(1000);
                        if mv > max.min(v.range.1) / 1000 {
                            return Err(Invalid::Voltage.into());
                        }
                        Some(mv)
                    }
                    None => v.initial_uv.map(|uv| uv / 1000),
                };
                let mode = match (d.enabled, v.disabled_mode, v.modes, d.load_ua) {
                    (false, Some(m), ..) => Some(m),
                    (_, _, Some((low, high, from)), Some(ua)) => {
                        Some(if ua >= from { high } else { low })
                    }
                    // Linux ignores loads on a rail without modes.
                    _ => v.initial_mode,
                };
                r.0[MODE] = mode.map(|m| v.raw(m)).transpose()?;
            }
        }
        Ok(r)
    }
    /// Registers before any client asked. linux:
    /// rpmh_regulator_load_default_parameters.
    pub(crate) fn initial(&self) -> Result<Registers> {
        match self.rail.kind {
            Kind::Arc { initial, .. } => self.corner(initial),
            _ => self.demand(Demand::OFF),
        }
    }
}
