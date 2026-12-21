//! TI SLUSCJ4B §8.6, SLUSDA2B §9.7 and oplus_bq25600_reg.h.
/// Input current limit and high impedance.
pub const INPUT: u8 = 0x00;
/// Charge, boost and watchdog reset.
pub const POWER: u8 = 0x01;
/// Fast charge current.
pub const CURRENT: u8 = 0x02;
/// Precharge and termination currents.
pub const PRE_TERM: u8 = 0x03;
/// Charge voltage.
pub const VOLTAGE: u8 = 0x04;
/// Termination, watchdog, safety timer and JEITA.
pub const TIMER: u8 = 0x05;
/// Input overvoltage and voltage regulation.
pub const VINDPM: u8 = 0x06;
/// Supply and charge state.
pub const STATUS: u8 = 0x08;
/// Latched fault, then current fault.
pub const FAULT: u8 = 0x09;
/// Dynamic power management.
pub const DPM: u8 = 0x0a;
/// Part and revision.
pub const PART: u8 = 0x0b;
/// Disconnect input.
pub const HIZ: u8 = 0x80;
/// Reset the watchdog countdown.
pub const KICK: u8 = 0x40;
/// Boost output enabled.
pub const BOOST: u8 = 0x20;
/// Charge path enabled.
pub const CHARGE: u8 = 0x10;

/// Register interpretation selected from the fitted component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// BQ25600 and BQ25600D report distinct part numbers and share VREG.
    Bq25600,
    /// BQ25601D. Do not select this for BQ25601. Both report PN 2
    /// but program different charge voltages for the same field.
    Bq25601D,
}
impl Variant {
    /// Require a matching REG0B part number before programming.
    pub fn detect(self, reg: u8) -> crate::Result<Detected> {
        let part = (reg >> 3) & 15;
        let d = match (self, part) {
            (Self::Bq25600, 0) => false,
            (Self::Bq25600, 1) | (Self::Bq25601D, 2) => true,
            _ => return Err(crate::Error::Unsupported(crate::Unsupported::Part(part))),
        };
        Ok(Detected {
            d,
            revision: reg & 3,
        })
    }

    const fn base_mv(self) -> u16 {
        match self {
            Self::Bq25600 => 3856,
            Self::Bq25601D => 3847,
        }
    }

    /// Highest VREG setting within a valid charge voltage ceiling.
    pub const fn voltage_code(self, mv: u16) -> Option<u8> {
        if mv < self.base_mv() || mv > self.voltage_mv(24) {
            return None;
        }
        let linear = ((mv - self.base_mv()) / 32) as u8;
        Some(if linear == 15 && mv < self.voltage_mv(15) {
            14
        } else {
            linear
        })
    }

    /// Decode VREG. Code 15 is 4352 mV or 4343 mV, 16 mV above
    /// the linear progression on both parts. Codes above 24 clamp.
    pub const fn voltage_mv(self, code: u8) -> u16 {
        self.base_mv()
            + match code {
                15 => 496,
                25.. => 768,
                n => 32 * n as u16,
            }
    }
}

/// Part information read without changing charge state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// D variant with BC1.2.
    pub d: bool,
    /// Silicon revision.
    pub revision: u8,
}
impl Detected {
    /// Check for BQ25600 or BQ25600D. See also [`Variant::detect`].
    pub fn parse(reg: u8) -> crate::Result<Self> {
        Variant::Bq25600.detect(reg)
    }
}
/// Input overvoltage threshold in REG06.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Ovp {
    /// 5.5 V.
    V5_5,
    /// 6.5 V.
    V6_5,
    /// 10.5 V.
    V10_5,
    /// 14 V.
    V14,
}
/// Host watchdog selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Watchdog {
    /// No host watchdog.
    Disabled,
    /// Forty seconds.
    S40,
    /// Eighty seconds.
    S80,
    /// One hundred and sixty seconds.
    S160,
}
/// Charge profile. The requested current and voltage ceilings are rounded
/// down. The input voltage floor is rounded up. Choose limits for the
/// actual cell, load, cable, supply and parallel current allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Profile {
    /// Regulation voltage, 3856..=4624 mV on BQ25600/D,
    /// 3847..=4615 mV on BQ25601D.
    pub battery_mv: u16,
    /// Fast charge current, 60..=3000 mA.
    pub charge_ma: u16,
    /// Input current limit, 100..=3200 mA.
    pub input_ma: u16,
    /// Input voltage floor, 3900..=5400 mV.
    pub input_mv: u16,
    /// Input protection threshold.
    pub ovp: Ovp,
    /// Precharge current, 60..=780 mA.
    pub precharge_ma: u16,
    /// Termination current, 60..=780 mA. None for external termination.
    pub termination_ma: Option<u16>,
    /// Host watchdog policy.
    pub watchdog: Watchdog,
}

/// BQ25600/D charge voltage no higher than the requested ceiling.
/// Code 0x0f is 4352 mV (TI SLUSCJ4B §8.6.5).
pub const fn voltage_code(mv: u16) -> Option<u8> {
    Variant::Bq25600.voltage_code(mv)
}
/// Decode a BQ25600/D VREG field. The IC clamps codes above 24.
pub const fn voltage_mv(code: u8) -> u16 {
    Variant::Bq25600.voltage_mv(code)
}
/// Register, mask, value triples for stable profile fields. CHG_CONFIG and
/// EN_HIZ are deliberately separate from the profile.
pub type Fields = [(u8, u8, u8); 6];
impl Profile {
    /// Validate a BQ25600/D profile before the first transfer.
    pub fn fields(self) -> Option<Fields> {
        self.fields_for(Variant::Bq25600)
    }
    /// Validate and encode a profile for the selected IC.
    pub fn fields_for(self, variant: Variant) -> Option<Fields> {
        let term = self.termination_ma.unwrap_or(60);
        if !(60..=3000).contains(&self.charge_ma)
            || !(100..=3200).contains(&self.input_ma)
            || !(3900..=5400).contains(&self.input_mv)
            || !(60..=780).contains(&self.precharge_ma)
            || !(60..=780).contains(&term)
        {
            return None;
        }
        let code = variant.voltage_code(self.battery_mv)?;
        let current = (self.charge_ma / 60) as u8;
        let term_mask = if self.termination_ma.is_some() {
            0xff
        } else {
            0xf0
        };
        let pre_term = (((self.precharge_ma / 60 - 1) << 4) | (term / 60 - 1)) as u8;
        let timer = ((self.watchdog as u8) << 4) | (u8::from(self.termination_ma.is_some()) << 7);
        let input = (self.input_ma / 100 - 1) as u8;
        let dpm = ((self.ovp as u8) << 6) | ((self.input_mv - 3900).div_ceil(100) as u8);
        Some([
            (TIMER, 0xb0, timer),
            (VOLTAGE, 0xf8, code << 3),
            (CURRENT, 0x3f, current),
            (INPUT, 0x1f, input),
            (VINDPM, 0xcf, dpm),
            (PRE_TERM, term_mask, pre_term),
        ])
    }
}
/// Charging phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Charge path idle.
    Idle,
    /// Trickle/precharge.
    Precharge,
    /// Fast charge.
    Fast,
    /// Terminated.
    Done,
}
/// REG09. Read twice to distinguish historical and live faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Faults(pub u8);
impl Faults {
    /// Expiry resets host-controlled fields. Reconfigure before enabling.
    pub const fn watchdog(self) -> bool {
        self.0 & 128 != 0
    }
    /// Boost fault.
    pub const fn boost(self) -> bool {
        self.0 & 64 != 0
    }
    /// Charger fault code. 1 input, 2 thermal, 3 safety timer.
    pub const fn charge(self) -> u8 {
        (self.0 >> 4) & 3
    }
    /// Battery overvoltage.
    pub const fn battery(self) -> bool {
        self.0 & 8 != 0
    }
    /// Thermistor code. 2 warm, 3 cool, 5 cold, 6 hot.
    pub const fn ntc(self) -> u8 {
        self.0 & 7
    }
}
/// A sample of the three status registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// VBUS_STAT, with variant-specific interpretation.
    pub source: u8,
    /// Charging phase.
    pub phase: Phase,
    /// Power good.
    pub good: bool,
    /// Thermal regulation active.
    pub thermal: bool,
    /// System minimum voltage regulation active.
    pub system: bool,
    /// VBUS present.
    pub present: bool,
    /// Voltage-limited.
    pub vindpm: bool,
    /// Current-limited.
    pub iindpm: bool,
    /// Top-off timer counting.
    pub topoff: bool,
    /// AC input overvoltage.
    pub acov: bool,
    /// Faults since last service.
    pub history: Faults,
    /// Current faults.
    pub live: Faults,
}
impl Status {
    /// REG08, first and second reads of REG09, REG0A.
    pub const fn decode(s: u8, history: u8, live: u8, dpm: u8) -> Self {
        Self {
            source: s >> 5,
            phase: match (s >> 3) & 3 {
                0 => Phase::Idle,
                1 => Phase::Precharge,
                2 => Phase::Fast,
                _ => Phase::Done,
            },
            good: s & 4 != 0,
            thermal: s & 2 != 0,
            system: s & 1 != 0,
            present: dpm & 128 != 0,
            vindpm: dpm & 64 != 0,
            iindpm: dpm & 32 != 0,
            topoff: dpm & 8 != 0,
            acov: dpm & 4 != 0,
            history: Faults(history),
            live: Faults(live),
        }
    }
}
