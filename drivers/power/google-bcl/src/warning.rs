//! Warning sources and current-meter qualification.
//! linux: zumapro-bcl.h and main_pwrwarn_irq_work in google_bcl_core.c.
use crate::{Error, Invalid, Result};

/// Physical or supply warning in the binding's order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Zone {
    /// Sudden voltage loss.
    Smpl,
    /// Middle cluster overcurrent.
    Cpu1,
    /// Big cluster overcurrent.
    Cpu2,
    /// Middle cluster soft warning.
    SoftCpu1,
    /// Big cluster soft warning.
    SoftCpu2,
    /// Tensor accelerator overcurrent.
    Tpu,
    /// Tensor accelerator soft warning.
    SoftTpu,
    /// Graphics power rail overcurrent.
    Graphics,
    /// Graphics power rail soft warning.
    SoftGraphics,
    /// Low cell state of charge.
    Soc,
    /// System undervoltage 1.
    Uvlo1,
    /// System undervoltage 2.
    Uvlo2,
    /// Battery overload 1.
    Oilo1,
    /// Battery overload 2.
    Oilo2,
    /// PMIC at 120 degrees Celsius.
    Temp120,
    /// PMIC at 140 degrees Celsius.
    Temp140,
    /// PMIC thermal shutdown.
    Overheat,
}

/// Number of independent causes. DVFS ramp stages are separate.
pub const COUNT: usize = 17;
/// Warning lookup in binding order.
pub const ZONES: [Zone; COUNT] = [
    Zone::Smpl,
    Zone::Cpu1,
    Zone::Cpu2,
    Zone::SoftCpu1,
    Zone::SoftCpu2,
    Zone::Tpu,
    Zone::SoftTpu,
    Zone::Graphics,
    Zone::SoftGraphics,
    Zone::Soc,
    Zone::Uvlo1,
    Zone::Uvlo2,
    Zone::Oilo1,
    Zone::Oilo2,
    Zone::Temp120,
    Zone::Temp140,
    Zone::Overheat,
];

impl Zone {
    /// Position in an electrical profile table.
    pub const fn index(self) -> usize {
        self as usize
    }
    /// Single-bit cause set.
    pub const fn mask(self) -> Warnings {
        Warnings(1 << self.index())
    }
    /// Overcurrent trip point in mA for a five-bit PMIC comparator.
    pub const fn ocp_ma(self, code: u8) -> Option<u16> {
        if code > 31 {
            return None;
        }
        let (max, step) = match self {
            Self::Cpu1 | Self::SoftCpu1 => (8000, 166),
            Self::Cpu2 | Self::SoftCpu2 | Self::Tpu | Self::SoftTpu => (13500, 250),
            Self::Graphics | Self::SoftGraphics => (9000, 250),
            _ => return None,
        };
        Some(max - step * code as u16)
    }
}
/// SMPL_WARN comparator level in millivolts.
pub const fn smpl_mv(code: u8) -> Option<u16> {
    if code > 7 {
        None
    } else {
        Some(2600 + 100 * code as u16)
    }
}
/// Concurrent, polarity-normalized warning assertions.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Warnings(u32);
impl Warnings {
    /// Empty cause set.
    pub const NONE: Self = Self(0);
    /// All physical and supply causes.
    pub const ALL: Self = Self((1 << COUNT) - 1);
    /// Validate the source positions before indexing the limit table.
    pub const fn new(bits: u32) -> Option<Self> {
        if bits & !Self::ALL.0 == 0 {
            Some(Self(bits))
        } else {
            None
        }
    }
    /// Active bitmap in binding order.
    pub const fn bits(self) -> u32 {
        self.0
    }
    /// Add or clear one source.
    pub const fn with(self, zone: Zone, set: bool) -> Self {
        if set {
            Self(self.0 | zone.mask().0)
        } else {
            Self(self.0 & !zone.mask().0)
        }
    }
    /// Include all sources in another set.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
    /// Whether the bit for a zone is set.
    pub const fn contains(self, zone: Zone) -> bool {
        self.0 & zone.mask().0 != 0
    }
    /// Set causes in binding order.
    pub fn iter(self) -> impl Iterator<Item = Zone> {
        ZONES.into_iter().filter(move |z| self.contains(*z))
    }
}
/// One 12-channel PMIC ODPM bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Meter {
    enabled: u16,
    thresholds: [u8; 12],
    active: u16,
}
impl Meter {
    /// Bind the selected channels and their programmed power warning codes.
    pub const fn new(enabled: u16, thresholds: [u8; 12]) -> Result<Self> {
        if enabled > 0x0fff {
            return Err(Error::Invalid(Invalid::Channel));
        }
        Ok(Self {
            enabled,
            thresholds,
            active: 0,
        })
    }
    /// Record a PMIC power-warning IRQ bitmap before taking fresh readings.
    pub fn assert(&mut self, pending: u16) {
        self.active |= pending & self.enabled;
    }
    /// Apply a complete raw current LPF snapshot. Return asserted bits,
    /// including new crossings since the interrupt.
    pub fn sample(&mut self, current: &[u32; 12]) -> Result<u16> {
        let mut active = 0;
        for (i, (&v, code)) in current.iter().zip(self.thresholds).enumerate() {
            if self.enabled & (1 << i) == 0 {
                continue;
            }
            if v > 0x1f_ffff {
                return Err(Error::Invalid(Invalid::Level));
            }
            if (v >> 4) > u32::from(code) {
                active |= 1 << i;
            }
        }
        self.active = active;
        Ok(active)
    }
    /// Continue sampling while any channel remains above its threshold.
    pub const fn active(&self) -> u16 {
        self.active
    }
}
