//! BCL peripheral inputs. linux: bcl_pmic5.c bcl_dev_type,
//! bcl_read_ibat, bcl_read_vbat_tz and bcl_read_lbat.
use crate::{CurrentTrip, Reading, VoltageTrips};

/// Voltage trip controlled by firmware. All three observe the same ADC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VoltageTrip {
    /// ADC alarm.
    Adc,
    /// First comparator.
    Low,
    /// Second comparator.
    Severe,
}
impl VoltageTrip {
    /// Extract the alarm threshold in millivolts.
    pub const fn threshold(self, trips: VoltageTrips) -> u32 {
        match self {
            Self::Adc => trips.adc,
            Self::Low => trips.low,
            Self::Severe => trips.severe,
        }
    }
}

/// A level alarm in BCL_IRQ_STATUS and its corresponding PMIC IRQ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Level {
    /// Alarm zero.
    L0,
    /// Alarm one.
    L1,
    /// Alarm two.
    L2,
}
impl Level {
    /// Interrupt bit index on the peripheral page.
    pub const fn bit(self) -> u8 {
        self as u8
    }
    /// Select only this alarm, preserving the hardware weight (1, 2 or 4).
    pub const fn status(self, levels: u8) -> u8 {
        levels & (1 << self.bit())
    }
}

/// Input numbers exported by the PMIC5 peripheral. The depletion monitor
/// has its own provider and no channel selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// Current comparator.
    Current(CurrentTrip),
    /// Voltage comparator.
    Voltage(VoltageTrip),
    /// Independently routed level.
    Alarm(Level),
}
impl Input {
    /// Decode a binding index. Reject unknown selectors before accessing the bus.
    pub const fn from_id(id: u32) -> Option<Self> {
        Some(match id {
            0 => Self::Current(CurrentTrip::High),
            1 => Self::Current(CurrentTrip::Severe),
            2 => Self::Voltage(VoltageTrip::Adc),
            3 => Self::Voltage(VoltageTrip::Low),
            4 => Self::Voltage(VoltageTrip::Severe),
            5 => Self::Alarm(Level::L0),
            6 => Self::Alarm(Level::L1),
            7 => Self::Alarm(Level::L2),
            _ => return None,
        })
    }
}

/// Reading returned to a single-channel consumer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Measurement {
    /// Signed discharge current in milliamperes.
    Current(Reading<i32>),
    /// Battery voltage in millivolts.
    Voltage(Reading<u32>),
    /// One level's status bit, or zero if inactive.
    Alarm(u8),
}
