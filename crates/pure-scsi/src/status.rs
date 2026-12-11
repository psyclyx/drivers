//! SAM-5 status codes (`include/scsi/scsi_status.h` `SAM_STAT_*`).

/// The status byte a device returns.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Status {
    /// GOOD.
    Good,
    /// CHECK CONDITION: sense data is available.
    CheckCondition,
    /// CONDITION MET.
    ConditionMet,
    /// BUSY.
    Busy,
    /// RESERVATION CONFLICT.
    ReservationConflict,
    /// TASK SET FULL.
    TaskSetFull,
    /// ACA ACTIVE.
    AcaActive,
    /// TASK ABORTED.
    TaskAborted,
    /// Anything else.
    Other(u8),
}

impl Status {
    /// From the status byte.
    #[must_use]
    pub const fn from_raw(v: u8) -> Self {
        match v {
            0x00 => Self::Good,
            0x02 => Self::CheckCondition,
            0x04 => Self::ConditionMet,
            0x08 => Self::Busy,
            0x18 => Self::ReservationConflict,
            0x28 => Self::TaskSetFull,
            0x30 => Self::AcaActive,
            0x40 => Self::TaskAborted,
            v => Self::Other(v),
        }
    }
    /// The status byte.
    #[must_use]
    pub const fn raw(self) -> u8 {
        match self {
            Self::Good => 0x00,
            Self::CheckCondition => 0x02,
            Self::ConditionMet => 0x04,
            Self::Busy => 0x08,
            Self::ReservationConflict => 0x18,
            Self::TaskSetFull => 0x28,
            Self::AcaActive => 0x30,
            Self::TaskAborted => 0x40,
            Self::Other(v) => v,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Status;
    use proptest::prelude::*;
    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn roundtrip(v: u8) {
            prop_assert_eq!(Status::from_raw(v).raw(), v);
        }
    }
}
