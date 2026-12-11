//! What can go wrong. The PL031 never makes the driver wait, so there is
//! no `Wait` vocabulary (it is `hw::error::Never`); the cell can be absent
//! (`Error::Gone`: `CR` reads all ones), the wrong silicon, or asked for a
//! time it cannot hold.

hw::errors! {
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A weekday outside `0..=6` for the ST v2 word
        /// (`pl031_stv2_tm_to_time`: "invalid wday value", `-EINVAL`).
        Weekday(u8) => "invalid wday value {}",
        /// A time outside the variant's `range_min..=range_max`
        /// (`rtc_valid_range`, `-ERANGE`): seconds requested, earliest and
        /// latest representable.
        OutOfRange { secs: i64, min: i64, max: i64 } => "time {secs} outside the RTC's range {min}..={max}",
        /// Fields that do not make a date (`rtc_valid_tm`, `-EINVAL`).
        Date => "fields do not form a valid date",
    }
    /// What this driver does not implement or the cell does not offer.
    pub enum Unsupported {
        /// The peripheral id is not in `pl031_ids[]`.
        NotPl031 => "peripheral id is not a PL031",
        /// The cell has no interrupt line, so alarms cannot be enabled
        /// (`pl031_probe`: `RTC_FEATURE_ALARM` cleared).
        NoAlarm => "no interrupt line: alarms unavailable",
    }
}

/// A page that is not a PrimeCell is not a PL031 (`AmbaId::identify(&regs)?`).
impl hw::AmbaVocab for Vocab {
    const NOT_PRIME_CELL: Unsupported = Unsupported::NotPl031;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn displays() {
        assert!(std::format!("{}", Error::Gone).contains("all ones"));
        assert!(std::format!("{}", Error::from(Invalid::Weekday(9))).contains("wday"));
        assert!(std::format!("{}", Error::from(Invalid::Date)).contains("date"));
        let r = Error::from(Invalid::OutOfRange {
            secs: 5,
            min: 0,
            max: 1,
        });
        assert!(std::format!("{r}").contains("0..=1"));
        assert!(std::format!("{}", Error::from(Unsupported::NotPl031)).contains("PL031"));
        assert!(std::format!("{}", Error::from(Unsupported::NoAlarm)).contains("alarm"));
        assert_eq!(Error::Gone.kind(), hw::Kind::Gone);
    }
}
