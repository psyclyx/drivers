//! What can go wrong. The timer never waits on a register, so there is no
//! `Wait` vocabulary and no timeout; it can be absent ([`Error::Gone`]:
//! `CNTFRQ` of a memory-mapped frame read all ones), misdescribed or asked
//! for too much.

hw::errors! {
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A one-shot delta beyond what the counter can express
        /// (`clockevents_config_and_register`'s `max_delta`).
        DeltaTooLarge { delta: u64, max: u64 } => "delta {delta} ticks exceeds the timer's maximum {max}",
    }
    /// What this driver does not implement or the platform does not offer.
    pub enum Unsupported {
        /// `CNTFRQ` is zero and no `clock-frequency` was given
        /// (`validate_timer_rate`: `-EINVAL`, "frequency not available").
        NoRate => "counter frequency not available",
        /// None of the configured frames provide a usable timer and counter.
        NoFrame => "no accessible timer frame",
        /// No interrupt is available for the selected timer
        /// (`arch_timer_of_init`: "No interrupt available, giving up").
        NoInterrupt => "no interrupt for the selected timer",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn displays() {
        let s = std::format!(
            "{}",
            Error::from(Invalid::DeltaTooLarge { delta: 5, max: 4 })
        );
        assert!(s.contains("delta 5"));
        assert!(std::format!("{}", Error::from(Unsupported::NoRate)).contains("frequency"));
        assert!(std::format!("{}", Error::from(Unsupported::NoInterrupt)).contains("interrupt"));
        assert_eq!(Error::Gone.kind(), hw::error::Kind::Gone);
    }
}
