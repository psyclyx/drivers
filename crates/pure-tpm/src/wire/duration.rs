//! How long a TPM 2.0 command may take (`tpm2_calc_ordinal_duration()`,
//! `tpm2_ordinal_duration_map[]`, `enum tpm2_timeouts`).
//!
//! `tpm_try_transmit()` polls for completion for this long before
//! cancelling the command; the TPM 2.0 spec has no per-command duration
//! capability, so Linux carries a table of maxima in milliseconds and a
//! two-minute default for everything else.

use core::time::Duration;

use super::header::cc;

/// `TPM2_DURATION_SHORT` (ms): the first retry delay of `tpm_transmit`.
pub const DURATION_SHORT_MS: u64 = 20;
/// `TPM2_DURATION_MEDIUM` (ms).
pub const DURATION_MEDIUM_MS: u64 = 750;
/// `TPM2_DURATION_LONG` (ms): the retry delay `tpm_transmit` stops at.
pub const DURATION_LONG_MS: u64 = 2000;
/// `TPM2_DURATION_LONG_LONG` (ms).
pub const DURATION_LONG_LONG_MS: u64 = 300_000;
/// `TPM2_DURATION_DEFAULT` (ms): any command not in the table.
pub const DURATION_DEFAULT_MS: u64 = 120_000;

/// `tpm2_ordinal_duration_map`: `(command code, maximum milliseconds)`.
pub const ORDINAL_DURATION_MAP: &[(u32, u64)] = &[
    (cc::STARTUP, 750),
    (cc::SELF_TEST, 3000),
    (cc::GET_RANDOM, 2000),
    (cc::SEQUENCE_UPDATE, 750),
    (cc::SEQUENCE_COMPLETE, 750),
    (cc::EVENT_SEQUENCE_COMPLETE, 750),
    (cc::HASH_SEQUENCE_START, 750),
    (cc::VERIFY_SIGNATURE, 30000),
    (cc::PCR_EXTEND, 750),
    (cc::HIERARCHY_CONTROL, 2000),
    (cc::HIERARCHY_CHANGE_AUTH, 2000),
    (cc::GET_CAPABILITY, 750),
    (cc::NV_READ, 2000),
    (cc::CREATE_PRIMARY, 300_000),
    (cc::CREATE, 300_000),
    (cc::CREATE_LOADED, 300_000),
];

/// `tpm2_calc_ordinal_duration`: the maximum time `command` may take
/// before the driver cancels it.
#[inline]
#[must_use]
pub fn ordinal_duration(command: u32) -> Duration {
    let mut i = 0;
    while i < ORDINAL_DURATION_MAP.len() {
        if ORDINAL_DURATION_MAP[i].0 == command {
            return Duration::from_millis(ORDINAL_DURATION_MAP[i].1);
        }
        i += 1;
    }
    Duration::from_millis(DURATION_DEFAULT_MS)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn table_values() {
        assert_eq!(ordinal_duration(cc::STARTUP), Duration::from_millis(750));
        assert_eq!(ordinal_duration(cc::SELF_TEST), Duration::from_secs(3));
        assert_eq!(ordinal_duration(cc::CREATE), Duration::from_secs(300));
        assert_eq!(ordinal_duration(cc::SHUTDOWN), Duration::from_secs(120));
        assert_eq!(ORDINAL_DURATION_MAP.len(), 16);
    }

    proptest! {
        #[test]
        fn matches_linear_search(code: u32) {
            let want = ORDINAL_DURATION_MAP.iter().find(|(c, _)| *c == code)
                .map_or(DURATION_DEFAULT_MS, |(_, ms)| *ms);
            prop_assert_eq!(ordinal_duration(code), Duration::from_millis(want));
        }
    }
}
