//! Latency tolerance (`intel_lpss_ltr_set`): what the PM QoS layer's
//! value becomes in `LPSS_PRIV_ACTIVELTR`/`IDLELTR`.

use crate::regs::{
    LPSS_PRIV_LTR_REQ, LPSS_PRIV_LTR_SCALE_1US, LPSS_PRIV_LTR_SCALE_32US, LPSS_PRIV_LTR_SCALE_MASK,
    LPSS_PRIV_LTR_VALUE_MASK,
};

/// `PM_QOS_LATENCY_ANY` (`S32_MAX`): no requirement.
pub const PM_QOS_LATENCY_ANY: u32 = i32::MAX as u32;

/// The LTR register value for a latency tolerance of `us` microseconds
/// (`None`, a negative value or `PM_QOS_LATENCY_ANY`: no requirement),
/// from the register's current value `cur`. Up to 1023 µs in 1 µs units,
/// above that in 32 µs units. Linux ORs `val >> 5` in unmasked, so a
/// tolerance of 32 768 µs or more spills into the scale bits; here it is
/// clamped to the largest the field holds (32 736 µs).
// linux: intel_lpss_ltr_set()
#[must_use]
pub const fn ltr_value(cur: u32, us: Option<u32>) -> u32 {
    match us {
        Some(v) if v < PM_QOS_LATENCY_ANY => {
            let base =
                (cur | LPSS_PRIV_LTR_REQ) & !LPSS_PRIV_LTR_SCALE_MASK & !LPSS_PRIV_LTR_VALUE_MASK;
            if v > LPSS_PRIV_LTR_VALUE_MASK {
                let units = v >> 5;
                let units = if units > LPSS_PRIV_LTR_VALUE_MASK {
                    LPSS_PRIV_LTR_VALUE_MASK
                } else {
                    units
                };
                base | LPSS_PRIV_LTR_SCALE_32US | units
            } else {
                base | LPSS_PRIV_LTR_SCALE_1US | v
            }
        }
        _ => cur & !LPSS_PRIV_LTR_REQ,
    }
}

/// The tolerance an LTR value reports, in microseconds (`None` without
/// `REQ` or with a scale other than 1 µs / 32 µs).
#[must_use]
pub const fn ltr_us(v: u32) -> Option<u32> {
    if v & LPSS_PRIV_LTR_REQ == 0 {
        return None;
    }
    let value = v & LPSS_PRIV_LTR_VALUE_MASK;
    match v & LPSS_PRIV_LTR_SCALE_MASK {
        LPSS_PRIV_LTR_SCALE_1US => Some(value),
        LPSS_PRIV_LTR_SCALE_32US => Some(value << 5),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodings() {
        assert_eq!(
            ltr_value(0, Some(100)),
            LPSS_PRIV_LTR_REQ | LPSS_PRIV_LTR_SCALE_1US | 0x64
        );
        assert_eq!(
            ltr_value(0, Some(3000)),
            LPSS_PRIV_LTR_REQ | LPSS_PRIV_LTR_SCALE_32US | 0x5d
        );
        assert_eq!(ltr_value(0xffff_ffff, None), 0xffff_7fff);
        assert_eq!(ltr_value(0, Some(PM_QOS_LATENCY_ANY)), 0);
        assert_eq!(ltr_us(ltr_value(0, Some(1_000_000))), Some(0x3ff << 5));
        assert_eq!(ltr_us(ltr_value(0, Some(1023))), Some(1023));
        assert_eq!(ltr_us(0), None);
    }
}
