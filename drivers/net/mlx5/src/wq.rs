//! Work-queue index arithmetic as pure functions (Linux `wq.h`:
//! `mlx5_wq_cyc_ctr2ix()`, `mlx5_wq_cyc_get_contig_wqebbs()`,
//! `mlx5_wq_cyc_missing()`; `en/txrx.h`: `mlx5e_txqsq_get_next_pi()`
//! and its NOP padding).
//!
//! Producer and consumer counters are free-running `u16`s (the WQE
//! index field is 16 bits); a ring has `size = 1 << log` slots with
//! `log <= 15`, so `size` divides `2^16` and `ctr & (size - 1)` is the
//! slot. Every function here has a Kani harness in `proofs.rs`.

/// The largest ring this driver builds (`u16` counters, `log_wq_sz` 5 bits).
pub const MAX_LOG_SIZE: u8 = 15;

/// Slot of counter `ctr` in a ring of `size` (a power of two).
#[inline(always)]
#[must_use]
pub const fn slot(ctr: u16, size: u32) -> u32 {
    ctr as u32 & (size - 1)
}

/// Entries posted and not yet completed.
#[inline(always)]
#[must_use]
pub const fn in_flight(pc: u16, cc: u16) -> u32 {
    pc.wrapping_sub(cc) as u32
}

/// Free entries (`size - in_flight`), zero if the counters are inconsistent.
#[inline(always)]
#[must_use]
pub const fn free(size: u32, pc: u16, cc: u16) -> u32 {
    size.saturating_sub(in_flight(pc, cc))
}

/// Slots from `pc` to the end of the ring (`mlx5_wq_cyc_get_contig_wqebbs()`).
#[inline(always)]
#[must_use]
pub const fn contig(size: u32, pc: u16) -> u32 {
    size - slot(pc, size)
}

/// One-block NOPs to post before a WQE of `wqebbs` blocks so that it does
/// not wrap around the end of the ring: all the remaining slots when it
/// would, else none (`mlx5e_txqsq_get_next_pi()`).
#[inline(always)]
#[must_use]
pub const fn nops_before(size: u32, pc: u16, wqebbs: u32) -> u32 {
    let c = contig(size, pc);
    if wqebbs > c { c } else { 0 }
}

/// Is counter `ctr` among the `in_flight(pc, cc)` posted entries?
#[inline(always)]
#[must_use]
pub const fn outstanding(pc: u16, cc: u16, ctr: u16) -> bool {
    ctr.wrapping_sub(cc) < pc.wrapping_sub(cc)
}

/// The doorbell-record value of a consumer counter: its low 24 bits
/// (`mlx5_cqwq_update_db_record()`, `eq_update_ci()`).
#[inline(always)]
#[must_use]
pub const fn ci24(cc: u32) -> u32 {
    cc & 0xff_ffff
}

/// The CQ arm word: `sn << 28 | cmd | ci` (`mlx5_cq_arm()`).
#[inline(always)]
#[must_use]
pub const fn arm_word(arm_sn: u32, solicited: bool, cc: u32) -> u32 {
    ((arm_sn & 3) << 28) | if solicited { 1 << 24 } else { 0 } | ci24(cc)
}

/// The EQ doorbell word: `ci | eqn << 24` (`eq_update_ci()`).
#[inline(always)]
#[must_use]
pub const fn eq_doorbell_word(eqn: u8, ci: u32) -> u32 {
    ci24(ci) | ((eqn as u32) << 24)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn padding_examples() {
        assert_eq!(nops_before(64, 62, 1), 0);
        assert_eq!(nops_before(64, 62, 2), 0);
        assert_eq!(nops_before(64, 62, 3), 2);
        assert_eq!(nops_before(64, 0xffff, 2), 1);
    }

    #[test]
    fn arm_word_matches_mlx5_cq_arm() {
        assert_eq!(arm_word(5, false, 0x0123_4567), (1 << 28) | 0x23_4567);
        assert_eq!(arm_word(0, true, 1), (1 << 24) | 1);
        assert_eq!(eq_doorbell_word(7, 0x0100_0003), 0x0700_0003);
    }

    proptest! {
        #[test]
        fn a_padded_wqe_never_wraps(log in 4u32..=15, pc: u16, wqebbs in 1u32..=16) {
            let size = 1u32 << log;
            let pad = nops_before(size, pc, wqebbs);
            let at = pc.wrapping_add(pad as u16);
            prop_assert!(slot(at, size) + wqebbs <= size);
            prop_assert!(pad < wqebbs);
        }

        #[test]
        fn outstanding_is_the_window(pc: u16, n in 0u16..1024, k in 0u16..2048) {
            let cc = pc.wrapping_sub(n);
            prop_assert_eq!(in_flight(pc, cc), u32::from(n));
            prop_assert_eq!(outstanding(pc, cc, cc.wrapping_add(k)), k < n);
        }
    }
}
