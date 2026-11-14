//! Questions a test asks of a recorded register trace.
//!
//! Every driver's scenario tests check register *order* ("the doorbell
//! store comes after the descriptor write", "`CC.EN` is written once") by
//! scanning [`Sim::trace`](crate::Sim::trace). These are the three scans
//! they all wrote.

use crate::{Access, Width};

/// Index of the first write to `offset` (any width) whose value satisfies
/// `pred`, or `None`.
#[must_use]
pub fn find_write(trace: &[Access], offset: usize, pred: impl Fn(u64) -> bool) -> Option<usize> {
    trace.iter().position(
        |a| matches!(a, Access::Write { offset: o, value, .. } if *o == offset && pred(*value)),
    )
}

/// How many writes (any width) hit `offset`.
#[must_use]
pub fn count_writes(trace: &[Access], offset: usize) -> usize {
    trace
        .iter()
        .filter(|a| matches!(a, Access::Write { offset: o, .. } if *o == offset))
        .count()
}

/// Every write to `offset`, in order, as `(width, value)`.
#[must_use]
pub fn writes(trace: &[Access], offset: usize) -> Vec<(Width, u64)> {
    trace
        .iter()
        .filter_map(|a| match a {
            Access::Write {
                offset: o,
                width,
                value,
            } if *o == offset => Some((*width, *value)),
            _ => None,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::Fence;

    fn w(offset: usize, width: Width, value: u64) -> Access {
        Access::Write {
            offset,
            width,
            value,
        }
    }

    #[test]
    fn scans_pick_writes_only() {
        let t = [
            Access::Read {
                offset: 0x14,
                width: Width::W32,
                value: 7,
            },
            w(0x14, Width::W32, 1),
            Access::Fence(Fence::DmaWrite),
            w(0x1000, Width::W32, 3),
            w(0x14, Width::W8, 0x40),
            w(0x14, Width::W32, 0x0046_0001),
        ];
        assert_eq!(find_write(&t, 0x14, |v| v & 1 != 0), Some(1));
        assert_eq!(find_write(&t, 0x14, |v| v == 0x40), Some(4));
        assert_eq!(find_write(&t, 0x14, |v| v == 7), None);
        assert_eq!(find_write(&t, 0x2000, |_| true), None);
        assert_eq!(count_writes(&t, 0x14), 3);
        assert_eq!(count_writes(&t, 0x1000), 1);
        assert_eq!(count_writes(&t, 0x18), 0);
        assert_eq!(
            writes(&t, 0x14),
            [
                (Width::W32, 1),
                (Width::W8, 0x40),
                (Width::W32, 0x0046_0001)
            ]
        );
    }
}
