//! Questions a test asks of a recorded register trace: `probe::query`
//! over [`Sim::trace`](crate::Sim::trace).
//!
//! Every driver's scenario tests check register *order* ("the doorbell
//! store comes after the descriptor write", "`CC.EN` is written once") by
//! scanning the trace. The scans are [`probe::query`]'s, so the same
//! assertion runs on a simulated trace, on [`Sim::records`](crate::Sim::records)
//! (which adds DMA accesses, syncs, sleeps and events) and on a ring
//! captured from real hardware. Everything here except [`writes`] and
//! [`reads`] *is* `probe`'s function; those two keep returning `sim`'s
//! [`Width`]. A test should not need to match [`Access`] by hand:
//!
//! ```
//! use sim::{Access, Fence, Width};
//! use sim::trace::{count_reads, fences, find_read, find_write, only_reads};
//!
//! let t = [
//!     Access::Read { offset: 0x1c, width: Width::W32, value: 0 },
//!     Access::Fence(Fence::DmaWrite),
//!     Access::Write { offset: 0x14, width: Width::W32, value: 1 },
//!     Access::Read { offset: 0x1c, width: Width::W32, value: 1 },
//! ];
//! assert_eq!(find_read(&t, 0x1c, |v| v & 1 == 1), Some(3));
//! assert_eq!(count_reads(&t, 0x1c), 2);
//! assert!(fences(&t).all(|(_, f)| f == Fence::DmaWrite));
//! assert!(fences(&t).next().unwrap().0 < find_write(&t, 0x14, |_| true).unwrap());
//! assert!(!only_reads(&t) && only_reads(&t[..1]));
//! ```

use crate::{Access, Width};
pub use probe::query::{
    count, count_reads, count_writes, fences, find, find_from, find_read, find_write, in_order,
    only_reads, rfind,
};
pub use probe::{AsRecord, Record};

/// Every write to `offset`, in order, as `(width, value)`.
#[must_use]
pub fn writes(trace: &[Access], offset: usize) -> Vec<(Width, u64)> {
    probe::query::writes(trace, offset)
        .map(|(w, v)| (w.into(), v))
        .collect()
}

/// Every read of `offset`, in order, as `(width, value)`.
#[must_use]
pub fn reads(trace: &[Access], offset: usize) -> Vec<(Width, u64)> {
    probe::query::reads(trace, offset)
        .map(|(w, v)| (w.into(), v))
        .collect()
}
#[cfg(test)]
mod tests {
    use super::*;
    use hw::Fence;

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
        assert_eq!(reads(&t, 0x14), [(Width::W32, 7)]);
        assert_eq!(count_reads(&t, 0x14), 1);
        assert_eq!(fences(&t).collect::<Vec<_>>(), [(2, Fence::DmaWrite)]);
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
