//! Questions a test (or a debugger) asks of a trace.
//!
//! The same scans run on a simulator's trace (`sim::Sim::records`, or
//! `sim::Sim::trace` through `sim::trace`) and on a ring captured from
//! real hardware, so a register-order assertion written against a model
//! can be replayed against silicon. "Write" means a register or port
//! write; DMA records are reached with [`find`].
//!
//! ```
//! use hw::{Fence, regmap::Width};
//! use probe::{Dir, Io, Record, query};
//!
//! let w = |offset, value| Record::Mmio(Io { tag: "r", dir: Dir::Write, offset, width: Width::W32, value });
//! let t = [w(0x14, 1), Record::Fence(Fence::DmaWrite), w(0x1000, 3), w(0x14, 0x46_0001)];
//! assert_eq!(query::find_write(&t, 0x14, |v| v & 1 != 0), Some(0));
//! assert_eq!(query::count_writes(&t, 0x14), 2);
//! assert!(query::writes(&t, 0x14).eq([(Width::W32, 1), (Width::W32, 0x46_0001)]));
//! let fence = query::find(&t, |r| r.is_write_fence()).unwrap();
//! assert!(fence < query::find_write(&t, 0x1000, |_| true).unwrap());
//! ```

use hw::Fence;
use hw::regmap::Width;

use crate::record::{AsRecord, Dir, Io, Record, Tag};

/// Index of the first record satisfying `pred`.
#[must_use]
pub fn find<T: AsRecord>(trace: &[T], pred: impl Fn(&Record) -> bool) -> Option<usize> {
    find_from(trace, 0, pred)
}

/// Index of the first record at or after `start` satisfying `pred`.
#[must_use]
pub fn find_from<T: AsRecord>(
    trace: &[T],
    start: usize,
    pred: impl Fn(&Record) -> bool,
) -> Option<usize> {
    trace
        .get(start..)?
        .iter()
        .position(|t| pred(&t.as_record()))
        .map(|i| i + start)
}

/// Index of the last record satisfying `pred`.
#[must_use]
pub fn rfind<T: AsRecord>(trace: &[T], pred: impl Fn(&Record) -> bool) -> Option<usize> {
    trace.iter().rposition(|t| pred(&t.as_record()))
}

/// How many records satisfy `pred`.
#[must_use]
pub fn count<T: AsRecord>(trace: &[T], pred: impl Fn(&Record) -> bool) -> usize {
    trace.iter().filter(|t| pred(&t.as_record())).count()
}

/// Index of the first register write to `offset` (any width, any tag)
/// whose value satisfies `pred`.
#[must_use]
pub fn find_write<T: AsRecord>(
    trace: &[T],
    offset: usize,
    pred: impl Fn(u64) -> bool,
) -> Option<usize> {
    find(trace, |r| {
        r.is_write_to(offset) && r.io().is_some_and(|io| pred(io.value))
    })
}

/// How many register writes (any width) hit `offset`.
#[must_use]
pub fn count_writes<T: AsRecord>(trace: &[T], offset: usize) -> usize {
    count(trace, |r| r.is_write_to(offset))
}

/// Every register write to `offset`, in order, as `(width, value)`.
pub fn writes<T: AsRecord>(trace: &[T], offset: usize) -> impl Iterator<Item = (Width, u64)> + '_ {
    accesses(trace, Dir::Write, offset)
}

/// Every register read of `offset`, in order, as `(width, value)`.
pub fn reads<T: AsRecord>(trace: &[T], offset: usize) -> impl Iterator<Item = (Width, u64)> + '_ {
    accesses(trace, Dir::Read, offset)
}

/// Index of the first register read of `offset` (any width, any tag)
/// whose value satisfies `pred`.
#[must_use]
pub fn find_read<T: AsRecord>(
    trace: &[T],
    offset: usize,
    pred: impl Fn(u64) -> bool,
) -> Option<usize> {
    find(trace, |r| {
        r.is_read_of(offset) && r.io().is_some_and(|io| pred(io.value))
    })
}

/// How many register reads (any width) hit `offset`.
#[must_use]
pub fn count_reads<T: AsRecord>(trace: &[T], offset: usize) -> usize {
    count(trace, |r| r.is_read_of(offset))
}

/// Does the trace hold no register or port write at all ("probing only
/// reads")?
#[must_use]
pub fn only_reads<T: AsRecord>(trace: &[T]) -> bool {
    find(trace, |r| r.io().is_some_and(Io::is_write)).is_none()
}

/// Every fence, in order, with its index.
pub fn fences<T: AsRecord>(trace: &[T]) -> impl Iterator<Item = (usize, Fence)> + '_ {
    trace
        .iter()
        .enumerate()
        .filter_map(|(i, t)| match t.as_record() {
            Record::Fence(f) => Some((i, f)),
            _ => None,
        })
}

fn accesses<T: AsRecord>(
    trace: &[T],
    dir: Dir,
    offset: usize,
) -> impl Iterator<Item = (Width, u64)> + '_ {
    trace.iter().filter_map(move |t| {
        let r = t.as_record();
        let io = r.io()?;
        (io.dir == dir && io.offset == offset).then_some((io.width, io.value))
    })
}

/// The records (with their indices) about region or buffer `tag`.
pub fn tagged<T: AsRecord>(trace: &[T], tag: Tag) -> impl Iterator<Item = (usize, Record)> + '_ {
    trace.iter().enumerate().filter_map(move |(i, t)| {
        let r = t.as_record();
        let has = r.io().map(|io| io.tag).or(r.dma().map(|d| d.tag)) == Some(tag);
        has.then_some((i, r))
    })
}

/// Do records satisfying each predicate appear in this order (each after
/// the previous match)? `in_order(t, &[&is_sqe_write, &is_fence,
/// &is_doorbell])`.
#[must_use]
pub fn in_order<T: AsRecord>(trace: &[T], steps: &[&dyn Fn(&Record) -> bool]) -> bool {
    let mut at = 0;
    for step in steps {
        match find_from(trace, at, step) {
            Some(i) => at = i + 1,
            None => return false,
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn io(dir: Dir, offset: usize, value: u64) -> Record {
        Record::Mmio(Io {
            tag: "r",
            dir,
            offset,
            width: Width::W32,
            value,
        })
    }

    fn arb_record() -> impl Strategy<Value = Record> {
        prop_oneof![
            (any::<bool>(), 0usize..4, 0u64..4).prop_map(|(w, o, v)| io(
                if w { Dir::Write } else { Dir::Read },
                o * 4,
                v
            )),
            Just(Record::Fence(Fence::DmaWrite)),
        ]
    }

    proptest! {
        /// The scans agree with a direct model over (dir, offset, value) triples.
        #[test]
        fn scans_match_a_model(t in proptest::collection::vec(arb_record(), 0..40), off in 0usize..4, v in 0u64..4) {
            let off = off * 4;
            let model: Vec<(usize, u64)> = t.iter().enumerate().filter_map(|(i, r)| match r {
                Record::Mmio(Io { dir: Dir::Write, offset, value, .. }) if *offset == off => Some((i, *value)),
                _ => None,
            }).collect();
            prop_assert_eq!(count_writes(&t, off), model.len());
            prop_assert_eq!(find_write(&t, off, |x| x == v), model.iter().find(|m| m.1 == v).map(|m| m.0));
            prop_assert_eq!(writes(&t, off).map(|w| w.1).collect::<Vec<_>>(), model.iter().map(|m| m.1).collect::<Vec<_>>());
            let reads_model = t.iter().filter(|r| matches!(r, Record::Mmio(Io { dir: Dir::Read, offset, .. }) if *offset == off)).count();
            prop_assert_eq!(reads(&t, off).count(), reads_model);
            prop_assert_eq!(count_reads(&t, off), reads_model);
            let first_read = t.iter().position(|r| matches!(r, Record::Mmio(Io { dir: Dir::Read, offset, value, .. }) if *offset == off && *value == v));
            prop_assert_eq!(find_read(&t, off, |x| x == v), first_read);
            prop_assert_eq!(only_reads(&t), !t.iter().any(|r| matches!(r, Record::Mmio(Io { dir: Dir::Write, .. }))));
            let fence_idx: Vec<usize> = t.iter().enumerate().filter(|(_, r)| matches!(r, Record::Fence(_))).map(|(i, _)| i).collect();
            prop_assert_eq!(fences(&t).map(|f| f.0).collect::<Vec<_>>(), fence_idx);
            prop_assert_eq!(rfind(&t, |r| r.is_write_to(off)), model.last().map(|m| m.0));
        }
    }

    #[test]
    fn order_and_tags() {
        let t = [
            io(Dir::Write, 0, 1),
            Record::Fence(Fence::DmaWrite),
            io(Dir::Write, 4, 1),
        ];
        let fence = |r: &Record| r.is_write_fence();
        let db = |r: &Record| r.is_write_to(4);
        assert!(in_order(&t, &[&fence, &db]));
        assert!(!in_order(&t, &[&db, &fence]));
        assert_eq!(tagged(&t, "r").count(), 2);
        assert_eq!(find_from(&t, 5, |_| true), None);
    }
}
