//! Index arithmetic of the Tigon3 rings, as pure functions the data path
//! and the proofs share: the chip reports a consumer (send ring, standard
//! ring) or a producer (return ring) through the status block, and the
//! driver must accept only an index inside the window it handed out.
//!
//! Every ring is a power of two in size (512, 1024, 2048, 4096) and the
//! indices live in `0..size`; Linux masks (`& (TG3_TX_RING_SIZE - 1)`,
//! `& tp->rx_ret_ring_mask`) where these functions compare.

/// Slots from `from` forward to `to`, wrapping (both `< size`).
#[inline(always)]
#[must_use]
pub const fn distance(size: u32, from: u32, to: u32) -> u32 {
    if to >= from {
        to - from
    } else {
        size - from + to
    }
}

/// The chip says it consumed up to `new`; the BDs in flight are
/// `head..tail`. `Some(released)` if `new` lies in `head..=tail` (so the
/// head may move there), `None` for an index outside the window (a
/// device fault; Linux `tg3_tx_recover()`).
#[inline(always)]
#[must_use]
pub const fn advance(size: u32, head: u32, tail: u32, new: u32) -> Option<u32> {
    if new >= size || head >= size || tail >= size {
        return None;
    }
    let d_new = distance(size, head, new);
    if d_new <= distance(size, head, tail) {
        Some(d_new)
    } else {
        None
    }
}

/// Is `slot` outside the BDs in flight (`head..tail`), i.e. released?
#[inline(always)]
#[must_use]
pub const fn released(size: u32, head: u32, tail: u32, slot: u32) -> bool {
    slot < size && distance(size, head, slot) >= distance(size, head, tail)
}

/// Has the chip finished every BD of a frame that used `count` BDs from
/// `first`? (Its last BD is released; the chip "never reports partial
/// packet sends", and the window is contiguous, so the rest are too.)
#[inline(always)]
#[must_use]
pub const fn handle_done(size: u32, head: u32, tail: u32, first: u32, count: u32) -> bool {
    if count == 0 || first >= size || count > size {
        return true;
    }
    let last = (first + (count - 1)) % size;
    released(size, head, tail, last)
}

/// Entries the chip has produced on a return ring and the host has not
/// consumed (`hw_idx - sw_idx` modulo the ring).
#[inline(always)]
#[must_use]
pub const fn pending(size: u32, consumer: u32, producer: u32) -> u32 {
    distance(size, consumer % size, producer % size)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// A ring as a list of in-flight slots.
    fn window(size: u32, head: u32, tail: u32) -> Vec<u32> {
        let mut v = Vec::new();
        let mut i = head;
        while i != tail {
            v.push(i);
            i = (i + 1) % size;
        }
        v
    }

    proptest! {
        #[test]
        fn advance_model(shift in 1u32..=12, h: u32, t: u32, n: u32) {
            let size = 1 << shift;
            let (h, t, n) = (h % size, t % size, n % size);
            let w = window(size, h, t);
            let ok = n == t || w.contains(&n);
            match advance(size, h, t, n) {
                Some(k) => {
                    prop_assert!(ok);
                    prop_assert_eq!(k as usize, w.iter().position(|&s| s == n).unwrap_or(w.len()));
                }
                None => prop_assert!(!ok),
            }
        }

        #[test]
        fn released_model(shift in 1u32..=12, h: u32, t: u32, s: u32) {
            let size = 1 << shift;
            let (h, t, s) = (h % size, t % size, s % size);
            prop_assert_eq!(released(size, h, t, s), !window(size, h, t).contains(&s));
        }

        #[test]
        fn handle_done_model(shift in 1u32..=10, h: u32, len: u32, off: u32, count: u32) {
            let size = 1u32 << shift;
            let h = h % size;
            let len = len % size;
            let t = (h + len) % size;
            // A handle within the window, or one before it.
            let count = 1 + count % size.max(1);
            let first = (h + off % size) % size;
            let w = window(size, h, t);
            let slots: Vec<u32> = (0..count.min(size)).map(|i| (first + i) % size).collect();
            if slots.iter().all(|s| w.contains(s)) || slots.iter().all(|s| !w.contains(s)) {
                prop_assert_eq!(
                    handle_done(size, h, t, first, count),
                    slots.iter().all(|s| !w.contains(s))
                );
            }
        }
    }
}
