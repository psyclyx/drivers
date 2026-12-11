//! Queue position arithmetic shared by the command, event and PRI queues
//! (IHI 0070 §3.5 "Command and Event queues"; Linux `Q_IDX`, `Q_WRP`,
//! `Q_OVF`, `queue_has_space()`, `queue_full()`, `queue_empty()`,
//! `queue_consumed()`, `queue_inc_prod_n()`).
//!
//! A queue of `2^shift` entries is indexed by a `PROD`/`CONS` value whose
//! low `shift` bits are the slot and bit `shift` is a wrap flag that flips
//! each time the index passes the end, so every slot is usable: equal
//! indices with equal wrap flags mean empty, with different flags full.
//! Bit 31 of the event and PRI queues' `PROD` is an overflow flag the
//! consumer acknowledges by copying it into `CONS`; bits 30:24 of
//! `CMDQ_CONS` report a command error. Neither takes part in the arithmetic.

/// `Q_OVERFLOW_FLAG`: bit 31 of `EVTQ_PROD`/`PRIQ_PROD` (and `CONS`).
pub const Q_OVERFLOW_FLAG: u32 = 1 << 31;
/// The largest `shift` the arithmetic supports: the wrap flag must stay
/// below the overflow and error fields (`CMDQS`/`EVTQS`/`PRIQS` are at
/// most 19 in the architecture).
pub const MAX_SHIFT: u8 = 23;

/// The geometry of one queue: `2^shift` entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Queue {
    shift: u8,
}

impl Queue {
    /// A queue of `2^shift` entries, or `None` past [`MAX_SHIFT`].
    #[inline]
    #[must_use]
    pub const fn new(shift: u8) -> Option<Self> {
        if shift > MAX_SHIFT {
            None
        } else {
            Some(Self { shift })
        }
    }

    /// `max_n_shift`.
    #[inline(always)]
    #[must_use]
    pub const fn shift(self) -> u8 {
        self.shift
    }

    /// Number of entries.
    #[inline(always)]
    #[must_use]
    pub const fn entries(self) -> u32 {
        1 << self.shift
    }

    /// `Q_IDX`: the slot `p` names.
    #[inline(always)]
    #[must_use]
    pub const fn idx(self, p: u32) -> u32 {
        p & ((1 << self.shift) - 1)
    }

    /// `Q_WRP`: the wrap flag of `p`, in place.
    #[inline(always)]
    #[must_use]
    pub const fn wrp(self, p: u32) -> u32 {
        p & (1 << self.shift)
    }

    /// `Q_POS`: wrap flag and slot, without the overflow or error fields.
    #[inline(always)]
    #[must_use]
    pub const fn pos(self, p: u32) -> u32 {
        self.wrp(p) | self.idx(p)
    }

    /// `Q_OVF`: the overflow flag of `p`, in place.
    #[inline(always)]
    #[must_use]
    pub const fn ovf(p: u32) -> u32 {
        p & Q_OVERFLOW_FLAG
    }

    /// `queue_full()`.
    #[inline(always)]
    #[must_use]
    pub const fn is_full(self, prod: u32, cons: u32) -> bool {
        self.idx(prod) == self.idx(cons) && self.wrp(prod) != self.wrp(cons)
    }

    /// `queue_empty()`.
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(self, prod: u32, cons: u32) -> bool {
        self.idx(prod) == self.idx(cons) && self.wrp(prod) == self.wrp(cons)
    }

    /// Entries written and not yet consumed.
    #[inline(always)]
    #[must_use]
    pub const fn len(self, prod: u32, cons: u32) -> u32 {
        self.entries().wrapping_sub(self.space(prod, cons))
    }

    /// Free slots (`queue_has_space()`'s `space`).
    #[inline(always)]
    #[must_use]
    pub const fn space(self, prod: u32, cons: u32) -> u32 {
        let (p, c) = (self.idx(prod), self.idx(cons));
        if self.wrp(prod) == self.wrp(cons) {
            self.entries().wrapping_sub(p.wrapping_sub(c))
        } else {
            c.wrapping_sub(p)
        }
    }

    /// `queue_has_space(q, n)`.
    #[inline(always)]
    #[must_use]
    pub const fn has_space(self, prod: u32, cons: u32, n: u32) -> bool {
        self.space(prod, cons) >= n
    }

    /// `queue_consumed(q, prod)`: has the consumer at `cons` passed the
    /// entry at `prod`?
    #[inline(always)]
    #[must_use]
    pub const fn consumed(self, cons: u32, prod: u32) -> bool {
        (self.wrp(cons) == self.wrp(prod) && self.idx(cons) > self.idx(prod))
            || (self.wrp(cons) != self.wrp(prod) && self.idx(cons) <= self.idx(prod))
    }

    /// `queue_inc_prod_n()`: `p` advanced by `n` slots, keeping its
    /// overflow flag (`n` at most the queue size).
    #[inline(always)]
    #[must_use]
    pub const fn inc(self, p: u32, n: u32) -> u32 {
        let wrap_mask = (1u32 << (self.shift + 1)) - 1;
        Self::ovf(p) | (self.pos(p).wrapping_add(n) & wrap_mask)
    }

    /// Byte offset of `p`'s slot for entries of `1 << ent_shift` bytes.
    #[inline(always)]
    #[must_use]
    pub const fn offset(self, p: u32, ent_shift: u8) -> usize {
        (self.idx(p) as usize) << ent_shift
    }

    /// Is `p` a value this queue's position field can hold (nothing set
    /// between the wrap flag and the overflow/error fields)?
    #[inline(always)]
    #[must_use]
    pub const fn is_position(self, p: u32) -> bool {
        let used = (1u32 << (self.shift + 1)) - 1;
        p & !used & !Q_OVERFLOW_FLAG & !(0x7f << 24) == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// The reference: positions are integers modulo `2 * entries`.
    fn model_len(q: Queue, prod: u32, cons: u32) -> u32 {
        let m = 2 * q.entries();
        (q.pos(prod) + m - q.pos(cons)) % m
    }

    #[test]
    fn linux_examples() {
        let q = Queue::new(3).unwrap();
        assert!(q.is_empty(0, 0));
        assert!(q.is_full(0b1000, 0));
        assert_eq!(q.space(0, 0), 8);
        assert_eq!(q.space(5, 2), 5);
        assert_eq!(q.space(0b1000 | 1, 3), 2);
        assert_eq!(q.inc(7, 1), 0b1000);
        assert_eq!(q.inc(0b1111, 1), 0);
        assert_eq!(q.inc(Q_OVERFLOW_FLAG | 7, 2), Q_OVERFLOW_FLAG | 0b1001);
        assert!(q.consumed(4, 3));
        assert!(!q.consumed(3, 3));
        assert!(q.consumed(0b1000, 7));
        assert!(!q.consumed(7, 7));
        assert!(Queue::new(MAX_SHIFT + 1).is_none());
        assert!(q.is_position(0b1111 | Q_OVERFLOW_FLAG));
        assert!(!q.is_position(0b1_0000));
    }

    proptest! {
        /// For every reachable (prod, cons) pair: `len` matches the modular
        /// model, `space + len == entries`, and full/empty are its ends.
        #[test]
        fn arithmetic_matches_modular_model(shift in 0u8..=8, cons in any::<u32>(), len in any::<u32>()) {
            let q = Queue::new(shift).unwrap();
            let cons = q.pos(cons);
            let len = len % (q.entries() + 1);
            let prod = q.inc(cons, len);
            prop_assert_eq!(model_len(q, prod, cons), len);
            prop_assert_eq!(q.len(prod, cons), len);
            prop_assert_eq!(q.space(prod, cons) + len, q.entries());
            prop_assert_eq!(q.is_empty(prod, cons), len == 0);
            prop_assert_eq!(q.is_full(prod, cons), len == q.entries());
            prop_assert!(q.has_space(prod, cons, q.entries() - len));
        }

        /// `consumed(cons, p)` holds exactly for the entries behind the
        /// consumer: those `cons` has moved past, up to a queue's worth.
        #[test]
        fn consumed_is_behind_the_consumer(shift in 0u8..=8, p in any::<u32>(), ahead in any::<u32>()) {
            let q = Queue::new(shift).unwrap();
            let p = q.pos(p);
            let ahead = ahead % (q.entries() + 1);
            let cons = q.inc(p, ahead);
            prop_assert_eq!(q.consumed(cons, p), ahead >= 1);
        }
    }
}
