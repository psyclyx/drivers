//! Sets of client addresses: `DECLARE_BITMAP(.., MEI_CLIENTS_MAX)`, as the
//! enumeration response carries the ME's (`valid_addresses[32]`) and as
//! the host allocates its own (`host_clients_map`).

/// `MEI_CLIENTS_MAX`: addresses are one byte.
pub const MEI_CLIENTS_MAX: usize = 256;

/// A set of the 256 one-byte client addresses, bit `a` at byte `a / 8`,
/// bit `a % 8` (the layout of `hbm_host_enum_response.valid_addresses`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AddrMap(pub [u8; 32]);

impl AddrMap {
    /// The empty set.
    pub const EMPTY: Self = Self([0; 32]);

    /// Is `a` in the set?
    #[inline]
    #[must_use]
    pub const fn contains(&self, a: u8) -> bool {
        self.0[(a / 8) as usize] & (1 << (a % 8)) != 0
    }
    /// Add `a`.
    #[inline]
    pub const fn insert(&mut self, a: u8) {
        self.0[(a / 8) as usize] |= 1 << (a % 8);
    }
    /// Remove `a`.
    #[inline]
    pub const fn remove(&mut self, a: u8) {
        self.0[(a / 8) as usize] &= !(1 << (a % 8));
    }
    /// How many addresses the set holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.iter().map(|b| b.count_ones() as usize).sum()
    }
    /// Is the set empty?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.iter().all(|&b| b == 0)
    }

    /// `find_next_bit(map, MEI_CLIENTS_MAX, from)`: the lowest member at
    /// or above `from`, or `None` (Linux's `MEI_CLIENTS_MAX`).
    #[must_use]
    pub fn next_from(&self, from: usize) -> Option<u8> {
        let mut a = from;
        while a < MEI_CLIENTS_MAX {
            let byte = self.0[a / 8] >> (a % 8);
            if byte == 0 {
                a = (a / 8 + 1) * 8;
                continue;
            }
            return Some((a + byte.trailing_zeros() as usize) as u8);
        }
        None
    }

    /// `find_first_zero_bit`: the lowest address not in the set, or `None`.
    #[must_use]
    pub fn first_free(&self) -> Option<u8> {
        let mut i = 0;
        while i < 32 {
            let b = self.0[i];
            if b != 0xff {
                return Some((i * 8) as u8 + (!b).trailing_zeros() as u8);
            }
            i += 1;
        }
        None
    }

    /// The members in ascending order.
    pub fn iter(&self) -> impl Iterator<Item = u8> + '_ {
        let mut next = 0usize;
        core::iter::from_fn(move || {
            let a = self.next_from(next)?;
            next = usize::from(a) + 1;
            Some(a)
        })
    }
}

impl core::fmt::Debug for AddrMap {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_set().entries(self.iter()).finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    proptest! {
        /// Against a sorted list: membership, `next_from`, `first_free`.
        #[test]
        fn matches_a_list(members in prop::collection::btree_set(any::<u8>(), 0..64), from in 0usize..300) {
            let mut m = AddrMap::EMPTY;
            for &a in &members { m.insert(a); }
            prop_assert_eq!(m.len(), members.len());
            prop_assert_eq!(m.iter().collect::<Vec<_>>(), members.iter().copied().collect::<Vec<_>>());
            prop_assert_eq!(m.next_from(from), members.iter().copied().find(|&a| usize::from(a) >= from));
            prop_assert_eq!(m.first_free(), (0..=255u8).find(|a| !members.contains(a)));
            for &a in &members { m.remove(a); }
            prop_assert!(m.is_empty());
        }
    }

    #[test]
    fn full_map_has_no_free_address() {
        let m = AddrMap([0xff; 32]);
        assert_eq!(m.first_free(), None);
        assert_eq!(m.next_from(255), Some(255));
        assert_eq!(m.next_from(256), None);
    }
}
