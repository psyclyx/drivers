//! HAL SRNG ring arithmetic (`hal.c`): the head/tail pointer state of a
//! source ring (host produces, device consumes) and a destination ring
//! (device produces, host consumes), as pure values.
//!
//! Pointers count **dwords**, not entries (`srng->u.src_ring.hp`,
//! `ring_size = entry_size * num_entries`), because that is what the
//! hardware's head/tail registers and the shared read-pointer words hold.
//! `entry_size` is in dwords too (`sizeof(desc) >> 2`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`SrcRing::new`] | `ath11k_hal_srng_setup()`, source half |
//! | [`SrcRing::num_free`] | `ath11k_hal_srng_src_num_free()` |
//! | [`SrcRing::next_entry`] | `ath11k_hal_srng_src_get_next_entry()` |
//! | [`SrcRing::reap_next`] | `ath11k_hal_srng_src_reap_next()` |
//! | [`SrcRing::next_reaped`] | `ath11k_hal_srng_src_get_next_reaped()` |
//! | [`SrcRing::set_tp`] | `ath11k_hal_srng_access_begin()`, source half |
//! | [`DstRing::next_entry`] | `ath11k_hal_srng_dst_get_next_entry()` |
//! | [`DstRing::num_avail`] | `ath11k_hal_srng_dst_num_free()` |
//! | [`DstRing::set_hp`] | `ath11k_hal_srng_access_begin()`, destination half |
//!
//! Linux trusts the pointer the device writes; here a pointer that is out
//! of range or not on an entry boundary is refused (`false`), so a corrupt
//! or departed device cannot make the host hand out a slot twice.

/// A ring geometry: `entries` entries of `entry` dwords.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    entry: u32,
    size: u32,
}

impl Geometry {
    /// `entries` entries of `entry` dwords; `None` unless both are nonzero,
    /// there are at least two entries and the ring fits a 16-bit-entry,
    /// 20-bit-dword size (`HAL_*_RING_BASE_MSB_RING_SIZE`).
    #[must_use]
    pub const fn new(entry: u32, entries: u32) -> Option<Self> {
        if entry == 0 || entry > 0xff || entries < 2 || entries > 0x1_0000 {
            return None;
        }
        let size = entry * entries;
        if size > 0x000f_ffff {
            return None;
        }
        Some(Self { entry, size })
    }
    /// Dwords per entry.
    #[must_use]
    pub const fn entry(&self) -> u32 {
        self.entry
    }
    /// Ring size in dwords (`ring_size`).
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }
    /// Number of entries.
    #[must_use]
    pub const fn entries(&self) -> u32 {
        self.size / self.entry
    }
    /// Ring size in bytes.
    #[must_use]
    pub const fn bytes(&self) -> usize {
        self.size as usize * 4
    }
    /// The pointer after `p` (`(p + entry_size) % ring_size`).
    #[inline]
    #[must_use]
    pub const fn next(&self, p: u32) -> u32 {
        let n = p + self.entry;
        if n >= self.size { n - self.size } else { n }
    }
    /// Is `p` a pointer this ring can hold (in range, on an entry)?
    #[inline]
    #[must_use]
    pub const fn valid(&self, p: u32) -> bool {
        p < self.size && p.is_multiple_of(self.entry)
    }
    /// The entry index of pointer `p`.
    #[inline]
    #[must_use]
    pub const fn index(&self, p: u32) -> u32 {
        p / self.entry
    }
}

/// A source ring: the host writes entries at `hp`, the device consumes up
/// to `tp`, the host reaps consumed entries up to `reap_hp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SrcRing {
    g: Geometry,
    hp: u32,
    cached_tp: u32,
    reap_hp: u32,
}

impl SrcRing {
    /// An empty ring (`hp = cached_tp = 0`, `reap_hp = ring_size -
    /// entry_size`).
    #[must_use]
    pub const fn new(g: Geometry) -> Self {
        Self {
            g,
            hp: 0,
            cached_tp: 0,
            reap_hp: g.size - g.entry,
        }
    }
    /// The geometry.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.g
    }
    /// The software head pointer (what the doorbell carries).
    #[must_use]
    pub const fn hp(&self) -> u32 {
        self.hp
    }
    /// The device tail pointer last read.
    #[must_use]
    pub const fn cached_tp(&self) -> u32 {
        self.cached_tp
    }
    /// The reap pointer.
    #[must_use]
    pub const fn reap_hp(&self) -> u32 {
        self.reap_hp
    }
    /// Take the device's tail pointer. `false` (unchanged) if it is not a
    /// pointer of this ring.
    #[inline]
    #[must_use]
    pub const fn set_tp(&mut self, tp: u32) -> bool {
        if !self.g.valid(tp) {
            return false;
        }
        self.cached_tp = tp;
        true
    }
    /// Entries the host may still write before catching up with the
    /// device's tail (one slot stays empty).
    #[inline]
    #[must_use]
    pub const fn num_free(&self) -> u32 {
        let (tp, hp, e) = (self.cached_tp, self.hp, self.g.entry);
        if tp > hp {
            (tp - hp) / e - 1
        } else {
            (self.g.size - hp + tp) / e - 1
        }
    }
    /// Claim the entry at `hp` and advance it; the reap pointer follows
    /// (rings that are not reaped). Returns the dword offset of the entry.
    #[inline]
    pub const fn next_entry(&mut self) -> Option<u32> {
        let next = self.g.next(self.hp);
        if next == self.cached_tp {
            return None;
        }
        let at = self.hp;
        self.hp = next;
        self.reap_hp = next;
        Some(at)
    }
    /// The next entry the device has consumed, for completion processing:
    /// advances `reap_hp` and returns its dword offset.
    #[inline]
    pub const fn reap_next(&mut self) -> Option<u32> {
        let next = self.g.next(self.reap_hp);
        if next == self.cached_tp {
            return None;
        }
        self.reap_hp = next;
        Some(next)
    }
    /// Claim the entry at `hp` if it has been reaped (CE send:
    /// `ath11k_hal_srng_src_get_next_reaped()`).
    #[inline]
    pub const fn next_reaped(&mut self) -> Option<u32> {
        if self.hp == self.reap_hp {
            return None;
        }
        let at = self.hp;
        self.hp = self.g.next(self.hp);
        Some(at)
    }
    /// Rebuild from reported pointers (a queue moving between contexts).
    /// `None` unless all three are pointers of this ring.
    #[must_use]
    pub const fn from_parts(g: Geometry, hp: u32, cached_tp: u32, reap_hp: u32) -> Option<Self> {
        if g.valid(hp) && g.valid(cached_tp) && g.valid(reap_hp) {
            Some(Self {
                g,
                hp,
                cached_tp,
                reap_hp,
            })
        } else {
            None
        }
    }
}

/// A destination ring: the device writes entries up to `hp`, the host
/// consumes from `tp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DstRing {
    g: Geometry,
    tp: u32,
    cached_hp: u32,
}

impl DstRing {
    /// An empty ring (`tp = cached_hp = 0`).
    #[must_use]
    pub const fn new(g: Geometry) -> Self {
        Self {
            g,
            tp: 0,
            cached_hp: 0,
        }
    }
    /// The geometry.
    #[must_use]
    pub const fn geometry(&self) -> Geometry {
        self.g
    }
    /// The software tail pointer (what the doorbell carries).
    #[must_use]
    pub const fn tp(&self) -> u32 {
        self.tp
    }
    /// The device head pointer last read.
    #[must_use]
    pub const fn cached_hp(&self) -> u32 {
        self.cached_hp
    }
    /// Take the device's head pointer; `true` if it moved (the caller then
    /// fences before reading entries, Linux's `dma_rmb()`). A pointer that
    /// is not one of this ring's leaves the state unchanged and returns
    /// `false`.
    #[inline]
    pub const fn set_hp(&mut self, hp: u32) -> bool {
        if !self.g.valid(hp) || hp == self.cached_hp {
            return false;
        }
        self.cached_hp = hp;
        true
    }
    /// Entries written by the device and not yet consumed.
    #[inline]
    #[must_use]
    pub const fn num_avail(&self) -> u32 {
        let (tp, hp, e) = (self.tp, self.cached_hp, self.g.entry);
        if hp >= tp {
            (hp - tp) / e
        } else {
            (self.g.size - tp + hp) / e
        }
    }
    /// Consume the entry at `tp`; returns its dword offset.
    #[inline]
    pub const fn next_entry(&mut self) -> Option<u32> {
        if self.tp == self.cached_hp {
            return None;
        }
        let at = self.tp;
        self.tp = self.g.next(self.tp);
        Some(at)
    }
    /// Rebuild from reported pointers. `None` unless both are pointers of
    /// this ring.
    #[must_use]
    pub const fn from_parts(g: Geometry, tp: u32, cached_hp: u32) -> Option<Self> {
        if g.valid(tp) && g.valid(cached_hp) {
            Some(Self { g, tp, cached_hp })
        } else {
            None
        }
    }
}

#[cfg(test)]
#[allow(clippy::many_single_char_names, clippy::single_match_else)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::collections::VecDeque;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    #[test]
    fn linux_initial_state() {
        let g = Geometry::new(4, 16).unwrap();
        let r = SrcRing::new(g);
        assert_eq!((r.hp(), r.cached_tp(), r.reap_hp()), (0, 0, 60));
        assert_eq!(r.num_free(), 15);
        assert!(Geometry::new(0, 4).is_none());
        assert!(Geometry::new(4, 1).is_none());
        assert!(Geometry::new(16, 0x1_0000).is_none());
    }

    #[derive(Debug, Clone)]
    enum Op {
        Send,
        DeviceConsumes(u8),
        Reap,
    }

    fn ops() -> impl Strategy<Value = Vec<Op>> {
        proptest::collection::vec(
            prop_oneof![
                Just(Op::Send),
                (0u8..8).prop_map(Op::DeviceConsumes),
                Just(Op::Reap)
            ],
            0..200,
        )
    }

    proptest! {
        /// The CE send/complete discipline (`next_reaped` + `reap_next`)
        /// against a queue model: slots come out in order, never more than
        /// `entries - 1` in flight, each completion is the oldest sent.
        #[test]
        fn src_ring_matches_a_queue(entry in 1u32..5, log in 1u32..6, ops in ops()) {
            let n = 1u32 << log;
            let g = Geometry::new(entry, n.max(2)).unwrap();
            let n = g.entries();
            let mut r = SrcRing::new(g);
            let mut sent: VecDeque<u32> = VecDeque::new(); // not yet consumed
            let mut consumed: VecDeque<u32> = VecDeque::new(); // consumed, not reaped
            let mut tp = 0u32;
            for op in ops {
                match op {
                    Op::Send => {
                        let free = n - 1 - (sent.len() + consumed.len()) as u32;
                        match r.next_reaped() {
                            Some(p) => { prop_assert!(free > 0); sent.push_back(p); }
                            None => prop_assert_eq!(free, 0),
                        }
                    }
                    Op::DeviceConsumes(k) => {
                        for _ in 0..k {
                            if let Some(p) = sent.pop_front() {
                                consumed.push_back(p);
                                tp = g.next(tp);
                            }
                        }
                        prop_assert!(r.set_tp(tp));
                        prop_assert_eq!(r.num_free(), n - 1 - sent.len() as u32);
                    }
                    Op::Reap => {
                        match r.reap_next() {
                            Some(p) => prop_assert_eq!(Some(p), consumed.pop_front()),
                            None => prop_assert!(consumed.is_empty()),
                        }
                    }
                }
            }
        }

        /// A destination ring hands out exactly what the device produced,
        /// in order.
        #[test]
        fn dst_ring_matches_a_queue(entry in 1u32..5, log in 1u32..6, steps in proptest::collection::vec(0u8..6, 0..100)) {
            let g = Geometry::new(entry, (1u32 << log).max(2)).unwrap();
            let n = g.entries();
            let mut r = DstRing::new(g);
            let mut hp = 0u32;
            let mut pending = 0u32;
            for k in steps {
                // The device produces up to k entries, never overrunning.
                for _ in 0..k {
                    if pending < n - 1 { hp = g.next(hp); pending += 1; }
                }
                r.set_hp(hp);
                prop_assert_eq!(r.num_avail(), pending);
                // The host consumes half.
                for _ in 0..pending.div_ceil(2) {
                    let p = r.next_entry();
                    prop_assert!(p.is_some());
                    pending -= 1;
                }
            }
        }

        #[test]
        fn bad_pointers_are_refused(entry in 1u32..5, log in 1u32..6, p in 0u32..1000) {
            let g = Geometry::new(entry, (1u32 << log).max(2)).unwrap();
            let mut s = SrcRing::new(g);
            let before = s;
            if !g.valid(p) {
                prop_assert!(!s.set_tp(p));
                prop_assert_eq!(s, before);
                let mut d = DstRing::new(g);
                prop_assert!(!d.set_hp(p));
                prop_assert_eq!(d, DstRing::new(g));
            }
        }
    }
}
