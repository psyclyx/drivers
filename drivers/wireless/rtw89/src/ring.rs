//! The FWCMD ring's multi-tag window (Linux `pci.c`
//! `rtw89_pci_release_fwcmd()`), as a `Copy` value over the family crate's
//! [`BdIndex`] (`realtek::ring`: the index register and the `wp`/`rp`
//! arithmetic rtw88 shares). Verified by Kani in `proofs.rs`.

use realtek::ring::{BdIndex, distance};

/// The FWCMD ring's buffer reclaim (`rtw89_pci_release_fwcmd()`): Linux
/// frees completed H2C buffers except the last `RTW89_PCI_MULTITAG` the
/// device consumed (its multi-tag DMA may still be reading them). With one
/// buffer per descriptor, a slot is reusable once it is behind that window;
/// this is the window's trailing edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Holdback {
    released: u16,
}

/// `RTW89_PCI_MULTITAG`.
pub const MULTITAG: u16 = 8;

impl Holdback {
    /// Nothing held.
    #[inline]
    #[must_use]
    pub const fn new() -> Self {
        Self { released: 0 }
    }

    /// A window whose oldest held slot is `released` (for rebuilding a ring).
    #[inline]
    #[must_use]
    pub const fn at(released: u16) -> Self {
        Self { released }
    }

    /// The oldest slot still held.
    #[inline]
    #[must_use]
    pub const fn released(&self) -> u16 {
        self.released
    }

    /// After the device's index moved to `ring.rp()`: release all but the
    /// last [`MULTITAG`] consumed slots. Returns how many were released.
    #[inline]
    pub fn reclaim(&mut self, ring: &BdIndex) -> u16 {
        let held = distance(ring.len(), self.released, ring.rp());
        if held <= MULTITAG {
            return 0;
        }
        let n = held - MULTITAG;
        let r = self.released + n;
        self.released = if r < ring.len() { r } else { r - ring.len() };
        n
    }

    /// `release_all` (`rtw89_pci_ops_reset()`): everything consumed is free.
    #[inline]
    pub fn release_all(&mut self, ring: &BdIndex) {
        self.released = ring.rp();
    }

    /// Slots the host may fill: descriptors free *and* buffers not held
    /// (`len - 1 - distance(released, wp)`).
    #[inline]
    #[must_use]
    pub const fn avail(&self, ring: &BdIndex) -> u16 {
        ring.len() - 1 - distance(ring.len(), self.released, ring.wp())
    }

    /// Back to the ring's start.
    #[inline]
    pub fn reset(&mut self) {
        self.released = 0;
    }
}

impl Default for Holdback {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn holdback_never_lets_the_host_reach_held_slots(len in 10u16..200, ops in proptest::collection::vec((0u16..50, any::<bool>()), 0..80)) {
            let mut r = BdIndex::new(len).unwrap();
            let mut h = Holdback::new();
            for (n, consume) in ops {
                if consume {
                    let k = n % (r.tx_in_flight() + 1);
                    let cur = (r.rp() + k) % len;
                    let _ = r.tx_recalc(u32::from(cur) << 16).unwrap();
                    h.reclaim(&r);
                    prop_assert!(distance(len, h.released(), r.rp()) <= MULTITAG);
                } else {
                    let n = n.min(h.avail(&r));
                    prop_assert!(h.avail(&r) <= r.tx_avail());
                    prop_assert!(r.tx_advance(n));
                }
                // Free slots never overlap the held window [released, rp).
                prop_assert!(distance(len, h.released(), r.wp()) < len);
            }
        }
    }
}
