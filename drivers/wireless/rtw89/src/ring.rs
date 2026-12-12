//! The index arithmetic of an rtw89 buffer-descriptor ring (Linux `pci.c`,
//! `pci.h`: `struct rtw89_pci_dma_ring`'s `len`/`wp`/`rp`,
//! `rtw89_pci_dma_recalc()`, `rtw89_pci_get_avail_txbd_num()`,
//! `rtw89_pci_tx_bd_ring_update()`, `rtw89_pci_get_rx_skb_idx()`,
//! `rtw89_pci_rxbd_increase()`), as a `Copy` value with no memory and no
//! registers. Verified by Kani in `proofs.rs`.
//!
//! Every ring has one index register: the host's write pointer (`wp`, the
//! low 12 bits, written by the driver) and the device's read pointer (the
//! "hardware index", bits 27:16, read by the driver into `rp`).
//!
//! * A **TX** ring is host-produced: the driver fills descriptors at `wp`,
//!   advances it and writes it as the doorbell; the device consumes up to
//!   its index. One slot stays empty so full and empty differ
//!   ("reserved 1 desc check ring is full or not").
//! * An **RX** ring is device-produced: the driver hands buffers by moving
//!   `wp`, the device fills up to its index, and the count of filled
//!   buffers is the distance from `wp` to the device index. On chips with
//!   `rx_ring_eq_is_full` (RTL8922A) equal indexes mean *full*, so `wp`
//!   starts at `len - 1` and the next buffer is `wp + 1`.
//!
//! Unlike Linux, a device index at or beyond the ring length is rejected
//! (`None`) rather than turned into a count larger than the ring.

use crate::regs::bits::{TXBD_HOST_IDX_MASK, TXBD_HW_IDX_MASK, TXBD_HW_IDX_SHIFT};

/// The largest ring the 12-bit index and `*_NUM` fields describe.
pub const MAX_LEN: u16 = 0xfff;

/// The index state of one ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdIndex {
    len: u16,
    wp: u16,
    rp: u16,
}

/// The device's index in an index register value (`TXBD_HW_IDX_MASK`).
#[inline]
#[must_use]
pub const fn hw_idx(reg: u32) -> u16 {
    ((reg & TXBD_HW_IDX_MASK) >> TXBD_HW_IDX_SHIFT) as u16
}

/// The host's index in an index register value (`TXBD_HOST_IDX_MASK`).
#[inline]
#[must_use]
pub const fn host_idx(reg: u32) -> u16 {
    (reg & TXBD_HOST_IDX_MASK) as u16
}

/// `a` to `b` going forward around a ring of `len` (both `< len`).
#[inline]
#[must_use]
pub const fn distance(len: u16, a: u16, b: u16) -> u16 {
    if b >= a { b - a } else { len - (a - b) }
}

#[allow(clippy::len_without_is_empty)] // a ring always has descriptors
impl BdIndex {
    /// A ring of `len` descriptors (`2..=`[`MAX_LEN`]) with both indexes 0.
    #[inline]
    #[must_use]
    pub const fn new(len: u16) -> Option<Self> {
        if len < 2 || len > MAX_LEN {
            return None;
        }
        Some(Self { len, wp: 0, rp: 0 })
    }

    /// Rebuild from reported numbers; `None` unless both are in range.
    #[inline]
    #[must_use]
    pub const fn restore(len: u16, wp: u16, rp: u16) -> Option<Self> {
        if len < 2 || len > MAX_LEN || wp >= len || rp >= len {
            return None;
        }
        Some(Self { len, wp, rp })
    }

    /// Descriptors.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> u16 {
        self.len
    }
    /// The host index.
    #[inline]
    #[must_use]
    pub const fn wp(&self) -> u16 {
        self.wp
    }
    /// The device index last read.
    #[inline]
    #[must_use]
    pub const fn rp(&self) -> u16 {
        self.rp
    }

    /// `rtw89_pci_reset_trx_rings()` for a TX ring: both indexes 0.
    #[inline]
    pub fn reset_tx(&mut self) {
        self.wp = 0;
        self.rp = 0;
    }

    /// `rtw89_pci_reset_trx_rings()` for an RX ring: `wp` is `len - 1` on
    /// `eq_is_full` chips, 0 otherwise; `rp` 0.
    #[inline]
    pub fn reset_rx(&mut self, eq_is_full: bool) {
        self.wp = if eq_is_full { self.len - 1 } else { 0 };
        self.rp = 0;
    }

    /// `rtw89_pci_get_avail_txbd_num()`: descriptors the host may still
    /// fill, one held back.
    #[inline]
    #[must_use]
    pub const fn tx_avail(&self) -> u16 {
        if self.rp > self.wp {
            self.rp - self.wp - 1
        } else {
            self.len - (self.wp - self.rp) - 1
        }
    }

    /// Descriptors handed to the device and not yet seen consumed.
    #[inline]
    #[must_use]
    pub const fn tx_in_flight(&self) -> u16 {
        distance(self.len, self.rp, self.wp)
    }

    /// `rtw89_pci_tx_bd_ring_update()`: the host filled `n` more
    /// descriptors. `false` (nothing changed) if `n` exceeds
    /// [`tx_avail`](Self::tx_avail).
    #[inline]
    #[must_use]
    pub fn tx_advance(&mut self, n: u16) -> bool {
        if n > self.tx_avail() {
            return false;
        }
        let w = self.wp + n;
        self.wp = if w < self.len { w } else { w - self.len };
        true
    }

    /// `rtw89_pci_dma_recalc(tx = true)`: the device's index from `reg`;
    /// returns how many descriptors it consumed since the last look and
    /// remembers its index. `None` (nothing changed) if the index is
    /// outside the ring or beyond what the host published.
    #[inline]
    #[must_use]
    pub fn tx_recalc(&mut self, reg: u32) -> Option<u16> {
        let cur = hw_idx(reg);
        if cur >= self.len || distance(self.len, self.rp, cur) > self.tx_in_flight() {
            return None;
        }
        let cnt = distance(self.len, self.rp, cur);
        self.rp = cur;
        Some(cnt)
    }

    /// `rtw89_pci_get_rx_skb_idx()`: the next buffer to look at.
    #[inline]
    #[must_use]
    pub const fn rx_next(&self, eq_is_full: bool) -> u16 {
        if !eq_is_full {
            return self.wp;
        }
        let n = self.wp + 1;
        if n >= self.len { 0 } else { n }
    }

    /// `rtw89_pci_dma_recalc(tx = false)`: how many buffers the device
    /// filled past the host's index. `None` if its index is outside the ring.
    #[inline]
    #[must_use]
    pub fn rx_recalc(&mut self, reg: u32, eq_is_full: bool) -> Option<u16> {
        let cur = hw_idx(reg);
        if cur >= self.len {
            return None;
        }
        let cnt = distance(self.len, self.rx_next(eq_is_full), cur);
        self.rp = cur;
        Some(cnt)
    }

    /// `rtw89_pci_rxbd_increase()`: the host is done with `n` buffers
    /// (`n < len`).
    #[inline]
    pub fn rx_advance(&mut self, n: u16) {
        let n = n % self.len;
        let w = self.wp + n;
        self.wp = if w < self.len { w } else { w - self.len };
    }
}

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

    /// Linux's expressions, verbatim, as the model.
    fn linux_avail(len: u32, wp: u32, rp: u32) -> u32 {
        if rp > wp {
            rp - wp - 1
        } else {
            len - (wp - rp) - 1
        }
    }
    fn linux_recalc(len: u32, wp: u32, rp: u32, cur: u32, tx: bool, eq: bool) -> u32 {
        if tx {
            if cur >= rp {
                cur - rp
            } else {
                len - (rp - cur)
            }
        } else {
            let wp = if eq { wp + 1 } else { wp };
            if cur >= wp {
                cur - wp
            } else {
                len - (wp - cur)
            }
        }
    }

    proptest! {
        #[test]
        fn tx_matches_linux(len in 2u16..300, ops in proptest::collection::vec((0u16..300, any::<bool>()), 0..64)) {
            let mut r = BdIndex::new(len).unwrap();
            for (n, consume) in ops {
                if consume {
                    // The device consumes some of what is in flight.
                    let k = n % (r.tx_in_flight() + 1);
                    let cur = (r.rp() + k) % len;
                    let want = linux_recalc(u32::from(len), u32::from(r.wp()), u32::from(r.rp()), u32::from(cur), true, false);
                    prop_assert_eq!(r.tx_recalc(u32::from(cur) << 16).map(u32::from), Some(want));
                } else {
                    let avail = r.tx_avail();
                    prop_assert_eq!(u32::from(avail), linux_avail(u32::from(len), u32::from(r.wp()), u32::from(r.rp())));
                    prop_assert!(avail < len);
                    let ok = r.tx_advance(n);
                    prop_assert_eq!(ok, n <= avail);
                }
                prop_assert!(r.wp() < len && r.rp() < len);
            }
        }

        #[test]
        fn rx_matches_linux(len in 2u16..300, eq: bool, steps in proptest::collection::vec(0u16..300, 0..64)) {
            let mut r = BdIndex::new(len).unwrap();
            r.reset_rx(eq);
            for k in steps {
                let cur = (r.rx_next(eq) + k % len) % len;
                let want = linux_recalc(u32::from(len), u32::from(r.wp()), 0, u32::from(cur), false, eq);
                let got = r.rx_recalc(u32::from(cur) << 16, eq).unwrap();
                prop_assert_eq!(u32::from(got), want % u32::from(len));
                prop_assert!(got < len);
                r.rx_advance(got);
                prop_assert_eq!(r.rx_next(eq), cur);
            }
        }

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

    #[test]
    fn out_of_range_indexes_are_refused() {
        let mut r = BdIndex::new(8).unwrap();
        assert!(r.tx_advance(3));
        assert_eq!(r.tx_recalc(9 << 16), None);
        assert_eq!(r.tx_recalc(5 << 16), None, "beyond what was published");
        assert_eq!(r.tx_recalc(2 << 16), Some(2));
        assert_eq!(r.rx_recalc(8 << 16, false), None);
        assert_eq!(hw_idx(0x0ab0_0123), 0xab0);
        assert_eq!(host_idx(0x0ab0_0123), 0x123);
    }
}
