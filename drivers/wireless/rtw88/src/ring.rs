//! The index arithmetic of an rtw88 buffer-descriptor ring (Linux `pci.h`
//! `struct rtw_pci_ring`'s `len`/`wp`/`rp`, `avail_desc()`; `pci.c`
//! `rtw_pci_tx_write_data()`'s `wp` advance, `rtw_pci_tx_isr()`'s
//! consumed count, `rtw_pci_get_hw_rx_ring_nr()`, `rtw_pci_rx_napi()`'s
//! `rp = wp = cur_rp`), as a `Copy` value with no memory and no registers.
//! Verified by Kani in `proofs.rs`.
//!
//! Every ring has one index register: the host's index in bits 11:0
//! (written by the driver) and the device's in bits 27:16 (read).
//!
//! * A **TX** ring is host-produced: the driver fills descriptors at `wp`,
//!   advances it and writes it as the doorbell; the device consumes up to
//!   its index, which the driver reads into `rp`. One descriptor stays
//!   empty so full and empty differ ("one element is reserved to know if
//!   the ring is closed").
//! * The **RX** ring is device-produced: the device fills buffers from the
//!   host's index up to its own; the count is the distance from `wp` to it.
//!   Once the host is done with them it moves both indexes there and
//!   writes the host index back.
//!
//! Unlike Linux, a device index at or beyond the ring length (or, on TX,
//! beyond what the host published) is rejected (`None`) rather than turned
//! into a count.

use crate::regs::bits::{TRX_BD_HW_IDX_MASK, TRX_BD_HW_IDX_SHIFT, TRX_BD_IDX_MASK};

/// The largest ring the 12-bit index fields describe (`TRX_BD_IDX_MASK`).
pub const MAX_LEN: u16 = 0xfff;

/// The device's index in an index register value (`TRX_BD_HW_IDX_MASK`).
#[inline]
#[must_use]
pub const fn hw_idx(reg: u32) -> u16 {
    ((reg & TRX_BD_HW_IDX_MASK) >> TRX_BD_HW_IDX_SHIFT) as u16
}

/// The host's index in an index register value (`TRX_BD_IDX_MASK`).
#[inline]
#[must_use]
pub const fn host_idx(reg: u32) -> u16 {
    (reg & TRX_BD_IDX_MASK) as u16
}

/// `a` to `b` going forward around a ring of `len` (both `< len`).
#[inline]
#[must_use]
pub const fn distance(len: u16, a: u16, b: u16) -> u16 {
    if b >= a { b - a } else { len - (a - b) }
}

/// `avail_desc(wp, rp, len)`, Linux's expression.
#[inline]
#[must_use]
pub const fn avail_desc(wp: u16, rp: u16, len: u16) -> u16 {
    if rp > wp {
        rp - wp - 1
    } else {
        len - wp + rp - 1
    }
}

/// The index state of one ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdIndex {
    len: u16,
    wp: u16,
    rp: u16,
}

#[allow(clippy::len_without_is_empty)] // a ring always has descriptors
impl BdIndex {
    /// A ring of `len` descriptors (`2..=`[`MAX_LEN`]) with both indexes 0
    /// (`rtw_pci_init_tx_ring()` refuses `len > TRX_BD_IDX_MASK`).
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

    /// `rtw_pci_reset_buf_desc()`: both indexes 0.
    #[inline]
    pub fn reset(&mut self) {
        self.wp = 0;
        self.rp = 0;
    }

    /// `avail_desc()`: descriptors the host may still fill, one held back.
    #[inline]
    #[must_use]
    pub const fn tx_avail(&self) -> u16 {
        avail_desc(self.wp, self.rp, self.len)
    }

    /// Descriptors handed to the device and not yet seen consumed.
    #[inline]
    #[must_use]
    pub const fn tx_in_flight(&self) -> u16 {
        distance(self.len, self.rp, self.wp)
    }

    /// `if (++ring->r.wp >= ring->r.len) ring->r.wp = 0`, `n` times;
    /// `false` (nothing changed) if `n` exceeds [`tx_avail`](Self::tx_avail).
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

    /// `rtw_pci_tx_isr()`: the device's index from `reg`; returns how many
    /// descriptors it consumed since the last look and remembers its index.
    /// `None` (nothing changed) if the index is outside the ring or beyond
    /// what the host published.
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

    /// `rtw_pci_get_hw_rx_ring_nr()`: buffers the device filled past the
    /// host's index. `None` if its index is outside the ring.
    #[inline]
    #[must_use]
    pub const fn rx_filled(&self, reg: u32) -> Option<u16> {
        let cur = hw_idx(reg);
        if cur >= self.len {
            return None;
        }
        Some(distance(self.len, self.wp, cur))
    }

    /// The `n`th buffer after the host's index (`cur_rp` in `rtw_pci_rx_napi()`).
    #[inline]
    #[must_use]
    pub const fn rx_slot(&self, n: u16) -> u16 {
        let s = self.wp as u32 + n as u32;
        (s % self.len as u32) as u16
    }

    /// `ring->r.rp = cur_rp; ring->r.wp = cur_rp`: the host is done with
    /// `n` more buffers.
    #[inline]
    pub fn rx_advance(&mut self, n: u16) {
        let next = self.rx_slot(n % self.len);
        self.wp = next;
        self.rp = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn tx_matches_linux(len in 2u16..300, ops in proptest::collection::vec((0u16..300, any::<bool>()), 0..64)) {
            let mut r = BdIndex::new(len).unwrap();
            for (n, consume) in ops {
                if consume {
                    let k = n % (r.tx_in_flight() + 1);
                    let cur = (r.rp() + k) % len;
                    // linux: rtw_pci_tx_isr()'s count
                    let want = if cur >= r.rp() { cur - r.rp() } else { len - (r.rp() - cur) };
                    prop_assert_eq!(r.tx_recalc(u32::from(cur) << 16), Some(want));
                } else {
                    let avail = r.tx_avail();
                    prop_assert!(avail < len);
                    // One element always stays free.
                    prop_assert_eq!(avail + r.tx_in_flight(), len - 1);
                    let ok = r.tx_advance(n);
                    prop_assert_eq!(ok, n <= avail);
                }
                prop_assert!(r.wp() < len && r.rp() < len);
            }
        }

        #[test]
        fn rx_counts_what_the_device_filled(len in 2u16..300, steps in proptest::collection::vec(0u16..300, 0..64)) {
            let mut r = BdIndex::new(len).unwrap();
            for k in steps {
                let fill = k % len;
                let cur = r.rx_slot(fill);
                let got = r.rx_filled(u32::from(cur) << 16).unwrap();
                prop_assert_eq!(got, fill);
                r.rx_advance(got);
                prop_assert_eq!((r.wp(), r.rp()), (cur, cur));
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
        assert_eq!(r.rx_filled(8 << 16), None);
        assert_eq!(hw_idx(0x0ab0_0123), 0xab0);
        assert_eq!(host_idx(0x0ab0_0123), 0x123);
        assert_eq!(avail_desc(0, 0, 128), 127);
        assert!(BdIndex::new(0x1000).is_none());
    }
}
