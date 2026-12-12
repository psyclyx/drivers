//! The index arithmetic of a Realtek PCIe buffer-descriptor ring, as a
//! `Copy` value with no memory and no registers. Verified by Kani in
//! `proofs.rs`.
//!
//! Linux writes it twice, with the same register format and the same
//! expressions:
//!
//! * rtw88 (`pci.h` `struct rtw_pci_ring`'s `len`/`wp`/`rp`, `avail_desc()`;
//!   `pci.c` `rtw_pci_tx_write_data()`'s `wp` advance, `rtw_pci_tx_isr()`'s
//!   consumed count, `rtw_pci_get_hw_rx_ring_nr()`, `rtw_pci_rx_napi()`);
//! * rtw89 (`pci.h` `struct rtw89_pci_dma_ring`, `pci.c`
//!   `rtw89_pci_dma_recalc()`, `rtw89_pci_get_avail_txbd_num()`,
//!   `rtw89_pci_tx_bd_ring_update()`, `rtw89_pci_get_rx_skb_idx()`,
//!   `rtw89_pci_rxbd_increase()`).
//!
//! Every ring has one index register: the host's index (`wp`) in bits 11:0,
//! written by the driver, and the device's (the "hardware index") in bits
//! 27:16, read by the driver into `rp`.
//!
//! * A **TX** ring is host-produced: the driver fills descriptors at `wp`,
//!   advances it and writes it as the doorbell; the device consumes up to
//!   its index. One descriptor stays empty so full and empty differ
//!   (rtw88: "one element is reserved to know if the ring is closed";
//!   rtw89: "reserved 1 desc check ring is full or not").
//! * An **RX** ring is device-produced: the device fills buffers from the
//!   host's index up to its own; the count of filled buffers is the distance
//!   from the next buffer to it. Once the host is done with buffers it
//!   moves `wp` past them and writes it back. On rtw89 chips with
//!   `rx_ring_eq_is_full` (RTL8922A) equal indexes mean *full*, so `wp`
//!   starts at `len - 1` and the next buffer is `wp + 1`; every RX method
//!   takes that rule as `eq_is_full` (rtw88 has no such chip: `false`).
//!
//! Unlike Linux, a device index at or beyond the ring length (or, on TX,
//! beyond what the host published) is rejected (`None`) rather than turned
//! into a count.

/// `TRX_BD_IDX_MASK` (rtw88) / `TXBD_HOST_IDX_MASK` (rtw89): the host's
/// index in an index register.
pub const HOST_IDX_MASK: u32 = 0xfff;
/// `TRX_BD_HW_IDX_MASK` (rtw88) / `TXBD_HW_IDX_MASK` (rtw89): the device's
/// index in an index register.
pub const HW_IDX_MASK: u32 = 0xfff << HW_IDX_SHIFT;
/// `TRX_BD_HW_IDX_SHIFT` / `TXBD_HW_IDX_SHIFT`.
pub const HW_IDX_SHIFT: u32 = 16;

/// The largest ring the 12-bit index and `*_NUM` fields describe
/// (`rtw_pci_init_tx_ring()` refuses `len > TRX_BD_IDX_MASK`).
pub const MAX_LEN: u16 = 0xfff;

/// The device's index in an index register value.
#[inline]
#[must_use]
pub const fn hw_idx(reg: u32) -> u16 {
    ((reg & HW_IDX_MASK) >> HW_IDX_SHIFT) as u16
}

/// The host's index in an index register value.
#[inline]
#[must_use]
pub const fn host_idx(reg: u32) -> u16 {
    (reg & HOST_IDX_MASK) as u16
}

/// `a` to `b` going forward around a ring of `len` (both `< len`).
#[inline]
#[must_use]
pub const fn distance(len: u16, a: u16, b: u16) -> u16 {
    if b >= a { b - a } else { len - (a - b) }
}

/// `avail_desc(wp, rp, len)` (rtw88), `rtw89_pci_get_avail_txbd_num()`:
/// descriptors the host may still fill, one held back (`wp, rp < len`).
#[inline]
#[must_use]
pub const fn avail_desc(wp: u16, rp: u16, len: u16) -> u16 {
    if rp > wp {
        rp - wp - 1
    } else {
        len - (wp - rp) - 1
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

    /// `rtw_pci_reset_buf_desc()`, `rtw89_pci_reset_trx_rings()` for a TX
    /// ring: both indexes 0.
    #[inline]
    pub fn reset(&mut self) {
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

    /// [`avail_desc`]: descriptors the host may still fill, one held back.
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

    /// `rtw_pci_tx_write_data()`'s `if (++wp >= len) wp = 0`,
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

    /// `rtw_pci_tx_isr()`, `rtw89_pci_dma_recalc(tx = true)`: the device's
    /// index from `reg`; returns how many descriptors it consumed since the
    /// last look and remembers its index. `None` (nothing changed) if the
    /// index is outside the ring or beyond what the host published.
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

    /// `rtw89_pci_get_rx_skb_idx()`: the next buffer to look at (`wp`, or
    /// `wp + 1` on `eq_is_full` chips).
    #[inline]
    #[must_use]
    pub const fn rx_next(&self, eq_is_full: bool) -> u16 {
        if !eq_is_full {
            return self.wp;
        }
        let n = self.wp + 1;
        if n >= self.len { 0 } else { n }
    }

    /// The `n`th buffer after [`rx_next`](Self::rx_next) (`cur_rp` in
    /// rtw88's `rtw_pci_rx_napi()`).
    #[inline]
    #[must_use]
    pub const fn rx_slot(&self, n: u16, eq_is_full: bool) -> u16 {
        let s = self.rx_next(eq_is_full) as u32 + n as u32;
        (s % self.len as u32) as u16
    }

    /// `rtw_pci_get_hw_rx_ring_nr()`, `rtw89_pci_dma_recalc(tx = false)`:
    /// how many buffers the device filled past the host's index, remembering
    /// its index. `None` (nothing changed) if its index is outside the ring.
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

    /// `rtw89_pci_rxbd_increase()`, rtw88's `ring->r.wp = cur_rp`: the host
    /// is done with `n` more buffers (taken modulo the ring).
    #[inline]
    pub fn rx_advance(&mut self, n: u16) {
        let n = n % self.len;
        let w = self.wp + n;
        self.wp = if w < self.len { w } else { w - self.len };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Both drivers' Linux expressions, verbatim, as the model.
    fn rtw88_avail_desc(len: u32, wp: u32, rp: u32) -> u32 {
        if rp > wp {
            rp - wp - 1
        } else {
            len - wp + rp - 1
        }
    }
    fn rtw89_avail(len: u32, wp: u32, rp: u32) -> u32 {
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
                    let (l, w, p) = (u32::from(len), u32::from(r.wp()), u32::from(r.rp()));
                    prop_assert_eq!(u32::from(avail), rtw88_avail_desc(l, w, p));
                    prop_assert_eq!(u32::from(avail), rtw89_avail(l, w, p));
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
        fn rx_matches_linux(len in 2u16..300, eq: bool, steps in proptest::collection::vec(0u16..300, 0..64)) {
            let mut r = BdIndex::new(len).unwrap();
            r.reset_rx(eq);
            for k in steps {
                let fill = k % len;
                let cur = r.rx_slot(fill, eq);
                prop_assert_eq!(cur, (r.rx_next(eq) + fill) % len);
                let want = linux_recalc(u32::from(len), u32::from(r.wp()), 0, u32::from(cur), false, eq);
                let got = r.rx_recalc(u32::from(cur) << 16, eq).unwrap();
                prop_assert_eq!(u32::from(got), want % u32::from(len));
                prop_assert_eq!(got, fill);
                prop_assert_eq!(r.rp(), cur);
                r.rx_advance(got);
                prop_assert_eq!(r.rx_next(eq), cur);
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
        assert_eq!(avail_desc(0, 0, 128), 127);
        assert!(BdIndex::new(0x1000).is_none());
        assert!(BdIndex::new(1).is_none());
    }
}
