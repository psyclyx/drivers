//! Adaptive interrupt moderation for the MSI-X families (Linux
//! `igb_update_itr()`, `igb_set_itr()`, `igb_update_ring_itr()`,
//! `igb_write_itr()`; `igc_update_itr()`, `igc_set_itr()`,
//! `igc_update_ring_itr()`, `igc_write_itr()`: line for line the same
//! algorithm).
//!
//! `itr_val` is an interval in the `EITR` encoding (bits 14:2, 0.25 µs
//! units shifted by two: 4 µs per step of 16). Below a "moderated" speed
//! (igb: under gigabit; igc: 10/100) the rate is fixed at 4000/s; the
//! caller says which with `moderated`.

/// `IGB_START_ITR` / `IGC_START_ITR`: ~6000 interrupts/s.
pub const START_ITR: u32 = 648;
/// `IGB_4K_ITR` / `IGC_4K_ITR`.
pub const ITR_4K: u32 = 980;
/// `IGB_20K_ITR` / `IGC_20K_ITR`.
pub const ITR_20K: u32 = 196;
/// `IGB_70K_ITR` / `IGC_70K_ITR`.
pub const ITR_70K: u32 = 56;
/// `IGC_QVECTOR_MASK` (igb `0x7FFC`): the interval bits of `EITR`.
pub const EITR_INTERVAL_MASK: u32 = 0x7FFC;
/// `E1000_EITR_CNT_IGNR` / `IGC_EITR_CNT_IGNR`: do not reset the counter
/// on a write.
pub const EITR_CNT_IGNR: u32 = 0x8000_0000;

/// `enum latency_range`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum LatencyRange {
    /// `lowest_latency`: 70k ints/s.
    #[default]
    Lowest,
    /// `low_latency`: 20k.
    Low,
    /// `bulk_latency`: 4k.
    Bulk,
}

/// `*_update_itr()`: the next latency range from one interval's
/// `packets` and `bytes` on a ring container.
#[inline]
#[must_use]
pub const fn update_itr(current: LatencyRange, packets: u32, bytes: u32) -> LatencyRange {
    if packets == 0 {
        return current;
    }
    let per = bytes / packets;
    match current {
        LatencyRange::Lowest => {
            if per > 8000 {
                LatencyRange::Bulk
            } else if packets < 5 && bytes > 512 {
                LatencyRange::Low
            } else {
                current
            }
        }
        LatencyRange::Low => {
            if bytes > 10000 {
                if per > 8000 || packets < 10 || per > 1200 {
                    LatencyRange::Bulk
                } else if packets > 35 {
                    LatencyRange::Lowest
                } else {
                    current
                }
            } else if per > 2000 {
                LatencyRange::Bulk
            } else if packets <= 2 && bytes < 512 {
                LatencyRange::Lowest
            } else {
                current
            }
        }
        LatencyRange::Bulk => {
            if bytes > 25000 {
                if packets > 35 {
                    LatencyRange::Low
                } else {
                    current
                }
            } else if bytes < 1500 {
                LatencyRange::Low
            } else {
                current
            }
        }
    }
}

/// `*_set_itr()`: the new `itr_val` for a vector from its Rx and Tx
/// ranges, biased toward bulk when the rate rises. `conservative` is
/// `*_itr_setting == 3` for the container that decides; `moderated` is
/// false at the speeds that get a fixed 4000/s.
#[inline]
#[must_use]
pub const fn set_itr(
    itr_val: u32,
    rx: LatencyRange,
    tx: LatencyRange,
    moderated: bool,
    conservative: bool,
) -> u32 {
    let new_itr = if moderated {
        let mut current = if (rx as u8) > (tx as u8) { rx } else { tx };
        if matches!(current, LatencyRange::Lowest) && conservative {
            current = LatencyRange::Low;
        }
        match current {
            LatencyRange::Lowest => ITR_70K,
            LatencyRange::Low => ITR_20K,
            LatencyRange::Bulk => ITR_4K,
        }
    } else {
        ITR_4K
    };
    if new_itr == itr_val {
        return itr_val;
    }
    // "this attempts to bias the interrupt rate towards Bulk by adding
    // intermediate steps when interrupt rate is increasing"
    if new_itr > itr_val {
        let step = (new_itr * itr_val) / (new_itr + (itr_val >> 2));
        if step > new_itr { step } else { new_itr }
    } else {
        new_itr
    }
}

/// `*_update_ring_itr()`: the dynamic ITR for a vector in queue-pair mode
/// from the average wire size over the interval. `None` means no work was
/// done (keep the value).
#[inline]
#[must_use]
pub const fn update_ring_itr(
    moderated: bool,
    rx_packets: u32,
    rx_bytes: u32,
    tx_packets: u32,
    tx_bytes: u32,
    conservative: bool,
) -> Option<u32> {
    if !moderated {
        return Some(ITR_4K);
    }
    let mut avg = match rx_bytes.checked_div(rx_packets) {
        Some(a) => a,
        None => 0,
    };
    if let Some(t) = tx_bytes.checked_div(tx_packets)
        && t > avg
    {
        avg = t;
    }
    if avg == 0 {
        return None;
    }
    // "Add 24 bytes to size to account for CRC, preamble, and gap"
    avg = avg.saturating_add(24);
    // "Don't starve jumbo frames"
    if avg > 3000 {
        avg = 3000;
    }
    // "Give a little boost to mid-size frames"
    let mut new_val = if avg > 300 && avg < 1200 {
        avg / 3
    } else {
        avg / 2
    };
    if new_val < ITR_20K && conservative {
        new_val = ITR_20K;
    }
    Some(new_val)
}

/// The interval bits `*_write_itr()` programs: `itr_val & 0x7FFC`, and a
/// zero interval becomes 4 (`IGC_ITR_VAL_MASK`, igb's literal). The caller
/// adds [`EITR_CNT_IGNR`] or the 82575's mirrored high half.
#[inline]
#[must_use]
pub const fn eitr_interval(itr_val: u32) -> u32 {
    let v = itr_val & EITR_INTERVAL_MASK;
    if v == 0 { 0x4 } else { v }
}

/// `*_sw_init()`'s ITR setting to the initial `itr_val`: 1 and 3 are
/// dynamic (start at [`START_ITR`]); other values are a fixed interval in
/// the `EITR` encoding.
#[inline]
#[must_use]
pub const fn initial_itr(itr_setting: u32) -> u32 {
    match itr_setting {
        1 | 3 => START_ITR,
        0 => 0,
        n => n & EITR_INTERVAL_MASK,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_worked_examples() {
        assert_eq!(
            update_itr(LatencyRange::Lowest, 1, 9000),
            LatencyRange::Bulk
        );
        assert_eq!(update_itr(LatencyRange::Lowest, 3, 600), LatencyRange::Low);
        assert_eq!(
            update_itr(LatencyRange::Low, 40, 20000),
            LatencyRange::Lowest
        );
        assert_eq!(update_itr(LatencyRange::Low, 5, 20000), LatencyRange::Bulk);
        assert_eq!(update_itr(LatencyRange::Low, 2, 100), LatencyRange::Lowest);
        assert_eq!(update_itr(LatencyRange::Bulk, 40, 30000), LatencyRange::Low);
        assert_eq!(update_itr(LatencyRange::Bulk, 1, 100), LatencyRange::Low);
        assert_eq!(update_itr(LatencyRange::Bulk, 0, 0), LatencyRange::Bulk);
        let (lo, lw, bu) = (LatencyRange::Lowest, LatencyRange::Low, LatencyRange::Bulk);
        assert_eq!(set_itr(START_ITR, bu, lw, false, true), ITR_4K);
        assert_eq!(set_itr(START_ITR, lo, lo, true, true), ITR_20K);
        assert_eq!(set_itr(ITR_4K, lo, lo, true, false), ITR_70K);
        assert_eq!(set_itr(ITR_20K, bu, bu, true, false), ITR_4K);
        assert_eq!(update_ring_itr(true, 0, 0, 0, 0, false), None);
        assert_eq!(update_ring_itr(false, 0, 0, 0, 0, false), Some(ITR_4K));
        assert_eq!(
            update_ring_itr(true, 10, 15000, 0, 0, false),
            Some(1524 / 2)
        );
        assert_eq!(update_ring_itr(true, 10, 6000, 0, 0, false), Some(624 / 3));
        assert_eq!(update_ring_itr(true, 10, 640, 0, 0, true), Some(ITR_20K));
        assert_eq!(update_ring_itr(true, 1, 9000, 0, 0, false), Some(1500));
        assert_eq!(eitr_interval(0), 4);
        assert_eq!(eitr_interval(0x288), 0x288);
        assert_eq!(initial_itr(3), START_ITR);
        assert_eq!(initial_itr(100), 100);
        assert_eq!(initial_itr(0), 0);
    }

    fn range() -> impl Strategy<Value = LatencyRange> {
        prop_oneof![
            Just(LatencyRange::Lowest),
            Just(LatencyRange::Low),
            Just(LatencyRange::Bulk)
        ]
    }

    proptest! {
        #[test]
        fn set_itr_lands_on_a_rate(cur in 0u32..=0x7FFC, rx in range(), tx in range(), m: bool, c: bool) {
            let v = set_itr(cur, rx, tx, m, c);
            prop_assert!(v == cur || v == ITR_4K || v == ITR_20K || v == ITR_70K);
        }

        #[test]
        fn ring_itr_is_bounded(m: bool, rp: u32, rb: u32, tp: u32, tb: u32, c: bool) {
            if let Some(v) = update_ring_itr(m, rp, rb, tp, tb, c) {
                prop_assert!(v <= 1500);
                if c && m { prop_assert!(v >= ITR_20K); }
            }
        }
    }
}
