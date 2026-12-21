//! Transfer Descriptor arithmetic: splitting a buffer into TRBs and the TD
//! Size field (spec 4.11.2.4; Linux `xhci_td_remainder()`, `count_trbs()`).

/// A TRB's buffer must not cross a 64 KiB boundary (spec 4.11.7.1; Linux
/// `TRB_MAX_BUFF_SIZE`).
pub const TRB_MAX_BUFF_SIZE: u32 = 1 << 16;
/// Largest TRB Transfer Length (17 bits; Linux `TRB_LEN`).
pub const TRB_MAX_LEN: u32 = (1 << 17) - 1;
/// Largest TD Size value (5 bits).
pub const TD_SIZE_MAX: u32 = 31;

/// Bytes from `addr` to the next 64 KiB boundary (Linux
/// `TRB_BUFF_LEN_UP_TO_BOUNDARY`). Always in `1..=65536`.
#[inline]
#[must_use]
pub const fn len_to_boundary(addr: u64) -> u32 {
    TRB_MAX_BUFF_SIZE - (addr as u32 & (TRB_MAX_BUFF_SIZE - 1))
}

/// Check the last payload byte without forming an unrepresentable
/// end-exclusive address. Zero-length packets have no data stage.
#[must_use]
pub const fn payload_fits(addr: u64, len: u32, ac64: bool) -> bool {
    if len == 0 {
        return true;
    }
    let Some(last) = addr.checked_add((len - 1) as u64) else {
        return false;
    };
    ac64 || last <= u32::MAX as u64
}

/// Number of TRBs a buffer of `len` bytes at `addr` needs when no TRB may
/// cross a 64 KiB boundary; at least one, so a zero-length transfer still
/// gets a TRB (Linux `count_trbs()`). Saturates at `u32::MAX` for
/// lengths larger than any request representable by the transfer API.
#[inline]
#[must_use]
pub const fn count_trbs(addr: u64, len: u64) -> u32 {
    let size = TRB_MAX_BUFF_SIZE as u64;
    let n = len / size + (len % size + addr % size).div_ceil(size);
    if n == 0 {
        1
    } else if n > u32::MAX as u64 {
        u32::MAX
    } else {
        n as u32
    }
}

/// The TD Size field for one TRB of a TD (spec 4.11.2.4; Linux
/// `xhci_td_remainder()`).
///
/// * xHCI 1.0 and later: the number of max-packet-size packets remaining
///   in the TD *after* this TRB, `ceil(total / maxp) - floor((transferred +
///   trb_len) / maxp)`, capped at 31. The last TRB of a TD carries 0, and
///   so does a TRB whose buffer is the whole TD.
/// * xHCI 0.95/0.96: the remaining bytes including this TRB shifted right
///   by 10, capped at 31.
/// * MediaTek 0.96 hosts (`XHCI_MTK_HOST`) use the 1.0 rule but count this
///   TRB as not yet transferred.
///
/// `transferred` is the number of bytes in TRBs queued before this one;
/// `more_trbs` says whether more TRBs of this TD follow. `max_packet` of 0
/// is treated as 1 to keep the function total.
#[inline]
#[must_use]
pub fn td_size(
    hci_version: u16,
    mtk: bool,
    transferred: u32,
    trb_len: u32,
    total: u32,
    max_packet: u16,
    more_trbs: bool,
) -> u8 {
    if hci_version < 0x100 && !mtk {
        return (total.saturating_sub(transferred) >> 10).min(TD_SIZE_MAX) as u8;
    }
    if !more_trbs || (transferred == 0 && trb_len == 0) || trb_len == total {
        return 0;
    }
    let trb_len = if mtk && hci_version < 0x100 {
        0
    } else {
        trb_len
    };
    let maxp = u32::from(max_packet).max(1);
    let total_packets = total.div_ceil(maxp);
    let done = transferred.saturating_add(trb_len) / maxp;
    total_packets.saturating_sub(done).min(TD_SIZE_MAX) as u8
}

/// Packets in an isochronous TD of `len` bytes: `ceil(len / max_packet)`,
/// at least one (Linux `xhci_queue_isoc_tx`: `total_pkt_count`).
/// `max_packet` of 0 is treated as 1 to keep the function total.
#[inline]
#[must_use]
pub const fn isoch_packets(len: u32, max_packet: u16) -> u32 {
    let maxp = if max_packet == 0 {
        1
    } else {
        max_packet as u32
    };
    let n = len.div_ceil(maxp);
    if n == 0 { 1 } else { n }
}

/// The Transfer Burst Count and Transfer Last Burst Packet Count of an
/// Isoch TRB for a TD of `packets` packets (spec 4.11.2.3; Linux
/// `xhci_get_burst_count()` and `xhci_get_last_burst_packet_count()`).
///
/// Hosts before 1.0 take 0 for both. At SuperSpeed the TD moves in bursts
/// of `max_burst + 1` packets: TBC is the number of bursts less one and
/// TLBPC the packets in the last burst less one. Below SuperSpeed TBC is 0
/// and TLBPC is the packet count less one. Both are clamped to their field
/// widths (2 and 4 bits).
#[inline]
#[must_use]
pub const fn isoch_burst(
    hci_version: u16,
    superspeed: bool,
    max_burst: u8,
    packets: u32,
) -> (u8, u8) {
    if hci_version < 0x100 {
        return (0, 0);
    }
    if superspeed {
        let per = max_burst as u32 + 1;
        let tbc = packets.div_ceil(per).saturating_sub(1);
        let residue = packets % per;
        let tlbpc = if residue == 0 {
            max_burst as u32
        } else {
            residue - 1
        };
        (
            if tbc > 3 { 3 } else { tbc as u8 },
            if tlbpc > 15 { 15 } else { tlbpc as u8 },
        )
    } else {
        let tlbpc = packets.saturating_sub(1);
        (0, if tlbpc > 15 { 15 } else { tlbpc as u8 })
    }
}

/// Split a buffer into `(address, length)` pieces that do not cross a 64 KiB
/// boundary and do not exceed `max_len`. A zero-length buffer yields one
/// zero-length piece (a zero-length packet still needs a TRB).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chunks {
    addr: u64,
    remaining: u32,
    max_len: u32,
    first: bool,
}

impl Chunks {
    /// Pieces of `len` bytes at `addr`, each at most `max_len` bytes
    /// (`max_len` is clamped to `1..=TRB_MAX_LEN`). For an invalid
    /// wrapping range, yield only its representable prefix. Transfer
    /// queues reject that range before touching the ring.
    #[inline]
    #[must_use]
    pub const fn new(addr: u64, len: u32, max_len: u32) -> Self {
        let max_len = if max_len == 0 {
            1
        } else if max_len > TRB_MAX_LEN {
            TRB_MAX_LEN
        } else {
            max_len
        };
        Self {
            addr,
            remaining: if payload_fits(addr, len, true) {
                len
            } else {
                (u64::MAX - addr + 1) as u32
            },
            max_len,
            first: true,
        }
    }

    /// Bytes not yet yielded.
    #[inline]
    #[must_use]
    pub const fn remaining(&self) -> u32 {
        self.remaining
    }
}

impl Iterator for Chunks {
    type Item = (u64, u32);

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        if self.remaining == 0 && !self.first {
            return None;
        }
        self.first = false;
        let n = len_to_boundary(self.addr)
            .min(self.remaining)
            .min(self.max_len);
        let item = (self.addr, n);
        self.remaining -= n;
        if self.remaining != 0 {
            self.addr += u64::from(n);
        }
        Some(item)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// The specification's definition, written directly.
    fn td_size_model(total: u32, done_after: u32, maxp: u32, last: bool) -> u32 {
        if last {
            return 0;
        }
        let packets = total.div_ceil(maxp);
        packets.saturating_sub(done_after / maxp).min(31)
    }

    #[test]
    fn final_byte_and_impossible_counts() {
        assert_eq!(Chunks::new(u64::MAX, 1, 1).next(), Some((u64::MAX, 1)));
        assert_eq!(Chunks::new(u64::MAX, 2, 1).count(), 1);
        assert_eq!(count_trbs(u64::MAX, u64::MAX), u32::MAX);
    }

    proptest! {
        #[test]
        fn wide_payload_geometry(addr:u64,len:u64,ac64:bool) {
            let n=(u128::from(len)+u128::from(addr&65535)).div_ceil(65536).clamp(1,u128::from(u32::MAX));
            prop_assert_eq!(u128::from(count_trbs(addr,len)),n);
            let size=len as u32;
            let end=u128::from(addr)+u128::from(size);
            prop_assert_eq!(payload_fits(addr,size,ac64),size==0|| end <= (1u128<<if ac64{64}else{32}));
        }
        #[test]
        fn td_size_matches_spec_model(
            total in 0u32..(1 << 20),
            transferred in 0u32..(1 << 20),
            trb_len in 0u32..(1 << 17),
            maxp in 1u16..=1024,
            more: bool,
        ) {
            prop_assume!(transferred + trb_len <= total);
            let got = u32::from(td_size(0x100, false, transferred, trb_len, total, maxp, more));
            let last = !more || trb_len == total || (transferred == 0 && trb_len == 0);
            let want = td_size_model(total, transferred + trb_len, u32::from(maxp), last);
            prop_assert_eq!(got, want);
            prop_assert!(got <= 31);
        }

        #[test]
        fn td_size_096_is_remaining_bytes_shifted(total in 0u32..(1 << 20), transferred in 0u32..(1 << 20), trb_len in 0u32..(1<<17), maxp in 1u16..=1024, more: bool) {
            let got = u32::from(td_size(0x96, false, transferred, trb_len, total, maxp, more));
            prop_assert_eq!(got, (total.saturating_sub(transferred) >> 10).min(31));
        }

        #[test]
        fn chunks_cover_buffer_without_crossing_boundaries(addr: u64, len in 0u32..(1 << 20), max_len in 1u32..=TRB_MAX_LEN) {
            let mut expect = addr;
            let mut sum = 0u64;
            let mut n = 0u32;
            for (a, l) in Chunks::new(addr, len, max_len) {
                prop_assert_eq!(a, expect);
                prop_assert!(l <= max_len);
                // Never crosses a 64 KiB boundary.
                prop_assert!(l == 0 || (a >> 16) == ((a + u64::from(l) - 1) >> 16));
                expect += u64::from(l);
                sum += u64::from(l);
                n += 1;
            }
            prop_assert_eq!(sum, u64::from(len));
            prop_assert!(n >= 1);
            if max_len == TRB_MAX_LEN {
                prop_assert_eq!(n, count_trbs(addr, u64::from(len)));
            }
        }

        #[test]
        fn len_to_boundary_in_range(addr: u64) {
            let l = len_to_boundary(addr);
            prop_assert!((1..=TRB_MAX_BUFF_SIZE).contains(&l));
            prop_assert_eq!((addr + u64::from(l)) & 0xffff, 0);
        }

        /// The bursts TBC/TLBPC describe add back up to the TD's packets
        /// (spec 4.11.2.3), whenever the fields are wide enough to say it.
        #[test]
        fn isoch_burst_reassembles_the_packet_count(
            len in 0u32..(1 << 17),
            maxp in 1u16..=1024,
            max_burst in 0u8..16,
            ss: bool,
        ) {
            let packets = isoch_packets(len, maxp);
            prop_assert!(packets >= 1);
            prop_assert!(packets * u32::from(maxp) >= len);
            let (tbc, tlbpc) = isoch_burst(0x100, ss, max_burst, packets);
            prop_assert!(tbc <= 3 && tlbpc <= 15);
            let per = if ss { u32::from(max_burst) + 1 } else { packets.max(1) };
            let model = u32::from(tbc) * per + u32::from(tlbpc) + 1;
            if (ss && packets.div_ceil(per) <= 4) || (!ss && packets <= 16) {
                prop_assert_eq!(model, packets);
            }
            prop_assert_eq!(isoch_burst(0x96, ss, max_burst, packets), (0, 0));
        }
    }

    #[test]
    fn isoch_burst_examples() {
        // xhci_get_burst_count / _last_burst_packet_count by hand.
        // SS, bMaxBurst 3 (bursts of 4), 10 packets: 3 bursts, last has 2.
        assert_eq!(isoch_burst(0x100, true, 3, 10), (2, 1));
        // SS, 8 packets in bursts of 4: 2 bursts, last full.
        assert_eq!(isoch_burst(0x100, true, 3, 8), (1, 3));
        // HS: TBC 0, TLBPC = packets - 1.
        assert_eq!(isoch_burst(0x100, false, 0, 3), (0, 2));
        assert_eq!(isoch_packets(0, 192), 1);
        assert_eq!(isoch_packets(193, 192), 2);
    }

    #[test]
    fn td_size_examples() {
        // 3 TRBs of 1024 bytes, maxp 512, total 3072: 6 packets.
        assert_eq!(td_size(0x100, false, 0, 1024, 3072, 512, true), 4);
        assert_eq!(td_size(0x100, false, 1024, 1024, 3072, 512, true), 2);
        assert_eq!(td_size(0x100, false, 2048, 1024, 3072, 512, false), 0);
        // One TRB holding the whole TD.
        assert_eq!(td_size(0x100, false, 0, 3072, 3072, 512, true), 0);
        // Zero-length packet.
        assert_eq!(td_size(0x100, false, 0, 0, 0, 512, true), 0);
        // Capped at 31.
        assert_eq!(td_size(0x100, false, 0, 8, 1 << 20, 8, true), 31);
        // 0.96: bytes remaining >> 10.
        assert_eq!(td_size(0x96, false, 0, 1024, 3072, 512, true), 3);
        assert_eq!(count_trbs(0, 0), 1);
        assert_eq!(count_trbs(0, 65536), 1);
        assert_eq!(count_trbs(1, 65536), 2);
        assert_eq!(count_trbs(0xff00, 0x200), 2);
    }
}
