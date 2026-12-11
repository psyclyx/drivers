//! virtio-balloon on-the-wire structures
//! (`include/uapi/linux/virtio_balloon.h`): the configuration space, page
//! frame arrays, memory statistics. Pure codecs over bytes.
//!
//! "Legacy balloon config space is LE, unlike all other devices"
//! (`virtio_cread_le` throughout `virtio_balloon.c`), which is what every
//! codec here does anyway.

use pure_hw::ByteSource;

use crate::error::Invalid;

/// `VIRTIO_BALLOON_F_MUST_TELL_HOST`: deflate before reusing a page.
pub const F_MUST_TELL_HOST: u32 = 0;
/// `VIRTIO_BALLOON_F_STATS_VQ`.
pub const F_STATS_VQ: u32 = 1;
/// `VIRTIO_BALLOON_F_DEFLATE_ON_OOM`.
pub const F_DEFLATE_ON_OOM: u32 = 2;
/// `VIRTIO_BALLOON_F_FREE_PAGE_HINT`.
pub const F_FREE_PAGE_HINT: u32 = 3;
/// `VIRTIO_BALLOON_F_PAGE_POISON`.
pub const F_PAGE_POISON: u32 = 4;
/// `VIRTIO_BALLOON_F_REPORTING`.
pub const F_REPORTING: u32 = 5;
/// `VIRTIO_BALLOON_PFN_SHIFT`: a balloon page is 4 KiB whatever the guest
/// page size.
pub const PFN_SHIFT: u32 = 12;
/// `VIRTIO_BALLOON_ARRAY_PFNS_MAX`: PFNs per inflate/deflate request.
pub const ARRAY_PFNS_MAX: usize = 256;
/// `VIRTIO_BALLOON_CMD_ID_STOP`.
pub const CMD_ID_STOP: u32 = 0;
/// `VIRTIO_BALLOON_CMD_ID_DONE`.
pub const CMD_ID_DONE: u32 = 1;
/// `sizeof(struct virtio_balloon_stat)` (packed: 2 + 8).
pub const STAT_LEN: usize = 10;
/// `VIRTIO_BALLOON_S_NR`: statistics tags defined.
pub const S_NR: u16 = 16;
/// `VIRTIO_BALLOON_S_SWAP_IN`.
pub const S_SWAP_IN: u16 = 0;
/// `VIRTIO_BALLOON_S_SWAP_OUT`.
pub const S_SWAP_OUT: u16 = 1;
/// `VIRTIO_BALLOON_S_MAJFLT`.
pub const S_MAJFLT: u16 = 2;
/// `VIRTIO_BALLOON_S_MINFLT`.
pub const S_MINFLT: u16 = 3;
/// `VIRTIO_BALLOON_S_MEMFREE`.
pub const S_MEMFREE: u16 = 4;
/// `VIRTIO_BALLOON_S_MEMTOT`.
pub const S_MEMTOT: u16 = 5;
/// `VIRTIO_BALLOON_S_AVAIL`.
pub const S_AVAIL: u16 = 6;
/// `VIRTIO_BALLOON_S_CACHES`.
pub const S_CACHES: u16 = 7;
/// `VIRTIO_BALLOON_S_HTLB_PGALLOC`.
pub const S_HTLB_PGALLOC: u16 = 8;
/// `VIRTIO_BALLOON_S_HTLB_PGFAIL`.
pub const S_HTLB_PGFAIL: u16 = 9;
/// `VIRTIO_BALLOON_S_OOM_KILL`.
pub const S_OOM_KILL: u16 = 10;
/// `VIRTIO_BALLOON_S_ALLOC_STALL`.
pub const S_ALLOC_STALL: u16 = 11;
/// `VIRTIO_BALLOON_S_ASYNC_SCAN`.
pub const S_ASYNC_SCAN: u16 = 12;
/// `VIRTIO_BALLOON_S_DIRECT_SCAN`.
pub const S_DIRECT_SCAN: u16 = 13;
/// `VIRTIO_BALLOON_S_ASYNC_RECLAIM`.
pub const S_ASYNC_RECLAIM: u16 = 14;
/// `VIRTIO_BALLOON_S_DIRECT_RECLAIM`.
pub const S_DIRECT_RECLAIM: u16 = 15;

/// `struct virtio_balloon_config` field offsets.
pub mod config {
    /// `num_pages` (u32, ro): pages the host wants in the balloon.
    pub const NUM_PAGES: usize = 0;
    /// `actual` (u32, rw): pages the guest has put in.
    pub const ACTUAL: usize = 4;
    /// `free_page_hint_cmd_id` (u32, ro).
    pub const FREE_PAGE_HINT_CMD_ID: usize = 8;
    /// `poison_val` (u32, rw).
    pub const POISON_VAL: usize = 12;
    /// Bytes.
    pub const LEN: usize = 16;
}

/// `struct virtio_balloon_stat`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Stat {
    /// `VIRTIO_BALLOON_S_*`.
    pub tag: u16,
    /// The value (bytes for the memory sizes, counts otherwise).
    pub val: u64,
}

impl Stat {
    /// A statistic.
    #[must_use]
    pub const fn new(tag: u16, val: u64) -> Self {
        Self { tag, val }
    }
    /// Encode little-endian, packed.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; STAT_LEN] {
        let mut b = [0u8; STAT_LEN];
        b[0..2].copy_from_slice(&self.tag.to_le_bytes());
        b[2..10].copy_from_slice(&self.val.to_le_bytes());
        b
    }
    /// Decode from 10 bytes at `off`.
    #[inline]
    #[must_use]
    pub fn decode_at<B: ByteSource + ?Sized>(b: &B, off: usize) -> Self {
        Self {
            tag: b.u16_at(off),
            val: b.u64_at(off + 2),
        }
    }
}

/// Encode `stats` back to back into `out`; returns the bytes written.
pub fn encode_stats(stats: &[Stat], out: &mut [u8]) -> Result<usize, Invalid> {
    let need = stats.len() * STAT_LEN;
    if out.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: out.len(),
        });
    }
    for (i, s) in stats.iter().enumerate() {
        out[i * STAT_LEN..(i + 1) * STAT_LEN].copy_from_slice(&s.encode());
    }
    Ok(need)
}

/// Encode a PFN array (`vb->pfns[]`, `__virtio32` each) into `out`; returns
/// the bytes written. More than `ARRAY_PFNS_MAX` is `Invalid::Length`
/// ("We can only do one array worth at a time").
pub fn encode_pfns(pfns: &[u32], out: &mut [u8]) -> Result<usize, Invalid> {
    if pfns.len() > ARRAY_PFNS_MAX {
        return Err(Invalid::Length(pfns.len() as u32));
    }
    if pfns.is_empty() {
        return Err(Invalid::EmptyChain);
    }
    let need = pfns.len() * 4;
    if out.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: out.len(),
        });
    }
    for (i, p) in pfns.iter().enumerate() {
        out[i * 4..(i + 1) * 4].copy_from_slice(&p.to_le_bytes());
    }
    Ok(need)
}

/// The `i`th PFN of an encoded array.
#[inline]
#[must_use]
pub fn pfn_at<B: ByteSource + ?Sized>(b: &B, i: usize) -> u32 {
    b.u32_at(i * 4)
}

/// `VIRTIO_BALLOON_PAGES_PER_PAGE` for a guest page of `2^page_shift`
/// bytes (`page_shift >= 12`).
#[inline]
#[must_use]
pub const fn pages_per_page(page_shift: u32) -> u32 {
    1 << (page_shift - PFN_SHIFT)
}

/// `page_to_balloon_pfn()`: the first balloon PFN of the guest page at
/// `addr` (a `2^page_shift`-aligned bus address).
#[inline]
#[must_use]
pub const fn balloon_pfn(addr: u64, page_shift: u32) -> u32 {
    ((addr >> page_shift) as u32).wrapping_mul(pages_per_page(page_shift))
}

/// `set_page_pfns()`: write the `pages_per_page` consecutive balloon PFNs
/// of the guest page at `addr` into `out`; returns how many. `out` must
/// have room.
pub fn set_page_pfns(addr: u64, page_shift: u32, out: &mut [u32]) -> Result<usize, Invalid> {
    let n = pages_per_page(page_shift) as usize;
    if out.len() < n {
        return Err(Invalid::BufferTooSmall {
            need: n,
            have: out.len(),
        });
    }
    let first = balloon_pfn(addr, page_shift);
    for (i, p) in out[..n].iter_mut().enumerate() {
        *p = first.wrapping_add(i as u32);
    }
    Ok(n)
}

/// `towards_target()`: how many balloon pages to add (positive) or remove
/// (negative) to reach the host's `num_pages`, which is first rounded up to
/// a whole guest page ("to avoid inflating and deflating balloon
/// endlessly").
#[inline]
#[must_use]
pub const fn towards_target(num_pages: u32, actual: u32, page_shift: u32) -> i64 {
    let per = pages_per_page(page_shift) as u64;
    let target = (num_pages as u64).div_ceil(per) * per;
    target.cast_signed() - actual as i64
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn layouts_and_arithmetic() {
        assert_eq!(STAT_LEN, 10);
        assert_eq!(config::POISON_VAL, 12);
        let s = Stat::new(S_MEMTOT, 1 << 30);
        assert_eq!(&s.encode()[..2], &[5, 0]);
        assert_eq!(Stat::decode_at(&s.encode(), 0), s);
        assert_eq!(pages_per_page(12), 1);
        assert_eq!(pages_per_page(16), 16);
        assert_eq!(balloon_pfn(0x4000_0000, 12), 0x4_0000);
        assert_eq!(balloon_pfn(0x4001_0000, 16), 0x4_0010);
        let mut out = [0u32; 16];
        assert_eq!(set_page_pfns(0x4001_0000, 16, &mut out), Ok(16));
        assert_eq!(out[0], 0x4_0010);
        assert_eq!(out[15], 0x4_001f);
        assert!(set_page_pfns(0, 16, &mut out[..4]).is_err());
        assert_eq!(towards_target(100, 0, 12), 100);
        assert_eq!(towards_target(100, 120, 12), -20);
        assert_eq!(towards_target(17, 0, 16), 32, "rounded up to a guest page");
        assert_eq!(towards_target(0, 0, 16), 0);
        let mut b = [0u8; 16];
        assert_eq!(encode_pfns(&[1, 2, 3], &mut b), Ok(12));
        assert_eq!(pfn_at(&b, 2), 3);
        assert_eq!(encode_pfns(&[], &mut b), Err(Invalid::EmptyChain));
        assert!(encode_pfns(&[0; 257], &mut [0u8; 2048]).is_err());
        assert!(encode_pfns(&[1; 5], &mut b).is_err());
        let mut sb = [0u8; 20];
        assert_eq!(encode_stats(&[s, s], &mut sb), Ok(20));
        assert!(encode_stats(&[s; 3], &mut sb).is_err());
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn codecs_and_target(tag: u16, val: u64, pfns in prop::collection::vec(any::<u32>(), 1..=256), num: u32, actual: u32, shift in 12u32..=20) {
            let s = Stat::new(tag, val);
            prop_assert_eq!(Stat::decode_at(&s.encode(), 0), s);
            let mut out = vec![0u8; pfns.len() * 4];
            prop_assert_eq!(encode_pfns(&pfns, &mut out), Ok(pfns.len() * 4));
            for (i, p) in pfns.iter().enumerate() {
                prop_assert_eq!(pfn_at(&out[..], i), *p);
            }
            let per = i64::from(pages_per_page(shift));
            let t = towards_target(num, actual, shift);
            let target = t + i64::from(actual);
            prop_assert!(target >= i64::from(num));
            prop_assert!((target - i64::from(num)) < per);
            prop_assert_eq!(target % per, 0);
        }
    }
}
