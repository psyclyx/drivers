//! The memory the firmware asks the host for (`QMI_WLFW_REQUEST_MEM_IND_V01`)
//! and the answer (`QMI_WLANFW_RESPOND_MEM_REQ_V01`): Linux's
//! `ath11k_qmi_alloc_target_mem_chunk()` / `ath12k_qmi_alloc_target_mem_chunk()`
//! over a pool the caller owns.
//!
//! The caller hands [`FwMem`] `N` DMA buffers (Linux would call
//! `dma_alloc_coherent()` once per segment); [`place`] carves each segment
//! the firmware asks for out of the first buffer with room, aligned as
//! the family wants (a page for ath11k; 64 KiB for ath12k, which keeps the
//! firmware's TLB small). A segment no buffer can hold is Linux's failed
//! allocation, with Linux's fallback: when the request is one of the few
//! big blocks the firmware asks for first (ath11k: at most
//! `ATH11K_QMI_FW_MEM_REQ_SEGMENT_CNT` segments; ath12k: a segment above
//! the chip's `qmi_max_chunk_size`), the host answers with no segments
//! ("delayed"), the firmware refuses that answer with error 0, and asks
//! again in small chunks. Otherwise the boot fails.
//!
//! The buffers must be zeroed when handed over (Linux's allocator hands
//! zeroed memory; ath12k's MLO chunk is zeroed here as Linux does) and
//! must stay untouched by the host until the firmware is powered down:
//! the firmware owns their contents from the answer on. The placement is
//! a pure function of the request and the pool, so the same request after
//! a restart gets the same addresses (Linux's chunk reuse).

use hw::{Barrier, DmaBuffer};

use crate::error::{Invalid, Result};
use crate::quirks::{Chip, Family};
use crate::wire::qmi::{MAX_NUM_MEM_SEG, MemGrant, MemRequest, MemSeg, mem_type};

/// `ATH11K_QMI_FW_MEM_REQ_SEGMENT_CNT`.
pub const FW_MEM_REQ_SEGMENT_CNT: usize = 5;
/// ath12k's chunk alignment (`SZ_64K`).
pub const ATH12K_ALIGN: u64 = 64 * 1024;
/// ath11k's (the allocator's page).
pub const ATH11K_ALIGN: u64 = 4096;

/// How a family places firmware memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rules {
    /// The family (which types are provided; the fallback rule).
    pub family: Family,
    /// Alignment of every segment's bus address (a power of two).
    pub align: u64,
    /// ath12k `qmi_max_chunk_size`.
    pub max_chunk: u32,
}

impl Rules {
    /// The rules for `chip`.
    #[must_use]
    pub const fn for_chip(chip: &Chip) -> Self {
        Self {
            family: chip.family,
            align: match chip.family {
                Family::Ath11k => ATH11K_ALIGN,
                // cnss2 takes the allocator's page alignment; 64 KiB is
                // stricter and serves the same firmware.
                Family::Ath12k | Family::Cnss => ATH12K_ALIGN,
            },
            max_chunk: chip.boot.qmi_max_chunk_size,
        }
    }

    /// Does the host provide memory for a segment of type `ty`? ath11k
    /// allocates every segment; ath12k the types it supports, and answers
    /// address zero for the rest ("FW will handle this without crashing").
    #[must_use]
    pub const fn provides(&self, ty: u32) -> bool {
        match self.family {
            // cnss_pci_alloc_fw_mem() too allocates every segment.
            Family::Ath11k | Family::Cnss => true,
            Family::Ath12k => matches!(
                ty,
                mem_type::HOST_DDR
                    | mem_type::M3_DUMP
                    | mem_type::PAGEABLE
                    | mem_type::CALDB
                    | mem_type::LPASS_SHARED
                    | mem_type::MLO_GLOBAL
            ),
        }
    }
}

/// The outcome of [`place`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Placement {
    /// Every segment has its grant.
    Placed,
    /// Answer with no segments and wait for a smaller request.
    Delayed,
}

/// A segment no buffer could hold and no fallback applies to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoRoom {
    /// Its index in the request.
    pub seg: usize,
    /// Its size.
    pub size: u32,
    /// The largest free (aligned) run left in any buffer.
    pub largest: u64,
}

const fn align_up(x: u64, a: u64) -> Option<u64> {
    match x.checked_add(a - 1) {
        Some(v) => Some(v & !(a - 1)),
        None => None,
    }
}

/// Place `segs` in the buffers `bufs` (`(bus address, length)` each),
/// first fit in buffer order, writing one grant per segment to `out`
/// (`out.len() >= segs.len()`, `used.len() == bufs.len()`; `used` is
/// scratch). Pure.
pub fn place(
    segs: &[MemSeg],
    bufs: &[(u64, u64)],
    rules: &Rules,
    used: &mut [u64],
    out: &mut [MemGrant],
) -> core::result::Result<Placement, NoRoom> {
    used.fill(0);
    for (i, s) in segs.iter().enumerate() {
        if !rules.provides(s.ty) {
            out[i] = MemGrant {
                addr: 0,
                size: s.size,
                ty: s.ty,
            };
            continue;
        }
        let size = u64::from(s.size);
        let mut got = None;
        let mut largest = 0u64;
        for (b, &(base, len)) in bufs.iter().enumerate() {
            let free_from = base.saturating_add(used[b]);
            let end = base.saturating_add(len);
            let Some(at) = align_up(free_from, rules.align) else {
                continue;
            };
            let room = end.saturating_sub(at);
            largest = largest.max(room);
            if at <= end && size <= room {
                got = Some((b, at));
                break;
            }
        }
        let Some((b, at)) = got else {
            let delayed = match rules.family {
                // ath11k_qmi_alloc_target_mem_chunk(): "will try later
                // with small size".
                Family::Ath11k => segs.len() <= FW_MEM_REQ_SEGMENT_CNT,
                // ath12k_qmi_alloc_chunk(): `chunk->size > qmi_max_chunk_size`.
                Family::Ath12k => s.size > rules.max_chunk,
                // cnss_pci_alloc_fw_mem(): -ENOMEM.
                Family::Cnss => false,
            };
            if delayed {
                return Ok(Placement::Delayed);
            }
            return Err(NoRoom {
                seg: i,
                size: s.size,
                largest,
            });
        };
        used[b] = at - bufs[b].0 + size;
        out[i] = MemGrant {
            addr: at,
            size: s.size,
            ty: s.ty,
        };
    }
    Ok(Placement::Placed)
}

/// The caller's firmware-memory pool and the current answer.
#[derive(Debug)]
pub struct FwMem<D, const N: usize> {
    bufs: [D; N],
    aux_uc: Option<(D, usize)>,
    grants: [MemGrant; MAX_NUM_MEM_SEG],
    n: usize,
}

impl<D: DmaBuffer, const N: usize> FwMem<D, N> {
    /// A pool over `bufs` (zeroed, each DMA-contiguous).
    pub fn new(bufs: [D; N]) -> Self {
        Self {
            bufs,
            aux_uc: None,
            grants: [MemGrant::default(); MAX_NUM_MEM_SEG],
            n: 0,
        }
    }

    /// The auxiliary microcode image: `len` bytes the caller wrote at the
    /// start of `buf` (`aux_ucode.bin` on QCC2072, the `AUX` file beside
    /// Peach's firmware). The firmware reads it from there, so like the
    /// pool it stays until power-down.
    #[must_use]
    pub fn with_aux_uc(mut self, buf: D, len: usize) -> Self {
        self.aux_uc = Some((buf, len));
        self
    }

    /// The auxiliary microcode image, if the caller gave one.
    pub fn aux_uc(&self) -> Option<(&D, usize)> {
        self.aux_uc.as_ref().map(|(d, n)| (d, *n))
    }

    /// What the last answer granted (empty when it was "delayed").
    pub fn grants(&self) -> &[MemGrant] {
        &self.grants[..self.n]
    }

    /// The buffers.
    pub fn buffers(&self) -> &[D; N] {
        &self.bufs
    }

    /// Answer `req`: place every segment, zero ath12k's MLO chunk, hand
    /// the granted ranges to the device (`sync_for_device`, a write
    /// fence). `Delayed` leaves no grants.
    pub fn assign<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        req: &MemRequest,
        rules: &Rules,
    ) -> Result<Placement> {
        let mut ranges = [(0u64, 0u64); N];
        for (r, d) in ranges.iter_mut().zip(&self.bufs) {
            *r = (d.bus_addr().0, d.len() as u64);
        }
        let mut used = [0u64; N];
        self.n = 0;
        let p = place(req.segs(), &ranges, rules, &mut used, &mut self.grants).map_err(|e| {
            Invalid::BufferTooSmall {
                need: e.size as usize,
                have: e.largest as usize,
            }
        })?;
        if p == Placement::Delayed {
            return Ok(p);
        }
        self.n = req.segs().len();
        for g in &self.grants[..self.n] {
            if g.addr == 0 {
                continue;
            }
            let Some((d, off)) = self.bufs.iter_mut().find_map(|d| {
                let base = d.bus_addr().0;
                (g.addr >= base && g.addr - base < d.len() as u64)
                    .then(|| (d, (g.addr - base) as usize))
            }) else {
                continue;
            };
            if g.ty == mem_type::MLO_GLOBAL {
                // ath12k_qmi_alloc_target_mem_chunk(): memset(.., 0, size).
                let zero = [0u8; 256];
                let mut at = 0;
                while at < g.size as usize {
                    let n = zero.len().min(g.size as usize - at);
                    d.write_bytes(off + at, &zero[..n]);
                    at += n;
                }
            }
            d.sync_for_device(off, g.size as usize);
        }
        b.fence(hw::Fence::DmaWrite);
        Ok(Placement::Placed)
    }

    /// Give the buffers back.
    pub fn into_buffers(self) -> [D; N] {
        self.bufs
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    const A11: Rules = Rules {
        family: Family::Ath11k,
        align: ATH11K_ALIGN,
        max_chunk: 0,
    };
    const A12: Rules = Rules {
        family: Family::Ath12k,
        align: ATH12K_ALIGN,
        max_chunk: 512 * 1024,
    };

    fn seg(size: u32, ty: u32) -> MemSeg {
        MemSeg { size, ty }
    }

    #[test]
    fn qca6390_big_block_is_delayed_then_chunks_fit() {
        // The first request: one ~4 MiB block (and a few small ones).
        let first = [seg(0x40_0000, 1), seg(0x2000, 3), seg(0x1000, 4)];
        let bufs = [(0x10_0000, 0x10_0000), (0x40_0000, 0x10_0000)];
        let mut used = [0; 2];
        let mut out = [MemGrant::default(); 52];
        assert_eq!(
            place(&first, &bufs, &A11, &mut used, &mut out),
            Ok(Placement::Delayed)
        );
        // The retry: many 256 KiB chunks.
        let chunks: Vec<_> = (0..6).map(|_| seg(0x4_0000, 1)).collect();
        assert_eq!(
            place(&chunks, &bufs, &A11, &mut used, &mut out),
            Ok(Placement::Placed)
        );
        assert_eq!(out[0].addr, 0x10_0000);
        assert_eq!(out[4].addr, 0x40_0000);
        // Too many to delay: the boot fails.
        let too: Vec<_> = (0..9).map(|_| seg(0x4_0000, 1)).collect();
        assert!(place(&too, &bufs, &A11, &mut used, &mut out).is_err());
    }

    #[test]
    fn ath12k_aligns_and_skips_unsupported_types() {
        let req = [
            seg(0x1000, mem_type::HOST_DDR),
            seg(0x1000, mem_type::BDF),
            seg(0x1000, mem_type::M3_DUMP),
        ];
        let bufs = [(0x10_1000, 0x40_0000)];
        let mut used = [0];
        let mut out = [MemGrant::default(); 3];
        assert_eq!(
            place(&req, &bufs, &A12, &mut used, &mut out),
            Ok(Placement::Placed)
        );
        assert_eq!(out[0].addr, 0x11_0000);
        assert_eq!(
            out[1],
            MemGrant {
                addr: 0,
                size: 0x1000,
                ty: mem_type::BDF
            }
        );
        assert_eq!(out[2].addr, 0x12_0000);
        // A segment above qmi_max_chunk_size that does not fit: delayed.
        let big = [seg(0x80_0000, mem_type::HOST_DDR)];
        assert_eq!(
            place(&big, &bufs, &A12, &mut used, &mut out),
            Ok(Placement::Delayed)
        );
        // A small one that does not fit: an error.
        let small = [seg(0x3f_0000, 1), seg(0x2_0000, 1)];
        assert!(place(&small, &bufs, &A12, &mut used, &mut out).is_err());
    }

    proptest! {
        #[test]
        fn grants_are_disjoint_aligned_and_inside(
            sizes in proptest::collection::vec((1u32..0x3_0000, 0u32..12), 0..20),
            bufs in proptest::collection::vec((0u64..0x100, 1u64..0x10_0000), 1..4),
            ath12k: bool,
        ) {
            let rules = if ath12k { A12 } else { A11 };
            let segs: Vec<_> = sizes.iter().map(|&(s, t)| seg(s, t)).collect();
            // Disjoint buffers, each starting on some page.
            let mut at = 0x1000_0000u64;
            let bufs: Vec<_> = bufs.iter().map(|&(gap, len)| { let b = at + gap * 0x1000; at = b + len + 0x1000; (b, len) }).collect();
            let mut used = vec![0; bufs.len()];
            let mut out = vec![MemGrant::default(); segs.len()];
            if let Ok(Placement::Placed) = place(&segs, &bufs, &rules, &mut used, &mut out) {
                let mut taken: Vec<(u64, u64)> = Vec::new();
                for (g, s) in out.iter().zip(&segs) {
                    prop_assert_eq!((g.size, g.ty), (s.size, s.ty));
                    if !rules.provides(s.ty) { prop_assert_eq!(g.addr, 0); continue; }
                    prop_assert_eq!(g.addr % rules.align, 0);
                    let end = g.addr + u64::from(g.size);
                    prop_assert!(bufs.iter().any(|&(b, l)| g.addr >= b && end <= b + l));
                    for &(a, e) in &taken { prop_assert!(end <= a || g.addr >= e); }
                    taken.push((g.addr, end));
                }
            }
        }
    }
}
