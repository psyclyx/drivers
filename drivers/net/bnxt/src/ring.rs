//! Ring memory and the device-written rings (`bnxt.c` `bnxt_alloc_ring()`,
//! `__bnxt_poll_work()`, `bnxt_poll_p5()`; `bnxt.h` `TX_CMP_VALID()`,
//! `PTU_PTE_*`).
//!
//! Every ring lives in one caller buffer, 4 KiB aligned. A ring that fits
//! one 4 KiB page is handed to the firmware by its address; a longer one
//! by a page table this driver writes right after the ring (Linux
//! allocates the table separately; the firmware needs only its address).
//!
//! [`CmplRing`] is the consumer side of a ring of 16-byte entries the
//! device writes (completion rings and notification queues): a raw
//! consumer index whose wrap parity is the valid bit's expected sense
//! ([`is_valid`]).

use hw::{Barrier, BusAddr, DmaBuffer, Fence};

use crate::error::Invalid;
use crate::wire::cmpl::{ENTRY, V_BYTE, is_valid};

/// `BNXT_PAGE_SIZE` (4 KiB pages).
pub const PAGE: usize = 4096;
/// `BNXT_PAGE_SHIFT`.
pub const PAGE_SHIFT: u8 = 12;
/// `PTU_PTE_VALID`.
pub const PTE_VALID: u64 = 0x1;
/// `PTU_PTE_LAST`.
pub const PTE_LAST: u64 = 0x2;
/// `PTU_PTE_NEXT_TO_LAST`.
pub const PTE_NEXT_TO_LAST: u64 = 0x4;
/// Largest ring this driver lays out: 2^15 entries of 16 bytes (Linux
/// caps rings at 128 pages).
pub const MAX_LOG_ENTRIES: u8 = 15;

/// Pages a ring of `bytes` occupies.
#[inline]
#[must_use]
pub const fn pages(bytes: usize) -> usize {
    bytes.div_ceil(PAGE)
}

/// Bytes a buffer needs for a ring of `bytes`: the ring, and a page table
/// after it when it spans more than one page.
#[inline]
#[must_use]
pub const fn mem_bytes(bytes: usize) -> usize {
    let n = pages(bytes);
    if n > 1 { n * PAGE + n * 8 } else { bytes }
}

/// Page table entry `i` of `n` for the page at `addr` (`bnxt_alloc_ring()`):
/// on P5 and later rings are `BNXT_RMEM_RING_PTE_FLAG` rings, whose
/// entries are valid and mark the last two pages.
#[inline]
#[must_use]
pub const fn pte(addr: u64, i: usize, n: usize, p5: bool) -> u64 {
    if !p5 {
        return addr;
    }
    let mut bits = PTE_VALID;
    if n >= 2 && i == n - 2 {
        bits |= PTE_NEXT_TO_LAST;
    } else if i + 1 == n {
        bits |= PTE_LAST;
    }
    addr | bits
}

/// How RING_ALLOC names a ring's memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingMem {
    /// `page_tbl_addr`.
    pub addr: u64,
    /// `page_size` (log2; sent with a table).
    pub page_size: u8,
    /// `page_tbl_depth`.
    pub depth: u8,
}

/// Check a ring buffer and, for a multi-page ring, write its page table
/// (with `sync_for_device`). Returns what RING_ALLOC takes.
pub fn layout<D: DmaBuffer>(buf: &mut D, bytes: usize, p5: bool) -> RingMem {
    let n = pages(bytes);
    if n <= 1 {
        return RingMem {
            addr: buf.bus_addr().0,
            page_size: 0,
            depth: 0,
        };
    }
    let tbl = n * PAGE;
    for i in 0..n {
        let e = pte(buf.bus_addr_at(i * PAGE).0, i, n, p5);
        buf.write_u64_le(tbl + 8 * i, e);
    }
    buf.sync_for_device(tbl, 8 * n);
    RingMem {
        addr: buf.bus_addr_at(tbl).0,
        page_size: PAGE_SHIFT,
        depth: 1,
    }
}

/// Validate a ring buffer: size for `bytes`, 4 KiB aligned.
pub fn check<D: DmaBuffer>(buf: &D, bytes: usize) -> Result<(), Invalid> {
    let need = mem_bytes(bytes);
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(PAGE as u64) {
        return Err(Invalid::BufferMisaligned { align: PAGE as u64 });
    }
    Ok(())
}

/// Validate a ring size.
pub const fn check_log(log: u8, min: u8) -> Result<(), Invalid> {
    if log < min || log > MAX_LOG_ENTRIES {
        Err(Invalid::RingSize {
            log,
            max: MAX_LOG_ENTRIES,
        })
    } else {
        Ok(())
    }
}

/// The consumer side of a device-written ring of 16-byte entries.
#[derive(Debug)]
pub struct CmplRing<D> {
    buf: D,
    log: u8,
    raw: u32,
}

impl<D: DmaBuffer> CmplRing<D> {
    /// Bytes a ring of `1 << log` entries needs ([`mem_bytes`]).
    #[must_use]
    pub const fn bytes(log: u8) -> usize {
        mem_bytes(ENTRY << log)
    }

    /// A ring of `1 << log` entries over `buf` (4 KiB aligned), zeroed:
    /// nothing is valid on the first pass.
    pub fn new(mut buf: D, log: u8) -> Result<Self, Invalid> {
        check_log(log, 1)?;
        check(&buf, ENTRY << log)?;
        let len = ENTRY << log;
        buf.zero(0, len);
        buf.sync_for_device(0, len);
        Ok(Self { buf, log, raw: 0 })
    }

    /// A ring over memory that already holds a live ring at raw consumer
    /// index `raw` (a ring moving between contexts). Touches no memory.
    pub fn from_parts(buf: D, log: u8, raw: u32) -> Result<Self, Invalid> {
        check_log(log, 1)?;
        check(&buf, ENTRY << log)?;
        Ok(Self { buf, log, raw })
    }

    /// Zero the entries and the index (the ring was freed on the device).
    pub fn reset(&mut self) {
        let len = ENTRY << self.log;
        self.buf.zero(0, len);
        self.buf.sync_for_device(0, len);
        self.raw = 0;
    }

    /// `log2` of the entry count.
    #[must_use]
    pub const fn log_size(&self) -> u8 {
        self.log
    }
    /// Entries.
    #[must_use]
    pub const fn size(&self) -> u32 {
        1 << self.log
    }
    /// The raw consumer index (what the doorbell carries).
    #[must_use]
    pub const fn raw(&self) -> u32 {
        self.raw
    }
    /// Bus address of entry 0.
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Lay the ring out for RING_ALLOC (writing a page table if it needs one).
    pub fn mem(&mut self, p5: bool) -> RingMem {
        layout(&mut self.buf, ENTRY << self.log, p5)
    }

    #[inline(always)]
    fn off(&self, raw: u32) -> usize {
        ((raw & (self.size() - 1)) as usize) * ENTRY
    }

    /// Is the entry `ahead` entries past the consumer index new? Reads
    /// only its valid byte (after `sync_for_cpu`).
    #[inline]
    pub fn valid(&self, ahead: u32) -> bool {
        let raw = self.raw.wrapping_add(ahead);
        let off = self.off(raw) + V_BYTE;
        self.buf.sync_for_cpu(off, 1);
        is_valid(self.buf.read_u8(off) & 1 != 0, raw, self.size())
    }

    /// The entry `ahead` past the consumer index, read whole. Call after
    /// [`valid`](Self::valid) said yes and a [`Fence::DmaRead`].
    #[inline]
    pub fn read(&self, ahead: u32) -> [u8; ENTRY] {
        let off = self.off(self.raw.wrapping_add(ahead));
        self.buf.sync_for_cpu(off, ENTRY);
        let mut e = [0u8; ENTRY];
        self.buf.read_bytes(off, &mut e);
        e
    }

    /// The next entry if the device wrote it: valid check, then
    /// [`Fence::DmaRead`] ("The valid test of the entry must be done
    /// first before reading any further"), then the entry. Consumes it.
    #[inline]
    pub fn next<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<[u8; ENTRY]> {
        if !self.valid(0) {
            return None;
        }
        b.fence(Fence::DmaRead);
        let e = self.read(0);
        self.raw = self.raw.wrapping_add(1);
        Some(e)
    }

    /// Consume `n` entries already read.
    #[inline]
    pub fn advance(&mut self, n: u32) {
        self.raw = self.raw.wrapping_add(n);
    }

    /// Give back the buffer.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// The memory, for whatever stands in for the device (a benchmark).
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::cmpl::{TxCmpl, v_for};
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::vec;

    #[test]
    fn one_page_needs_no_table_and_more_do() {
        assert_eq!(mem_bytes(4096), 4096);
        assert_eq!(mem_bytes(8192), 8192 + 16);
        let mut b = HostDma::new(vec![0u8; mem_bytes(3 * 4096)], BusAddr(0x10_0000));
        let m = layout(&mut b, 3 * 4096, true);
        assert_eq!((m.addr, m.page_size, m.depth), (0x10_3000, 12, 1));
        assert_eq!(b.read_u64_le(0x3000), 0x10_0000 | PTE_VALID);
        assert_eq!(
            b.read_u64_le(0x3008),
            0x10_1000 | PTE_VALID | PTE_NEXT_TO_LAST
        );
        assert_eq!(b.read_u64_le(0x3010), 0x10_2000 | PTE_VALID | PTE_LAST);
        let mut b = HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000));
        assert_eq!(layout(&mut b, 4096, false).depth, 0);
    }

    #[test]
    fn entries_are_consumed_by_valid_bit_across_wraps() {
        let mut r = CmplRing::new(HostDma::new(vec![0xffu8; 4096], BusAddr(0x8000)), 2).unwrap();
        let hal = NopHal::new();
        assert!(r.next(&hal).is_none());
        for n in 0..11u32 {
            let e = TxCmpl {
                kind: 0,
                opaque: n,
                error: false,
                errors: 0,
                sq_cons_idx: 0,
            }
            .encode(v_for(n, 4));
            r.buffer_mut().write_bytes(((n & 3) as usize) * 16, &e);
            let got = r.next(&hal).map(|e| TxCmpl::decode(&e).opaque);
            assert_eq!(got, Some(n));
            assert!(r.next(&hal).is_none());
        }
        assert_eq!(r.raw(), 11);
    }

    #[test]
    fn rings_are_checked() {
        assert!(CmplRing::new(HostDma::new(vec![0u8; 4096], BusAddr(0x8800)), 2).is_err());
        assert!(CmplRing::new(HostDma::new(vec![0u8; 16], BusAddr(0x8000)), 2).is_err());
        assert!(CmplRing::new(HostDma::new(vec![0u8; 4096], BusAddr(0x8000)), 0).is_err());
    }
}
