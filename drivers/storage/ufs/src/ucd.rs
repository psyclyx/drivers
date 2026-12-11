//! UTP Command Descriptors: the per-tag memory a request lives in
//! (UFSHCI §6.1.2; Linux `struct utp_transfer_cmd_desc`,
//! `ufshcd_memory_alloc()`, `ufshcd_host_memory_configure()`,
//! `ufshcd_init_lrb()`).
//!
//! One UCD per tag: the command UPIU (512-byte area), the response UPIU
//! (512-byte area), then the PRDT. A [`UcdPool`] is a caller-allocated
//! buffer of `slots` UCDs, 128-byte aligned, each [`ucd_size`] bytes. The
//! legacy transfer list and every MCQ hardware queue own one each.
//!
//! Linux gives the reserved device-management tag a dedicated UCD
//! (`devman_ucd`); here that is the one-entry pool inside a
//! [`DevCmdSlot`](crate::queue::DevCmdSlot). Linux's has a 4 KiB response
//! area for aggregated query reads; this driver does not issue aggregated
//! reads (a descriptor is at most 255 bytes, which fits the 512-byte area
//! after the 32-byte UPIU), so every UCD has the same shape.

use hw::{BusAddr, DmaBuffer, Segment};

use crate::error::{Invalid, IssueError};
use crate::wire::upiu::{
    GENERAL_UPIU_REQUEST_SIZE, HEADER_SIZE, Header, RESPONSE_UPIU_SIZE, RequestUpiu,
};
use crate::wire::utrd::{
    DataDirection, PRDT_ENTRY_SIZE, RequestHeader, UCD_ALIGN, UTRD_SIZE, UcdLayout, Utrd,
    prdt_entry,
};

/// `ALIGNED_UPIU_SIZE`.
pub const ALIGNED_UPIU_SIZE: usize = 512;
/// Bytes of the PRDT a UCD with `prdt_entries` entries needs, plus the
/// two UPIU areas, rounded up to the 128-byte alignment the next UCD
/// needs (`ufshcd_get_ucd_size()`; Linux uses `SG_ALL` = 128 entries).
#[inline]
#[must_use]
pub const fn ucd_size(prdt_entries: u16) -> usize {
    let raw = 2 * ALIGNED_UPIU_SIZE + prdt_entries as usize * PRDT_ENTRY_SIZE;
    raw.next_multiple_of(UCD_ALIGN as usize)
}

/// The largest data segment a request UPIU may carry after its 32 bytes
/// (a WRITE DESCRIPTOR payload).
pub const MAX_REQUEST_DATA: usize = ALIGNED_UPIU_SIZE - GENERAL_UPIU_REQUEST_SIZE;

/// Which UCD a bus address in an MCQ completion entry points at
/// (`ufshcd_mcq_get_tag()` for UFSHCI 4.0: `(addr - ucdl_dma_addr) /
/// ucd_size`). `None` if the address is outside the pool or not at a UCD
/// boundary.
#[inline]
#[must_use]
pub const fn index_of(addr: u64, base: u64, size: usize, slots: u32) -> Option<u32> {
    if addr < base || size == 0 {
        return None;
    }
    let off = addr - base;
    if !off.is_multiple_of(size as u64) {
        return None;
    }
    let i = off / size as u64;
    if i < slots as u64 {
        Some(i as u32)
    } else {
        None
    }
}

/// A pool of UCDs in one caller-provided buffer.
#[derive(Debug)]
pub struct UcdPool<D> {
    buf: D,
    size: usize,
    slots: u32,
    prdt_entries: u16,
    byte_gran: bool,
    s64: bool,
}

impl<D: DmaBuffer> UcdPool<D> {
    /// `slots` UCDs of `prdt_entries` PRDT entries over `buf`, which must
    /// be 128-byte aligned and `slots * ucd_size(prdt_entries)` long.
    /// `byte_gran` is `UFSHCD_QUIRK_PRDT_BYTE_GRAN`; `s64` is `CAP.64AS`.
    pub fn new(
        buf: D,
        slots: u32,
        prdt_entries: u16,
        byte_gran: bool,
        s64: bool,
    ) -> Result<Self, Invalid> {
        let size = ucd_size(prdt_entries);
        let need = size * slots as usize;
        if buf.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(UCD_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: UCD_ALIGN });
        }
        Ok(Self {
            buf,
            size,
            slots,
            prdt_entries,
            byte_gran,
            s64,
        })
    }

    /// Bytes per UCD.
    #[inline(always)]
    #[must_use]
    pub const fn ucd_size(&self) -> usize {
        self.size
    }
    /// UCDs in the pool.
    #[inline(always)]
    #[must_use]
    pub const fn slots(&self) -> u32 {
        self.slots
    }
    /// PRDT entries per UCD.
    #[inline(always)]
    #[must_use]
    pub const fn prdt_entries(&self) -> u16 {
        self.prdt_entries
    }
    /// Bus address of UCD `i`.
    #[inline(always)]
    #[must_use]
    pub fn addr(&self, i: u32) -> BusAddr {
        self.buf.bus_addr_at(i as usize * self.size)
    }
    /// The UCD index a completion entry's UCD base address names.
    #[inline]
    #[must_use]
    pub fn index_of(&self, addr: u64) -> Option<u32> {
        index_of(addr, self.buf.bus_addr().0, self.size, self.slots)
    }
    /// The buffer.
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// The buffer, mutably (models and tests).
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// The descriptor memory back.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Fill UCD `i`: the request UPIU, `data` after it (a WRITE
    /// DESCRIPTOR payload), a zeroed response UPIU header
    /// (`memset(lrbp->ucd_rsp_ptr, 0, sizeof(struct utp_upiu_rsp))`), and
    /// one PRDT entry per segment (`ufshcd_sgl_to_prdt()`). Everything is
    /// published with `sync_for_device`. Returns the PRDT entry count.
    #[inline]
    pub fn prepare(
        &mut self,
        i: u32,
        upiu: &RequestUpiu,
        data: &[u8],
        segments: &[Segment],
    ) -> Result<u16, IssueError> {
        if segments.len() > self.prdt_entries as usize {
            return Err(IssueError::TooManySegments);
        }
        if data.len() > MAX_REQUEST_DATA {
            return Err(IssueError::DataTooLong);
        }
        let base = i as usize * self.size;
        let layout = UcdLayout::LINUX;
        let mut off = base + layout.prdt_offset as usize;
        for seg in segments {
            let e = prdt_entry(seg.addr, seg.len, self.s64)?;
            self.buf.write_bytes(off, &e);
            off += PRDT_ENTRY_SIZE;
        }
        if !segments.is_empty() {
            let p = base + layout.prdt_offset as usize;
            self.buf.sync_for_device(p, off - p);
        }
        self.buf.write_bytes(base, upiu);
        if !data.is_empty() {
            self.buf.write_bytes(base + GENERAL_UPIU_REQUEST_SIZE, data);
        }
        self.buf
            .sync_for_device(base, GENERAL_UPIU_REQUEST_SIZE + data.len());
        let rsp = base + layout.response_offset as usize;
        self.buf.write_bytes(rsp, &[0u8; RESPONSE_UPIU_SIZE]);
        self.buf.sync_for_device(rsp, RESPONSE_UPIU_SIZE);
        Ok(segments.len() as u16)
    }

    /// The UTRD for UCD `i` (`ufshcd_prepare_req_desc_hdr()` +
    /// `ufshcd_host_memory_configure()` offsets).
    #[inline(always)]
    #[must_use]
    pub fn utrd(&self, i: u32, dir: DataDirection, interrupt: bool, prdt: u16) -> [u8; UTRD_SIZE] {
        Utrd::new(
            RequestHeader::for_issue(dir, interrupt),
            self.addr(i),
            UcdLayout::LINUX,
            prdt,
            self.byte_gran,
        )
        .encode()
    }

    /// The response UPIU header and residual transfer count of UCD `i`,
    /// after `sync_for_cpu`.
    #[inline]
    #[must_use]
    pub fn response(&self, i: u32) -> (Header, u32) {
        let off = i as usize * self.size + UcdLayout::LINUX.response_offset as usize;
        self.buf.sync_for_cpu(off, HEADER_SIZE + 4);
        let mut b = [0u8; HEADER_SIZE + 4];
        self.buf.read_bytes(off, &mut b);
        let mut h = [0u8; HEADER_SIZE];
        h.copy_from_slice(&b[..HEADER_SIZE]);
        (
            Header::decode(&h),
            u32::from_be_bytes([b[12], b[13], b[14], b[15]]),
        )
    }

    /// Copy `dst.len()` bytes of UCD `i`'s response area starting `off`
    /// bytes into the response UPIU (the sense data, a query response's
    /// descriptor).
    #[inline]
    pub fn read_response(&self, i: u32, off: usize, dst: &mut [u8]) {
        let base = i as usize * self.size + UcdLayout::LINUX.response_offset as usize + off;
        self.buf.sync_for_cpu(base, dst.len());
        self.buf.read_bytes(base, dst);
    }

    /// The LUN UCD `i`'s command UPIU was sent to (the task management
    /// path needs it: `lrbp->lun`).
    #[inline]
    #[must_use]
    pub fn lun(&self, i: u32) -> u8 {
        self.buf.read_u8(i as usize * self.size + 2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use std::vec;

    #[test]
    fn sizes() {
        assert_eq!(ucd_size(0), 1024);
        assert_eq!(ucd_size(1), 1152);
        assert_eq!(ucd_size(8), 1152);
        assert_eq!(ucd_size(128), 3072);
        assert_eq!(index_of(0x1000 + 2 * 1152, 0x1000, 1152, 4), Some(2));
        assert_eq!(index_of(0x1000 + 2 * 1152 + 3, 0x1000, 1152, 4), None);
        assert_eq!(index_of(0x1000 + 4 * 1152, 0x1000, 1152, 4), None);
        assert_eq!(index_of(0xfff, 0x1000, 1152, 4), None);
    }

    #[test]
    fn prepare_writes_upiu_prdt_and_clears_response() {
        let buf = HostDma::new(vec![0xAAu8; 2 * 1152], BusAddr(0x10_0000));
        let mut p = UcdPool::new(buf, 2, 8, false, true).unwrap();
        let upiu = crate::wire::upiu::nop_out(1);
        let segs = [
            Segment::new(BusAddr(0x2000), 512),
            Segment::new(BusAddr(0x4000), 4096),
        ];
        assert_eq!(p.prepare(1, &upiu, &[], &segs), Ok(2));
        let b = p.buffer().bytes();
        let base = 1152;
        assert_eq!(&b[base..base + 32], &upiu);
        assert_eq!(
            &b[base + 512..base + 512 + RESPONSE_UPIU_SIZE],
            &[0; RESPONSE_UPIU_SIZE]
        );
        assert_eq!(
            crate::wire::utrd::read_prdt_entry(b, base + 1024 + 16),
            (BusAddr(0x4000), 4096)
        );
        let u = Utrd::decode(&p.utrd(1, DataDirection::DeviceToHost, true, 2));
        assert_eq!(u.ucd_base, 0x10_0000 + 1152);
        assert_eq!(u.prd_table_length, 2);
        assert_eq!(p.index_of(0x10_0000 + 1152), Some(1));
        assert_eq!(
            p.prepare(0, &upiu, &[], &[Segment::new(BusAddr(1), 4); 9]),
            Err(IssueError::TooManySegments)
        );
        assert_eq!(
            p.prepare(0, &upiu, &[0; MAX_REQUEST_DATA + 1], &[]),
            Err(IssueError::DataTooLong)
        );
        assert!(UcdPool::new(HostDma::new(vec![0u8; 100], BusAddr(0)), 1, 0, false, true).is_err());
        assert_eq!(
            UcdPool::new(
                HostDma::new(vec![0u8; 1024], BusAddr(64)),
                1,
                0,
                false,
                true
            )
            .unwrap_err(),
            Invalid::BufferMisaligned { align: 128 }
        );
    }
}
