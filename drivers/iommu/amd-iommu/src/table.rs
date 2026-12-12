//! The device table: one 256-bit entry per requester id in one
//! caller-provided buffer (Linux `alloc_dev_table()`,
//! `iommu_set_device_table()`, `init_device_table_dma()`,
//! `set_dev_entry_from_acpi_range()`, `iommu.c` `update_dte256()`,
//! `set_dte_entry()`, `clear_dte_entry()`).
//!
//! Every change returns the [`Flush`] it owes (`INVALIDATE_DEVTAB_ENTRY`,
//! and the old domain's pages when a translated device leaves it), which
//! the caller applies through the command buffer. Until then the IOMMU
//! may keep using its cached copy of the entry.

use hw::{Barrier, BusAddr, DmaBuffer, Fence};

use crate::error::{Invalid, Result};
use crate::regs::DevTableBase;
use crate::wire::dte::{DTE_SIZE, Dte, table_bytes};
use crate::wire::inv::Flush;
use crate::wire::ivrs::Covered;

/// The device table of one PCI segment.
#[derive(Debug)]
pub struct DeviceTable<D> {
    buf: D,
    bytes: usize,
    last_devid: u16,
}

impl<D: DmaBuffer> DeviceTable<D> {
    /// A table for requester ids `0..=last_devid` (Linux sizes it from
    /// IVRS, [`Ivrs::last_devid`](crate::wire::ivrs::Ivrs::last_devid), or
    /// to every id with [`Quirks::FORCE_MAX_DEV_TABLE`](crate::quirks::Quirks)):
    /// `buf` must be 4 KiB aligned and hold
    /// [`table_bytes`]`(last_devid,
    /// force_max)`. Every entry is cleared (`V` = 0: untranslated); see
    /// [`block_all`](Self::block_all) for Linux's default.
    pub fn new(mut buf: D, last_devid: u16, force_max: bool) -> Result<Self> {
        let bytes = table_bytes(last_devid, force_max);
        if !buf.bus_addr().is_aligned(4096) {
            return Err(Invalid::BufferMisaligned { align: 4096 }.into());
        }
        if buf.len() < bytes {
            return Err(Invalid::BufferTooSmall {
                need: bytes,
                have: buf.len(),
            }
            .into());
        }
        buf.zero(0, bytes);
        buf.sync_for_device(0, bytes);
        let last_devid = if force_max { 0xffff } else { last_devid };
        Ok(Self {
            buf,
            bytes,
            last_devid,
        })
    }

    /// The `MMIO_DEV_TABLE_OFFSET` value (`iommu_set_device_table()`: the
    /// base, and the size in 4 KiB pages minus one).
    #[must_use]
    pub fn base_register(&self) -> DevTableBase {
        DevTableBase(self.buf.bus_addr().0 & !0xfff)
            .with(DevTableBase::SIZE, (self.bytes as u64 >> 12) - 1)
    }
    /// Bus address of entry 0.
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// The highest requester id the table holds.
    #[must_use]
    pub const fn last_devid(&self) -> u16 {
        self.last_devid
    }
    /// Bytes in use.
    #[must_use]
    pub const fn len_bytes(&self) -> usize {
        self.bytes
    }
    /// Give the buffer back. The IOMMU must no longer use it (disabled, or
    /// another table programmed).
    pub fn into_buffer(self) -> D {
        self.buf
    }

    fn offset(&self, devid: u16) -> Result<usize> {
        if devid > self.last_devid {
            return Err(Invalid::DeviceId {
                devid,
                last: self.last_devid,
            }
            .into());
        }
        Ok(usize::from(devid) * DTE_SIZE)
    }

    /// `devid`'s entry.
    pub fn entry(&self, devid: u16) -> Result<Dte> {
        let off = self.offset(devid)?;
        self.buf.sync_for_cpu(off, DTE_SIZE);
        let mut q = [0u64; 4];
        for (i, v) in q.iter_mut().enumerate() {
            *v = self.buf.read_u64_le(off + i * 8);
        }
        Ok(Dte(q))
    }

    fn write_half(&mut self, off: usize, half: usize, q: [u64; 2]) {
        let at = off + half * 16;
        self.buf.write_u64_le(at, q[0]);
        self.buf.write_u64_le(at + 8, q[1]);
        self.buf.sync_for_device(at, 16);
    }

    /// Write `dte` for `devid`, carrying over the entry's interrupt
    /// remapping and IVHD bits ([`Dte::carry_into`]), in Linux
    /// `update_dte256()`'s order: the half holding `V` last when setting
    /// it, first when clearing it, a [`Fence::DmaWrite`] between (the
    /// IOMMU reads the entry in one 256-bit access, the CPU writes it in
    /// halves). Returns what the change owes: the entry's invalidation,
    /// and the old domain's pages if the device was translated in a
    /// nonzero domain (Linux `set_dte_entry()`).
    pub fn set<B: Barrier + ?Sized>(&mut self, b: &B, devid: u16, dte: Dte) -> Result<Flush> {
        let off = self.offset(devid)?;
        let old = self.entry(devid)?;
        let new = old.carry_into(dte);
        if new.upper_first(old) {
            self.write_half(off, 1, new.upper());
            b.fence(Fence::DmaWrite);
            self.write_half(off, 0, new.lower());
        } else {
            self.write_half(off, 0, new.lower());
            b.fence(Fence::DmaWrite);
            self.write_half(off, 1, new.upper());
        }
        let old_domid = old.domain_id();
        Ok(Flush {
            dte: Some(devid),
            old_domain: (old.is_valid() && old.translation_valid() && old_domid != 0)
                .then_some(old_domid),
            pages: None,
        })
    }

    /// Translate `devid` through the `mode`-level table at `root` in
    /// domain `domid` (Linux `set_dte_v1()`).
    pub fn attach<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        devid: u16,
        domid: u16,
        mode: u8,
        root: BusAddr,
    ) -> Result<Flush> {
        self.set(b, devid, Dte::translated(domid, mode, root.0))
    }

    /// Let `devid`'s DMA through untranslated in domain `domid` (Linux's
    /// identity domain, `set_dte_passthrough()`).
    pub fn pass_through<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        devid: u16,
        domid: u16,
    ) -> Result<Flush> {
        self.set(b, devid, Dte::pass_through(domid))
    }

    /// Block `devid`'s DMA (Linux's blocking domain, `clear_dte_entry()`).
    pub fn detach<B: Barrier + ?Sized>(&mut self, b: &B, devid: u16) -> Result<Flush> {
        self.set(b, devid, Dte::blocked())
    }

    /// Linux `init_device_table_dma()`: `V` and `TV` with no permission
    /// for every id, so a device nobody attached cannot DMA once the IOMMU
    /// is on. Call before [`Controller::enable`](crate::ctrl::Controller::enable)
    /// (which invalidates every entry); afterwards each changed entry
    /// would need its flush.
    pub fn block_all<B: Barrier + ?Sized>(&mut self, b: &B) {
        for devid in 0..=self.last_devid {
            let off = usize::from(devid) * DTE_SIZE;
            self.buf.sync_for_cpu(off, 8);
            let q0 = self.buf.read_u64_le(off);
            self.buf.write_u64_le(off, q0 | Dte::no_dma().0[0]);
        }
        self.buf
            .sync_for_device(0, (usize::from(self.last_devid) + 1) * DTE_SIZE);
        b.fence(Fence::DmaWrite);
    }

    /// Linux `set_dev_entry_from_acpi_range()`: OR an IVHD range's DTE
    /// setting flags into its entries (interrupt pass-through, system
    /// management, erratum 63). Ids beyond the table are skipped. Like
    /// [`block_all`](Self::block_all), meant for before enabling.
    pub fn apply_acpi<B: Barrier + ?Sized>(&mut self, b: &B, range: &Covered) {
        if range.flags == 0 {
            return;
        }
        let last = range.last.min(self.last_devid);
        if range.first > last {
            return;
        }
        for devid in range.first..=last {
            let off = usize::from(devid) * DTE_SIZE;
            let mut q = [0u64; 4];
            self.buf.sync_for_cpu(off, DTE_SIZE);
            for (i, v) in q.iter_mut().enumerate() {
                *v = self.buf.read_u64_le(off + i * 8);
            }
            let d = Dte(q).with_acpi_flags(range.flags);
            for (i, v) in d.0.iter().enumerate() {
                self.buf.write_u64_le(off + i * 8, *v);
            }
            self.buf.sync_for_device(off, DTE_SIZE);
        }
        b.fence(Fence::DmaWrite);
    }
}
