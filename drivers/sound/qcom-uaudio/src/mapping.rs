//! DSP IOVA layout and shared memory validation.
//! linux: sound/usb/usb_audio_qmi_svc.c prepare_qmi_response,
//! uaudio_iommu_map and uaudio_iommu_unmap.
//!
//! The first page holds the secondary event ring, shared across
//! streams. Each slot has two ring pages and up to 24 payload pages.
//! Only a live lease's requested ranges are mapped.
use crate::{
    Descriptors, Request, Result, Speed,
    error::{MEMORY, WINDOW, wire},
};
use hw::{BusAddr, Segment};

/// Linux's MAX_XFER_BUFF_LEN in pages.
pub const MAX_PAGES: u32 = 24;
const STRIDE: u32 = 2 + MAX_PAGES;

/// Exclusive 32-bit DSP IOVA aperture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Start address of the secondary event ring.
    pub base: u32,
    /// Host page and ring segment size.
    pub page: u32,
    /// Stream identifier in the upper half of firmware virtual addresses.
    pub sid: u32,
}

impl Window {
    fn check(self) -> Result<()> {
        if !(4096..=65_536).contains(&self.page)
            || !self.page.is_power_of_two()
            || self.base == 0
            || !self.base.is_multiple_of(self.page)
        {
            return Err(WINDOW);
        }
        Ok(())
    }
    /// Exclusive end of the complete reservation, including every
    /// slot. Reject wrap and a DSP address above the 32-bit aperture.
    pub fn end(self, slots: usize) -> Result<u64> {
        self.check()?;
        let slots = u64::try_from(slots).map_err(|_| WINDOW)?;
        let bytes = slots
            .checked_mul(u64::from(STRIDE) * u64::from(self.page))
            .ok_or(WINDOW)?;
        let end = (u64::from(self.base) + u64::from(self.page))
            .checked_add(bytes)
            .ok_or(WINDOW)?;
        BusAddr(u64::from(self.base))
            .with_tag32(self.sid, end - u64::from(self.base))
            .ok_or(WINDOW)?;
        Ok(end)
    }
    /// Round up to pages, with the v01 minimum of one page and
    /// maximum of 24 pages. Clamp before rounding to avoid wrap.
    pub fn buffer_bytes(self, requested: u32) -> Result<u32> {
        self.check()?;
        let bytes = requested.clamp(self.page, self.page * MAX_PAGES);
        Ok(bytes.next_multiple_of(self.page))
    }
    /// Request a mapping plan for a live stream. The host supplies
    /// contiguous DMA and physical ranges dedicated to the peer.
    pub fn plan(self, index: usize, request: Request, r: &Resources) -> Result<Plan> {
        let end = self.end(index.checked_add(1).ok_or(WINDOW)?)?;
        let start = (end - u64::from(STRIDE) * u64::from(self.page)) as u32;
        r.descriptors.check(request, r.speed)?;
        if r.slot == 0 || r.feedback.is_some() != r.descriptors.feedback.is_some() {
            return Err(MEMORY);
        }
        let plan = Plan {
            event: Mapping::new(self.base, r.event, self.page, self.page)?,
            data: Mapping::new(start, r.data, self.page, self.page)?,
            feedback: r
                .feedback
                .map(|b| Mapping::new(start + self.page, b, self.page, self.page))
                .transpose()?,
            transfer: Mapping::new(
                start + 2 * self.page,
                r.transfer,
                self.buffer_bytes(request.buffer_bytes)?,
                self.page,
            )?,
        };
        for k in 0..plan.count() {
            let entry = plan.get(k);
            if entry.aliases(plan.event) || (0..k).any(|n| entry.aliases(plan.get(n))) {
                return Err(MEMORY);
            }
        }
        Ok(plan)
    }
}

/// One physically contiguous dedicated DMA extent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Backing {
    /// Segment as used by the USB host controller.
    pub bus: Segment,
    /// CPU physical address translated by the DSP IOMMU.
    pub physical: u64,
}

/// Caller-owned endpoint resources, pinned until release.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resources {
    /// USB controller slot.
    pub slot: u8,
    /// USB link speed.
    pub speed: Speed,
    /// Selected AudioStreaming interface.
    pub descriptors: Descriptors,
    /// Shared secondary event ring.
    pub event: Backing,
    /// Data endpoint transfer ring.
    pub data: Backing,
    /// Explicit synchronization ring.
    pub feedback: Option<Backing>,
    /// Coherent payload buffer.
    pub transfer: Backing,
}

/// One page-aligned mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// DSP virtual address before prepending the stream ID.
    pub iova: u32,
    /// Host view of this mapping.
    pub backing: Backing,
}

impl Mapping {
    fn new(iova: u32, backing: Backing, len: u32, page: u32) -> Result<Self> {
        let phys = backing.physical;
        let bus = backing.bus;
        if len != bus.len
            || !phys.is_multiple_of(u64::from(page))
            || !bus.addr.is_aligned(u64::from(page))
            || phys.checked_add(u64::from(len)).is_none()
            || bus.addr.0.checked_add(u64::from(len)).is_none()
        {
            return Err(MEMORY);
        }
        Ok(Self { iova, backing })
    }
    /// Firmware VA as PREPEND_SID_TO_IOVA.
    pub fn tagged(self, sid: u32) -> Result<u64> {
        BusAddr(u64::from(self.iova))
            .with_tag32(sid, u64::from(self.backing.bus.len))
            .map(|v| v.0)
            .ok_or(WINDOW)
    }
    fn aliases(self, other: Self) -> bool {
        let a = self.backing;
        let b = other.backing;
        let overlap = |x: u64, y: u64| {
            x < y.saturating_add(u64::from(b.bus.len)) && y < x.saturating_add(u64::from(a.bus.len))
        };
        overlap(a.physical, b.physical) || overlap(a.bus.addr.0, b.bus.addr.0)
    }
    fn write(self, sid: u32, b: &mut [u8]) -> Result<()> {
        let bus = self.backing.bus;
        bus.addr.0.checked_add(u64::from(bus.len)).ok_or(MEMORY)?;
        b[..8].copy_from_slice(&self.tagged(sid)?.to_le_bytes());
        b[8..16].copy_from_slice(&self.backing.bus.addr.0.to_le_bytes());
        b[16..20].copy_from_slice(&self.backing.bus.len.to_le_bytes());
        Ok(())
    }
}
/// A shared event ring and per-stream maps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Interrupter event ring.
    pub event: Mapping,
    /// Data transfer ring.
    pub data: Mapping,
    /// Explicit feedback ring.
    pub feedback: Option<Mapping>,
    /// Payload buffer.
    pub transfer: Mapping,
}

impl Plan {
    /// DSP-visible apps_mem_info_v01. The unused DCBA field stays
    /// zero. Absent feedback is also encoded as all zeroes.
    pub fn encode(&self, sid: u32) -> Result<[u8; 100]> {
        let mut b = [0; 100];
        self.event.write(sid, &mut b[..20])?;
        self.data.write(sid, &mut b[20..40])?;
        if let Some(sync) = self.feedback {
            sync.write(sid, &mut b[40..60])?;
        }
        self.transfer.write(sid, &mut b[60..80])?;
        Ok(b)
    }
    pub(crate) fn emit(&self, sid: u32, b: &mut qmi::Builder<'_>) -> Result<()> {
        b.bytes(0x1a, &self.encode(sid)?).map_err(wire)
    }
    pub(crate) const fn count(&self) -> u8 {
        if self.feedback.is_some() { 3 } else { 2 }
    }
    pub(crate) const fn get(&self, index: u8) -> Mapping {
        match (index, self.feedback) {
            (0, _) => self.data,
            (1, Some(fb)) => fb,
            _ => self.transfer,
        }
    }
    pub(crate) fn compatible(&self, other: &Self) -> bool {
        self.event == other.event
            && (0..self.count())
                .all(|i| (0..other.count()).all(|j| !self.get(i).aliases(other.get(j))))
    }
}
