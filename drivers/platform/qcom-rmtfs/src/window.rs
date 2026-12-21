//! Remote storage memory. Linux msm_sharedmem.c exposes a physical
//! subregion, optionally with 4 KiB of unshared space at either end.
//! rmtfs_mem.c restores HLOS ownership on removal.
use crate::{
    Result, Sector,
    error::{MEMORY, monitor},
};
use hw::{Barrier, DmaBuffer, Fence, Hal};
use qmi::rmtfs::{Entry, SECTOR};
use scm::{
    Scm,
    memory::{self, Grant, HLOS, MSS_MSA, NAV, RW, Region},
};
/// Linux guard size and minimum assignment granularity.
pub const PAGE: usize = 4096;
const HOST: Grant = Grant {
    vmid: HLOS,
    permissions: RW,
};
const MODEM: Grant = Grant {
    vmid: MSS_MSA,
    permissions: RW,
};
const NAVIGATION: Grant = Grant {
    vmid: NAV,
    permissions: RW,
};

/// Authorized VM set while the service is active. All grants are RW.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sharing {
    /// Host and modem.
    Modem,
    /// Host, modem and navigation processor.
    Navigation,
}
impl Sharing {
    /// Exact destination permissions.
    pub const fn grants(self) -> &'static [Grant] {
        match self {
            Self::Modem => &[HOST, MODEM],
            Self::Navigation => &[HOST, MODEM, NAVIGATION],
        }
    }
}

/// Confirmed outcome after an interrupted ownership transfer. Only the
/// platform can establish that the whole extent has one of these states.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resolution {
    /// All target permissions were applied.
    Applied,
    /// The source remains the sole authorized owner set.
    Unchanged,
}

/// Checked view of the service region within a host allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    offset: usize,
    base: u32,
    len: u32,
}
impl Window {
    /// Reserve optional guards on both ends. Supply a host allocation
    /// covering whole pages. An I/O vector has only 32 address bits.
    pub fn new(base: u64, len: usize, guards: bool) -> Option<Self> {
        let offset = if guards { PAGE } else { 0 };
        let visible = u32::try_from(len.checked_sub(2 * offset)?).ok()?;
        let base = base.checked_add(offset as u64)?;
        if visible == 0
            || !base.is_multiple_of(PAGE as u64)
            || !len.is_multiple_of(PAGE)
            || base.checked_add(u64::from(visible))? > 1u64 << 32
        {
            return None;
        }
        Some(Self {
            offset,
            base: base as u32,
            len: visible,
        })
    }
    /// First byte of the payload, relative to the original allocation.
    pub const fn offset(self) -> usize {
        self.offset
    }
    /// Physical range shared with firmware. Excludes the guards.
    pub const fn region(self) -> Region {
        Region {
            base: self.base as u64,
            size: self.len as u64,
        }
    }
    /// Convert a full nonempty remote extent into an allocation-relative
    /// start offset. A narrower caller lease is also enforced.
    pub const fn locate(self, e: Entry, visible: u32) -> Option<usize> {
        if visible > self.len || e.address < self.base || e.count == 0 {
            return None;
        }
        let start = e.address - self.base;
        let end = start as u64 + e.count as u64 * SECTOR as u64;
        if end > visible as u64 {
            return None;
        }
        Some(self.offset + start as usize)
    }
}

/// Exclusive, physically contiguous allocation including optional
/// guards. Supply descriptors at monitor-visible physical addresses.
/// The allocation's bus address is the physical base.
pub struct Buffer<D, S> {
    pub(crate) data: D,
    pub(crate) scratch: S,
    pub(crate) window: Window,
    sharing: Sharing,
}

impl<D: DmaBuffer, S: DmaBuffer> Buffer<D, S> {
    /// Validate both grant directions and reject overlapping descriptors.
    /// The entire allocation, including any guards, must be dedicated to
    /// this client. Nothing is sent to the monitor yet.
    pub fn new(data: D, scratch: S, guards: bool, sharing: Sharing) -> Result<Self> {
        let base = data.bus_addr().0;
        let window = Window::new(base, data.len(), guards).ok_or(MEMORY)?;
        let memory = Region {
            base,
            size: data.len() as u64,
        };
        let descriptors = Region {
            base: scratch.bus_addr().0,
            size: scratch.len() as u64,
        };
        if memory.intersects(descriptors) {
            return Err(MEMORY);
        }
        let dest = sharing.grants();
        let regions = [window.region()];
        let (_, remote) =
            memory::validate(&scratch, &regions, 1 << HLOS, dest).map_err(|_| MEMORY)?;
        memory::validate(&scratch, &regions, remote, &[HOST]).map_err(|_| MEMORY)?;
        Ok(Self {
            data,
            scratch,
            window,
            sharing,
        })
    }
    /// Visible allocation geometry.
    pub const fn window(&self) -> Window {
        self.window
    }
    /// Recover host-owned backing and descriptor memory.
    pub fn into_parts(self) -> (D, S) {
        (self.data, self.scratch)
    }
    pub(crate) async fn assign(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        share: bool,
    ) -> Result<()> {
        let remote = self.sharing.grants();
        let (mut owners, dest) = if share {
            (1u64 << HLOS, remote)
        } else {
            (memory::owner_mask(remote).map_err(monitor)?, &[HOST][..])
        };
        memory::assign(
            s,
            h,
            &mut self.scratch,
            &[self.window.region()],
            &mut owners,
            dest,
        )
        .await
        .map_err(monitor)
    }
    pub(crate) fn clear(&mut self, h: &(impl Barrier + ?Sized)) {
        let start = self.window.offset;
        let bytes = self.window.len as usize;
        self.data.sync_for_cpu(start, bytes);
        h.fence(Fence::DmaRead);
        for offset in (start..start + bytes).step_by(SECTOR) {
            self.data.write_bytes(offset, &[0; SECTOR]);
        }
        self.data.sync_for_device(start, bytes);
        h.fence(Fence::DmaWrite);
    }
    pub(crate) fn read(&self, h: &(impl Barrier + ?Sized), offset: usize, data: &mut Sector) {
        self.data.sync_for_cpu(offset, SECTOR);
        h.fence(Fence::DmaRead);
        self.data.read_bytes(offset, data);
        self.data.sync_for_device(offset, SECTOR);
    }
    pub(crate) fn write(&mut self, h: &(impl Barrier + ?Sized), offset: usize, data: &Sector) {
        self.data.sync_for_cpu(offset, SECTOR);
        h.fence(Fence::DmaRead);
        self.data.write_bytes(offset, data);
        self.data.sync_for_device(offset, SECTOR);
    }
}
