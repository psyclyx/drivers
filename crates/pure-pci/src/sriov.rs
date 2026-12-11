//! SR-IOV on a physical function (`iov.c`): read the capability
//! (`sriov_init()`), compute where the VFs appear
//! (`pci_iov_virtfn_bus()`/`devfn()`), and turn them on or off
//! (`sriov_enable()`, `sriov_disable()`). VF BARs are sized like a BAR
//! array at `PCI_SRIOV_BAR` (each VF BAR's size is per VF); assigning them
//! is the caller's, as is scanning the VFs (whose vendor id reads all ones:
//! a VF carries the PF's vendor and `PCI_SRIOV_VF_DID`).

use pure_hw::{Hal, PciConfig, log};

use crate::bus::Bdf;
use crate::device::Device;
use crate::error::{Error, Invalid, SriovError, Unsupported};
use crate::regs::{
    PCI_SRIOV_CAP, PCI_SRIOV_CAP_VFM, PCI_SRIOV_CTRL, PCI_SRIOV_CTRL_ARI, PCI_SRIOV_CTRL_MSE,
    PCI_SRIOV_CTRL_VFE, PCI_SRIOV_INITIAL_VF, PCI_SRIOV_NUM_VF, PCI_SRIOV_SUP_PGSIZE,
    PCI_SRIOV_SYS_PGSIZE, PCI_SRIOV_TOTAL_VF, PCI_SRIOV_VF_DID, PCI_SRIOV_VF_OFFSET,
    PCI_SRIOV_VF_STRIDE,
};
use crate::wire::sriov::{offsets_valid, system_page_size, vf_bus, vf_devfn};

/// What `sriov_init()` reads from the capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SriovInfo {
    /// `PCI_SRIOV_CAP`.
    pub cap: u32,
    /// `PCI_SRIOV_TOTAL_VF`.
    pub total_vfs: u16,
    /// `PCI_SRIOV_INITIAL_VF`.
    pub initial_vfs: u16,
    /// `PCI_SRIOV_VF_DID`.
    pub vf_device: u16,
    /// `PCI_SRIOV_SUP_PGSIZE`.
    pub supported_page_sizes: u32,
    /// VFs enabled now (`PCI_SRIOV_CTRL_VFE`).
    pub enabled: bool,
}

impl<C: PciConfig> Device<C> {
    /// The SR-IOV capability.
    pub fn sriov_info(&self) -> Result<SriovInfo, Error> {
        let s = self.ext_at(|c| c.sriov, Unsupported::Sriov)?;
        let cfg = self.config();
        Ok(SriovInfo {
            cap: s.read32(cfg, PCI_SRIOV_CAP),
            total_vfs: s.read16(cfg, PCI_SRIOV_TOTAL_VF),
            initial_vfs: s.read16(cfg, PCI_SRIOV_INITIAL_VF),
            vf_device: s.read16(cfg, PCI_SRIOV_VF_DID),
            supported_page_sizes: s.read32(cfg, PCI_SRIOV_SUP_PGSIZE),
            enabled: s.read16(cfg, PCI_SRIOV_CTRL) & PCI_SRIOV_CTRL_VFE != 0,
        })
    }

    /// `pci_iov_set_numvfs()` then `pci_iov_virtfn_bus()/devfn()` for
    /// VF `id` of `nr_virtfn`: the offset and stride depend on `NumVFs`,
    /// so they are read after writing it.
    fn vf_offsets(&self, nr_virtfn: u16) -> Result<(u16, u16), Error> {
        let s = self.ext_at(|c| c.sriov, Unsupported::Sriov)?;
        let cfg = self.config();
        s.write16(cfg, PCI_SRIOV_NUM_VF, nr_virtfn);
        let off = s.read16(cfg, PCI_SRIOV_VF_OFFSET);
        let stride = s.read16(cfg, PCI_SRIOV_VF_STRIDE);
        if !offsets_valid(nr_virtfn, off, stride) {
            return Err(Error::Sriov(SriovError::BadOffsetStride));
        }
        Ok((off, stride))
    }

    /// The routing id of VF `id` once `nr_virtfn` VFs are enabled.
    pub fn vf_bdf(&self, nr_virtfn: u16, id: u16) -> Result<Bdf, Error> {
        let (off, stride) = self.vf_offsets(nr_virtfn)?;
        let pf = self.bdf();
        let bus = vf_bus(pf.bus, pf.devfn(), off, stride, id)
            .ok_or(Error::Sriov(SriovError::BusOutOfRange))?;
        Ok(Bdf::from_devfn(bus, vf_devfn(pf.devfn(), off, stride, id)))
    }

    /// `sriov_init()`'s page-size choice: program `PCI_SRIOV_SYS_PGSIZE`
    /// with the smallest supported size at least the system page
    /// (`1 << page_shift`). Returns that size in bytes.
    pub fn sriov_set_page_size(&self, page_shift: u32) -> Result<u64, Error> {
        let s = self.ext_at(|c| c.sriov, Unsupported::Sriov)?;
        let cfg = self.config();
        let sup = s.read32(cfg, PCI_SRIOV_SUP_PGSIZE);
        let pg = system_page_size(sup, page_shift).ok_or(Error::Sriov(SriovError::BadPageSize))?;
        s.write32(cfg, PCI_SRIOV_SYS_PGSIZE, pg);
        Ok(u64::from(pg) << 12)
    }

    /// `sriov_enable()`: check `nr_virtfn` against `TotalVFs`/`InitialVFs`,
    /// check the last VF's bus is at most `max_bus` (the PF's bus
    /// range end), set `NumVFs`, set `ARI Capable Hierarchy` if `ari`
    /// (the PF is function 0 below an ARI-forwarding port), set
    /// `VF Enable` and `VF MSE`, wait [`Timeouts::vf_enable`](crate::ctrl::Timeouts::vf_enable).
    pub async fn sriov_enable<H: Hal + ?Sized>(
        &self,
        hal: &H,
        nr_virtfn: u16,
        max_bus: u8,
        ari: bool,
    ) -> Result<(), Error> {
        let info = self.sriov_info()?;
        let s = self.ext_at(|c| c.sriov, Unsupported::Sriov)?;
        let cfg = self.config();
        if info.enabled {
            return Err(Error::Sriov(SriovError::AlreadyEnabled));
        }
        let vfm = info.cap & PCI_SRIOV_CAP_VFM != 0;
        if info.initial_vfs > info.total_vfs || (!vfm && info.initial_vfs != info.total_vfs) {
            return Err(Error::Sriov(SriovError::BadInitialVfs));
        }
        if nr_virtfn == 0 || nr_virtfn > info.total_vfs || (!vfm && nr_virtfn > info.initial_vfs) {
            return Err(Error::Invalid(Invalid::VfCount(nr_virtfn)));
        }
        if ari {
            s.clear_and_set16(cfg, PCI_SRIOV_CTRL, 0, PCI_SRIOV_CTRL_ARI);
        }
        let last = self.vf_bdf(nr_virtfn, nr_virtfn - 1)?;
        if last.bus > max_bus {
            log!(
                hal,
                Error,
                "pci: {}: can't enable {nr_virtfn} VFs (bus {:02x} out of range)",
                self.bdf(),
                last.bus
            );
            s.write16(cfg, PCI_SRIOV_NUM_VF, 0);
            return Err(Error::Sriov(SriovError::BusOutOfRange));
        }
        s.clear_and_set16(
            cfg,
            PCI_SRIOV_CTRL,
            0,
            PCI_SRIOV_CTRL_VFE | PCI_SRIOV_CTRL_MSE,
        );
        hal.sleep(self.timeouts().vf_enable).await;
        Ok(())
    }

    /// `sriov_disable()`: clear `VF Enable` and `VF MSE`, wait one second
    /// (`ssleep(1)`), zero `NumVFs`.
    pub async fn sriov_disable<H: Hal + ?Sized>(&self, hal: &H) -> Result<(), Error> {
        let s = self.ext_at(|c| c.sriov, Unsupported::Sriov)?;
        let cfg = self.config();
        s.clear_and_set16(
            cfg,
            PCI_SRIOV_CTRL,
            PCI_SRIOV_CTRL_VFE | PCI_SRIOV_CTRL_MSE,
            0,
        );
        hal.sleep(self.timeouts().slot_power_off).await;
        s.write16(cfg, PCI_SRIOV_NUM_VF, 0);
        Ok(())
    }
}
