//! Shared HSI2 I/O coherence control. Linux `ufs-exynos.c`,
//! `exynos_ufs_populate_dt_extern` and `exynos_ufs_config_externals`.
//! The caller supplies the offset and field encoding.
use crate::{Error, Fault, Result};
use hw::{Kind, Reg, error::BusError};
use syscon::Syscon;

/// UFS I/O coherence field in an ordinary HSI2 configuration register.
/// All ones must be reserved as the removal indication. The platform
/// serializes access to this word against other writers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Iocc {
    reg: Reg<u32>,
    mask: u32,
    enabled: u32,
}

impl Iocc {
    /// Bind an aligned register and its nonzero enabled encoding. The
    /// KDN monitor is read-only and cannot serve as the control word.
    #[must_use]
    pub const fn new(reg: Reg<u32>, mask: u32, enabled: u32) -> Option<Self> {
        if !reg.offset.is_multiple_of(4)
            || reg.offset == super::regs::HSI2_KDN_CONTROL_MONITOR.offset
            || enabled == 0
            || enabled & !mask != 0
        {
            return None;
        }
        Some(Self { reg, mask, enabled })
    }

    /// Select coherent or noncoherent DMA before programming any
    /// descriptor addresses. Check the result and try to restore the old
    /// bits on failure. A lost aperture or failed rollback requires
    /// isolation and a complete setup before reusing the controller.
    pub fn apply(self, sys: &mut (impl Syscon + ?Sized), coherent: bool) -> Result<()> {
        let target = if coherent { self.enabled } else { 0 };
        let current = sys.status(self.reg).map_err(failure)?;
        if syscon::merge(current, self.mask, target) == u32::MAX {
            return Err(Fault::Coherence(Kind::Invalid).into());
        }
        let old = current & self.mask;
        if target == old {
            return Ok(());
        }
        match self.write(sys, target) {
            Ok(()) => Ok(()),
            Err(Error::Gone) => Err(Error::Gone),
            Err(error) => {
                self.write(sys, old)?;
                Err(error)
            }
        }
    }

    fn write(self, sys: &mut (impl Syscon + ?Sized), bits: u32) -> Result<()> {
        sys.update(self.reg, self.mask, bits).map_err(failure)?;
        if sys.status(self.reg).map_err(failure)? & self.mask != bits {
            return Err(Fault::Coherence(Kind::Device).into());
        }
        Ok(())
    }
}

fn failure(error: impl BusError) -> Error {
    match error.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Coherence(kind).into(),
    }
}
