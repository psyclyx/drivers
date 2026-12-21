//! Prevalidated auxiliary mappings and PMU register access.
use crate::{Domain, Error, Fault, Invalid, Result, Unit, error::access, regs::SYSTEM_CTRL};
use hw::{Mmio, Reg};
use syscon::Syscon;
/// One bank, with an MMIO handle supplied by the caller.
pub struct Bank<M> {
    unit: Unit,
    mmio: M,
}
impl<M> Bank<M> {
    /// Validate the available byte length without touching a powered-off unit.
    pub fn new(unit: Unit, mmio: M, bytes: usize) -> Result<Self> {
        if bytes < unit.bytes() {
            return Err(Invalid::Short(unit).into());
        }
        Ok(Self { unit, mmio })
    }
    /// Return the mapping.
    pub fn into_inner(self) -> M {
        self.mmio
    }
}
/// Direct MMIO windows. Protected PMU words use a separate system controller.
pub struct Banks<'a, M> {
    windows: &'a [Bank<M>],
    index: [u8; Unit::ALL.len()],
}
impl<'a, M: Mmio> Banks<'a, M> {
    /// Reject duplicate windows. Unused banks may be omitted.
    pub fn new(windows: &'a [Bank<M>]) -> Result<Self> {
        let mut index = [u8::MAX; Unit::ALL.len()];
        for (i, b) in windows.iter().enumerate() {
            let slot = &mut index[b.unit as usize];
            if *slot != u8::MAX {
                return Err(Invalid::Duplicate(b.unit).into());
            }
            *slot = i as u8;
        }
        Ok(Self { windows, index })
    }
    /// Check all required windows without waking the domain.
    pub fn check(&self, id: Domain) -> Result<()> {
        self.get(id.cmu())?;
        for s in crate::layout::local(id) {
            self.get(s.unit)?;
        }
        Ok(())
    }
    pub(crate) fn get(&self, u: Unit) -> Result<&M> {
        self.windows
            .get(usize::from(self.index[u as usize]))
            .map(|b| &b.mmio)
            .ok_or(Invalid::Missing(u).into())
    }
    pub(crate) fn update(&self, u: Unit, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
        let m = self.get(u)?;
        // Only control fields are read here. An all-ones SYSREG DRCG
        // mask is valid and is written as a complete word.
        let v = if mask == u32::MAX {
            bits
        } else {
            syscon::merge(control(m, r)?, mask, bits)
        };
        m.write(r, v);
        Ok(())
    }
}
pub(crate) fn control(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
pub(crate) fn pmu_write(p: &mut impl Syscon, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    // PMUCAL_WRITE uses the normal write service for configuration,
    // including a read/merge when the mask is partial. Only
    // PMUCAL_SET_BIT_ATOMIC uses the PMU alias service.
    let v = if mask == u32::MAX {
        bits
    } else {
        syscon::merge(p.status(r).map_err(access)?, mask, bits)
    };
    p.write(r, v).map_err(access)
}

/// For stable, readable PMU latches only. Monitor acceptance alone
/// does not confirm the new CPU hint or that a wake bank is disabled.
pub(crate) fn latch(p: &mut impl Syscon, r: Reg<u32>, value: u32) -> Result<()> {
    p.write(r, value).map_err(access)?;
    let observed = p.read(r).map_err(access)?;
    if observed == u32::MAX {
        // All interrupts can legitimately be enabled.
        p.status(SYSTEM_CTRL).map_err(access)?;
    }
    if observed != value {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
