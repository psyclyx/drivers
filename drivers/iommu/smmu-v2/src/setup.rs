//! Implementation defined registers written on every start.
//!
//! The register names are not public and the values are board data, so
//! both lists belong to the caller.
use crate::{
    Caps, Error, Result, Unsupported, Wait,
    regs::{CACHE_LOCK, IDLE, LOCAL_HALT_REQ, MICRO_MMU_CTRL, SACR, SCR0, read, write_need},
};
use hw::{Bound, Fence, Field, Hal, Mmio, Reg, time::ms, time::us, wait};

/// The register page holding the local halt control.
/// linux: `ARM_SMMU_IMPL_DEF4`.
const PAGE: usize = 6;

/// One implementation defined register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImplDef {
    /// Byte offset from the start of the unit.
    pub offset: usize,
    /// Value to write.
    pub value: u32,
}

const fn set(offset: usize, value: u32) -> ImplDef {
    ImplDef { offset, value }
}

/// Implementation defined writes and when they happen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setup {
    /// Clear the cache lock of an MMU-500 before any bank is programmed, as
    /// `ACTLR` is read-only under it. Firmware may keep the lock. Linux
    /// warns and continues, and so does the driver, with an ignored-result
    /// event.
    pub unlock: bool,
    /// Written in order after requesting a local halt and before
    /// releasing it. Empty for no halt. An entry can itself drop the
    /// request, as the first of [`Setup::HOLI_GPU`] does.
    pub halted: &'static [ImplDef],
    /// Bound for the halt to take effect. Linux continues when it
    /// expires, and so does the driver, with an ignored-result event.
    pub halt: Bound,
    /// Written in order once translation is enabled and before any
    /// stream can be attached.
    pub started: &'static [ImplDef],
}

impl Setup {
    /// linux: `qsmmuv2_wait_for_halt`.
    const HALT: Bound = Bound::new(ms(30), us(1));

    /// Touch no implementation defined register.
    pub const NONE: Self = Self {
        unlock: false,
        halted: &[],
        halt: Self::HALT,
        started: &[],
    };

    /// The Adreno SMMU of SM4350. The halted list is `attach-impl-defs`
    /// of `arm,smmu-kgsl@5940000` in the OnePlus device tree. The other
    /// two set `GPU_SMMU_HUM_CFG`, replacing the value from the device
    /// tree, and `GPU_SMMU_DORA_ORDERING`.
    ///
    /// linux: `qsmmuv2_device_reset`, `kgsl_iommu_start`.
    pub const HOLI_GPU: Self = Self {
        unlock: false,
        halted: &[
            set(0x6000, 0x2378),
            set(0x6060, 0x1055),
            set(0x678c, 0x8),
            set(0x6794, 0x28),
            set(0x6800, 0x6),
            set(0x6900, 0x3ff),
            set(0x6924, 0x204),
            set(0x6928, 0x11000),
            set(0x6930, 0x800),
            set(0x6960, 0xffff_ffff),
            set(0x6b64, 0x001a_5551),
            set(0x6b68, 0x9a82_a382),
        ],
        halt: Self::HALT,
        started: &[set(0x6800, 0x2), set(0x64a0, 0x1)],
    };

    /// The Adreno SMMU of SM8850.
    /// linux: `qsmmuv500_cfg_probe`.
    pub const CANOE_GPU: Self = Self {
        unlock: true,
        ..Self::NONE
    };

    /// Every write stays between the architected global pages and the
    /// context banks, so a list can never change a route or a bank.
    pub fn check(&self, caps: Caps) -> Result<()> {
        let pages = 2 * caps.page..caps.pages * caps.page;
        let fits = |w: &ImplDef| w.offset.is_multiple_of(4) && pages.contains(&w.offset);
        if self.halted.iter().chain(self.started).all(fits)
            && (self.halted.is_empty() || PAGE < caps.pages)
        {
            Ok(())
        } else {
            Err(Unsupported::Setup.into())
        }
    }

    fn write(m: &impl Mmio, list: &[ImplDef]) {
        for w in list {
            m.write(Reg::<u32>::new(w.offset), w.value);
        }
    }

    /// linux: `qsmmuv500_cfg_probe`. Linux does it once. The register is
    /// lost with the power, so here it is part of every start.
    pub(crate) fn unlocked<H: Hal + ?Sized>(&self, h: &H, m: &impl Mmio) -> Result<()> {
        if !self.unlock {
            return Ok(());
        }
        let acr = read(m, SACR)? & !CACHE_LOCK;
        match write_need(m, SACR, acr, CACHE_LOCK) {
            Err(Error::Gone) => Err(Error::Gone),
            // linux: qsmmuv500_cfg_probe() only warns
            r => {
                hw::ignore(h, Wait::Unlock, r);
                Ok(())
            }
        }
    }

    /// linux: `qsmmuv2_device_reset`.
    pub(crate) async fn while_halted<H: Hal + ?Sized>(
        &self,
        h: &H,
        m: &impl Mmio,
        caps: Caps,
    ) -> Result<()> {
        if self.halted.is_empty() {
            return Ok(());
        }
        let ctl = m.window(PAGE * caps.page);
        ctl.write(MICRO_MMU_CTRL, read(&ctl, MICRO_MMU_CTRL)? | LOCAL_HALT_REQ);
        let halt = Halted(&ctl);
        let idle = Field::<u32>::bit(IDLE.trailing_zeros());
        let r = wait::bit(h, Wait::Halted, &ctl, MICRO_MMU_CTRL, idle, true, self.halt).await;
        match r.map_err(Error::from) {
            Err(Error::Gone) => return Err(Error::Gone),
            // linux: qsmmuv2_device_reset() drops the result of qsmmuv2_halt()
            r => hw::ignore(h, Wait::Halted, r),
        }
        Self::write(m, self.halted);
        drop(halt);
        h.fence(Fence::Full);
        read(&ctl, MICRO_MMU_CTRL).map(|_| ())
    }

    /// linux: `kgsl_iommu_start`.
    pub(crate) fn after_start<H: Hal + ?Sized>(&self, h: &H, m: &impl Mmio) -> Result<()> {
        if self.started.is_empty() {
            return Ok(());
        }
        Self::write(m, self.started);
        h.fence(Fence::Full);
        read(m, SCR0).map(|_| ())
    }
}

/// Releases the halt, also when the start is dropped while waiting. A
/// unit left halted could not complete the synchronization of a stop.
/// linux: `qsmmuv2_resume`.
struct Halted<'a, M: Mmio>(&'a M);

impl<M: Mmio> Drop for Halted<'_, M> {
    fn drop(&mut self) {
        if let Ok(v) = read(self.0, MICRO_MMU_CTRL) {
            self.0.write(MICRO_MMU_CTRL, v & !LOCAL_HALT_REQ);
        }
    }
}
