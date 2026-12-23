//! The interrupt line: read, clear, then look closer.
use crate::regs::{self, CpInt, CpProtectStatus, RbbmInt0, RbbmStatus3};
use crate::{Error, Result};
use gpu::{Cause, Fault, Scope};
use hw::Mmio;

/// For the interrupt handler. Holds no state: the controller and the queue
/// stay where they are.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    pub(crate) core: M,
    pub(crate) taken: RbbmInt0,
}

/// One interrupt, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// The causes that were latched and wanted.
    pub causes: RbbmInt0,
    /// `CP_INTERRUPT_STATUS`, if the command processor reported an error.
    pub cp: CpInt,
    /// The word that explains `cp`: the refused opcode, `CP_HW_FAULT` or
    /// `CP_PROTECT_STATUS`.
    pub detail: u32,
    /// The hang detector fired only because a page fault is waiting for the
    /// SMMU's owner.
    pub stalled: bool,
}

/// What to do about an interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Nothing but look at the queue, which is always worth doing.
    Collect,
    /// Something in a stream was refused, and the GPU goes on. For the log:
    /// if it does stop, the hang detector or the watchdog says so.
    Report(Fault),
    /// The SMMU holds a transaction. Its fault handler has the cause and
    /// comes first.
    AwaitFault,
    /// The GPU has stopped. Recover, with this as the cause.
    Recover(Fault),
}

impl<M: Mmio> IrqHandle<M> {
    /// Take what is pending. `None` if it was not this device. The registers
    /// must have power, so silence the line before powering down.
    ///
    /// The causes are cleared before anything else is looked at. One that
    /// turns up during the handling then raises the line again
    /// (`adreno_irq_handler()`).
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let latched = self.core.read(regs::RBBM_INT_0_STATUS);
        if latched.is_all_ones() {
            return Err(Error::Gone);
        }
        let causes = RbbmInt0(latched.0 & self.taken.0);
        if causes.0 == 0 {
            return Ok(None);
        }
        self.core.write(regs::RBBM_INT_CLEAR_CMD, causes);
        let mut irq = Irq {
            causes,
            cp: CpInt(0),
            detail: 0,
            stalled: false,
        };
        if causes.is_set(RbbmInt0::CP_HW_ERROR) {
            self.explain(&mut irq)?;
        }
        if causes.is_set(RbbmInt0::RBBM_HANG_DETECT) {
            let status3 = self.core.read(regs::RBBM_STATUS3);
            if status3.is_all_ones() {
                return Err(Error::Gone);
            }
            irq.stalled = status3.is_set(RbbmStatus3::SMMU_STALLED_ON_FAULT);
        }
        Ok(Some(irq))
    }

    /// `a6xx_cp_hw_err_callback()`.
    #[cold]
    fn explain(&self, irq: &mut Irq) -> Result<()> {
        irq.cp = self.core.read(regs::CP_INTERRUPT_STATUS);
        if irq.cp.is_all_ones() {
            return Err(Error::Gone);
        }
        irq.detail = if irq.cp.is_set(CpInt::CP_REGISTER_PROTECTION_ERROR) {
            self.core.read(regs::CP_PROTECT_STATUS).0
        } else if irq.cp.is_set(CpInt::CP_OPCODE_ERROR) {
            self.core.write(regs::CP_SQE_STAT_ADDR, 1);
            self.core.read(regs::CP_SQE_STAT_DATA)
        } else if irq.cp.is_set(CpInt::CP_HW_FAULT_ERROR) {
            self.core.read(regs::CP_HW_FAULT)
        } else {
            0
        };
        Ok(())
    }
}

impl Irq {
    /// The refused register access: number, and whether it was a read.
    #[must_use]
    pub const fn protection(&self) -> Option<(u32, bool)> {
        if !self.cp.is_set(CpInt::CP_REGISTER_PROTECTION_ERROR) {
            return None;
        }
        let s = CpProtectStatus(self.detail);
        Some((
            s.get(CpProtectStatus::ADDR),
            s.is_set(CpProtectStatus::READ),
        ))
    }

    /// The policy both Linux drivers share. The vendor alone recovers from
    /// `RBBM_GPC_ERROR`; so does this.
    #[must_use]
    pub fn action(&self) -> Action {
        const FATAL: RbbmInt0 = RbbmInt0(0)
            .with(RbbmInt0::RBBM_HANG_DETECT, 1)
            .with(RbbmInt0::RBBM_GPC_ERROR, 1);
        const ERRORS: RbbmInt0 = RbbmInt0(0)
            .with(RbbmInt0::CP_AHB_ERROR, 1)
            .with(RbbmInt0::CP_HW_ERROR, 1)
            .with(RbbmInt0::RBBM_ATB_ASYNCFIFO_OVERFLOW, 1)
            .with(RbbmInt0::RBBM_ATB_BUS_OVERFLOW, 1)
            .with(RbbmInt0::UCHE_OOB_ACCESS, 1)
            .with(RbbmInt0::UCHE_TRAP_INTR, 1)
            .with(RbbmInt0::TSBWRITEERROR, 1);
        let c = self.causes;
        let fault = |cause, scope| Fault {
            cause,
            scope,
            code: (self.detail as u64) << 32 | c.0 as u64,
        };
        if self.stalled {
            Action::AwaitFault
        } else if c.0 & FATAL.0 != 0 {
            let cause = if c.is_set(RbbmInt0::RBBM_GPC_ERROR) {
                Cause::Execution
            } else {
                Cause::Hang
            };
            Action::Recover(fault(cause, Scope::Device))
        } else if c.is_set(RbbmInt0::CP_HW_ERROR) {
            Action::Report(fault(Cause::Command, Scope::Work))
        } else if c.0 & ERRORS.0 != 0 {
            Action::Report(fault(Cause::Bus, Scope::Work))
        } else {
            Action::Collect
        }
    }
}
