//! The three interrupt lines: read, clear, then look closer.
//!
//! | Line | Method |
//! |------|--------|
//! | `kgsl_3d0_irq` | [`IrqHandle::take_irq`] |
//! | `hfi`, `gmu` | [`IrqHandle::take_gmu_irq`] |
use crate::chip::Pipe;
use crate::regs::SwFuse;
use crate::regs::{
    self, AoIntr, Aperture, CpGlobalInt, CpPipeInt, HostIntr, ProtectStatus, RbbmInt0,
};
use crate::{Error, Result};
use gpu::{Cause, Fault, Scope};
use hw::Mmio;

/// `GEN8_INT_MASK`.
pub(crate) const TAKEN: RbbmInt0 = RbbmInt0(0)
    .with(RbbmInt0::AHB_ERROR, 1)
    .with(RbbmInt0::ATB_ASYNCFIFO_OVERFLOW, 1)
    .with(RbbmInt0::GPC_ERROR, 1)
    .with(RbbmInt0::CP_SW, 1)
    .with(RbbmInt0::CP_HW_ERROR, 1)
    .with(RbbmInt0::PM4_CP_INTERRUPT, 1)
    .with(RbbmInt0::RB_DONE_TS, 1)
    .with(RbbmInt0::CACHE_CLEAN_TS, 1)
    .with(RbbmInt0::ATB_BUS_OVERFLOW, 1)
    .with(RbbmInt0::HANG_DETECT, 1)
    .with(RbbmInt0::UCHE_OOB_ACCESS, 1)
    .with(RbbmInt0::UCHE_TRAP, 1)
    .with(RbbmInt0::TSB_WRITE_ERROR, 1)
    .with(RbbmInt0::SW_FUSE_VIOLATION, 1);

/// What the GMU may interrupt for: the log and a crash. Answers are polled
/// for, so [`HostIntr::MSGQ`] stays masked where Linux takes it.
pub(crate) const GMU_TAKEN: HostIntr = HostIntr(0)
    .with(HostIntr::DBGQ, 1)
    .with(HostIntr::CM3_FAULT, 1);

/// `GEN8_HWSCHED_INT_MASK`.
pub(crate) const SCHEDULED_TAKEN: RbbmInt0 = RbbmInt0(0)
    .with(RbbmInt0::AHB_ERROR, 1)
    .with(RbbmInt0::ATB_ASYNCFIFO_OVERFLOW, 1)
    .with(RbbmInt0::ATB_BUS_OVERFLOW, 1)
    .with(RbbmInt0::UCHE_OOB_ACCESS, 1)
    .with(RbbmInt0::UCHE_TRAP, 1)
    .with(RbbmInt0::TSB_WRITE_ERROR, 1);

/// The same with a scheduler, which says that work has ended.
pub(crate) const SCHEDULED_GMU_TAKEN: HostIntr = GMU_TAKEN.with(HostIntr::MSGQ, 1);

/// `GMU_AO_INT_MASK`.
pub(crate) const AO_TAKEN: AoIntr = AoIntr(0)
    .with(AoIntr::WDOG_BITE, 1)
    .with(AoIntr::FENCE_ERR, 1)
    .with(AoIntr::HOST_AHB_BUS_ERR, 1);

/// For the interrupt handlers. Holds no state: the controller and the queue
/// stay where they are.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    pub(crate) core: M,
    pub(crate) gmu: M,
    pub(crate) misc: M,
    /// The causes to take from the core, and from the firmware.
    pub(crate) causes: RbbmInt0,
    pub(crate) host: HostIntr,
}

/// One interrupt of the core, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// The causes that were latched and wanted.
    pub causes: RbbmInt0,
    /// What the command processor or the register bus had to say.
    pub detail: Detail,
}

/// What explains an error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detail {
    /// Nothing does, or nothing has to.
    None,
    /// Bus trouble of a command processor thread
    /// (`CP_HW_FAULT_STATUS_PIPE`).
    Hardware {
        /// The thread.
        pipe: Pipe,
        /// The register.
        status: u32,
    },
    /// A thread refused something.
    Refused {
        /// The thread.
        pipe: Pipe,
        /// `CP_INTERRUPT_STATUS_PIPE`.
        status: CpPipeInt,
        /// The refused opcode or `CP_PROTECT_STATUS_PIPE`, else 0.
        word: u32,
    },
    /// `CP_RL_ERROR_DETAILS`.
    RegisterBus([u32; 2]),
    /// A fused-off feature was used.
    Fuse(SwFuse),
}

/// What [`IrqHandle::take_irq`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Taken {
    /// Not this device.
    Nothing,
    /// The core is asleep or on its way, and its registers cannot be read
    /// now. The line stays up. Look at memory, which is always worth doing,
    /// and call again a microsecond later. Linux gives up after a hundred
    /// such calls and takes the GMU for dead.
    Fenced,
    /// This.
    Irq(Irq),
}

/// What to do about an interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Nothing but look at the queue.
    Collect,
    /// Something in a stream was refused, and the GPU goes on. For the log:
    /// if it does stop, the hang detector or the watchdog says so.
    Report(Fault),
    /// The GPU has stopped. If the SMMU holds a transaction, its fault is
    /// the cause, and else this. Recover.
    Recover(Fault),
}

/// One interrupt of the GMU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GmuIrq {
    /// From the always-on part.
    pub always_on: AoIntr,
    /// From the firmware.
    pub host: HostIntr,
}

impl<M: Mmio> IrqHandle<M> {
    /// Take what the core has pending. The GMU must have power, so silence
    /// the lines before powering down.
    ///
    /// The core is kept from collapsing meanwhile. That is one bit, which
    /// [`Controller::progress`](crate::Controller::progress) and
    /// [`Controller::blame`](crate::Controller::blame) use too, and like
    /// them this may move the register aperture: do not let any two of the
    /// three run at the same time.
    #[inline]
    pub fn take_irq(&self) -> Result<Taken> {
        let Some(_awake) = Awake::hold(&self.gmu)? else {
            return Ok(Taken::Fenced);
        };
        let latched = self.core.read(regs::RBBM_INT_0_STATUS);
        if latched.is_all_ones() {
            return Err(Error::Gone);
        }
        let causes = RbbmInt0(latched.0 & self.causes.0);
        if causes.0 == 0 {
            return Ok(Taken::Nothing);
        }
        self.core.write(regs::RBBM_INT_CLEAR_CMD, causes);
        let detail = if causes.is_set(RbbmInt0::CP_HW_ERROR) {
            self.explain()?
        } else if causes.is_set(RbbmInt0::AHB_ERROR) {
            Detail::RegisterBus([
                self.core.read(regs::CP_RL_ERROR_DETAILS_0),
                self.core.read(regs::CP_RL_ERROR_DETAILS_1),
            ])
        } else if causes.is_set(RbbmInt0::SW_FUSE_VIOLATION) {
            let used = self.core.read(regs::RBBM_SW_FUSE_INT_STATUS);
            // It would come again and again (`gen8_swfuse_irqctrl()`).
            self.core.write(regs::RBBM_SW_FUSE_INT_MASK, SwFuse(0));
            Detail::Fuse(used)
        } else {
            Detail::None
        };
        Ok(Taken::Irq(Irq { causes, detail }))
    }

    /// `gen8_cp_hw_err_callback()`.
    #[cold]
    fn explain(&self) -> Result<Detail> {
        let core = &self.core;
        let global = core.read(regs::CP_INTERRUPT_STATUS_GLOBAL);
        let slices = self.misc.read(regs::GPU_CX_MISC_SLICE_ENABLE_FINAL);
        if global.is_all_ones() || slices == u32::MAX {
            return Err(Error::Gone);
        }
        let hardware = global.get(CpGlobalInt::HW_FAULT);
        let software = global.get(CpGlobalInt::SW_FAULT);
        let which = if hardware != 0 { hardware } else { software };
        let Some(&pipe) = Pipe::threads().get(which.trailing_zeros() as usize) else {
            return Ok(Detail::None);
        };
        let slice = slices.trailing_zeros() & 7;
        core.write(regs::CP_APERTURE_CNTL_HOST, aperture(pipe, slice));
        let detail = if hardware != 0 {
            let status = core.read(regs::CP_HW_FAULT_STATUS_PIPE);
            Detail::Hardware { pipe, status }
        } else {
            let status = core.read(regs::CP_INTERRUPT_STATUS_PIPE);
            let word = if status.is_set(CpPipeInt::REGISTER_PROTECTION_ERROR) {
                core.read(regs::CP_PROTECT_STATUS_PIPE).0
            } else if status.is_set(CpPipeInt::OPCODE_ERROR) {
                core.write(regs::CP_SQE_STAT_ADDR_PIPE, 1);
                core.read(regs::CP_SQE_STAT_DATA_PIPE)
            } else {
                0
            };
            Detail::Refused { pipe, status, word }
        };
        core.write(regs::CP_APERTURE_CNTL_HOST, aperture(Pipe::None, slice));
        Ok(detail)
    }

    /// Take what the GMU has pending on either of its lines
    /// (`gen8_gmu_irq_handler()`, `gen8_hfi_irq_handler()`). `None` if there
    /// is nothing.
    pub fn take_gmu_irq(&self) -> Result<Option<GmuIrq>> {
        let always_on = self.gmu.read(regs::GMUAO_AO_HOST_INTERRUPT_STATUS);
        let host = self.gmu.read(regs::GMUCX_GMU2HOST_INTR_INFO);
        if always_on.is_all_ones() || host.is_all_ones() {
            return Err(Error::Gone);
        }
        let irq = GmuIrq {
            always_on: AoIntr(always_on.0 & AO_TAKEN.0),
            // The others are somebody's answer, and that somebody clears
            // them.
            host: HostIntr(host.0 & self.host.0),
        };
        if irq.always_on.0 != 0 {
            self.gmu
                .write(regs::GMUAO_AO_HOST_INTERRUPT_CLR, irq.always_on);
        }
        if irq.host.0 != 0 {
            self.gmu.write(regs::GMUCX_GMU2HOST_INTR_CLR, irq.host);
        }
        Ok((irq.always_on.0 != 0 || irq.host.0 != 0).then_some(irq))
    }
}

/// Registers of `pipe`, as the first slice has them
/// (`gen8_host_aperture_set()`).
pub(crate) const fn aperture(pipe: Pipe, slice: u32) -> Aperture {
    Aperture(0)
        .with(Aperture::PIPE, pipe as u32)
        .with(Aperture::SLICE, slice)
}

/// The core stays on while this lives (`gen8_gpu_keepalive()`).
pub(crate) struct Awake<'m, M: Mmio>(&'m M);

impl<'m, M: Mmio> Awake<'m, M> {
    /// `None` if the core is not on, or the GMU has closed its fence.
    pub(crate) fn hold(gmu: &'m M) -> Result<Option<Self>> {
        gmu.write(regs::GMUCX_PWR_COL_KEEPALIVE, 1);
        let awake = Self(gmu);
        let power = gmu.read(regs::GMUCX_GFX_PWR_CLK_STATUS);
        let fence = gmu.read(regs::GMUAO_AHB_FENCE_CTRL);
        if power.is_all_ones() || fence == u32::MAX {
            return Err(Error::Gone);
        }
        Ok((power.is_on() && fence == 0).then_some(awake))
    }
}

impl<M: Mmio> Drop for Awake<'_, M> {
    fn drop(&mut self) {
        self.0.write(regs::GMUCX_PWR_COL_KEEPALIVE, 0);
    }
}

impl GmuIrq {
    /// Look at [`Scheduler::service`](crate::Scheduler::service).
    #[must_use]
    pub const fn has_messages(&self) -> bool {
        self.host.is_set(HostIntr::MSGQ)
    }

    /// The GMU's watchdog bit or its processor crashed: recover, with this
    /// as the cause. The rest is for the log.
    #[must_use]
    pub const fn fault(&self) -> Option<Fault> {
        let dead =
            self.always_on.is_set(AoIntr::WDOG_BITE) || self.host.is_set(HostIntr::CM3_FAULT);
        if !dead {
            return None;
        }
        Some(Fault {
            cause: Cause::Hang,
            scope: Scope::Device,
            code: (self.always_on.0 as u64) << 32 | self.host.0 as u64,
        })
    }
}

impl Irq {
    /// The refused register access: number, and whether it was a read.
    #[must_use]
    pub const fn protection(&self) -> Option<(u32, bool)> {
        match self.detail {
            Detail::Refused { status, word, .. }
                if status.is_set(CpPipeInt::REGISTER_PROTECTION_ERROR) =>
            {
                let s = ProtectStatus(word);
                Some((s.get(ProtectStatus::ADDR), s.is_set(ProtectStatus::READ)))
            }
            _ => None,
        }
    }

    /// The vendor's policy: `gen8_gpc_err_int_callback()`,
    /// `gen8_swfuse_violation_callback()`, and the hang detector.
    #[must_use]
    pub fn action(&self) -> Action {
        const ERRORS: RbbmInt0 = RbbmInt0(0)
            .with(RbbmInt0::AHB_ERROR, 1)
            .with(RbbmInt0::ATB_ASYNCFIFO_OVERFLOW, 1)
            .with(RbbmInt0::ATB_BUS_OVERFLOW, 1)
            .with(RbbmInt0::UCHE_OOB_ACCESS, 1)
            .with(RbbmInt0::UCHE_TRAP, 1)
            .with(RbbmInt0::TSB_WRITE_ERROR, 1)
            .with(RbbmInt0::SW_FUSE_VIOLATION, 1);
        let c = self.causes;
        let word = match self.detail {
            Detail::None => 0,
            Detail::Hardware { status, .. } => status,
            Detail::Refused { word, .. } => word,
            Detail::RegisterBus([first, _]) => first,
            Detail::Fuse(used) => used.0,
        };
        let fault = |cause, scope| Fault {
            cause,
            scope,
            code: u64::from(word) << 32 | u64::from(c.0),
        };
        // A stream that draws with a unit the part does not have hangs.
        let missing = matches!(self.detail, Detail::Fuse(used)
            if used.is_set(SwFuse::LPAC) || used.is_set(SwFuse::RAYTRACING));
        if c.is_set(RbbmInt0::GPC_ERROR) || missing {
            Action::Recover(fault(Cause::Execution, Scope::Device))
        } else if c.is_set(RbbmInt0::HANG_DETECT) {
            Action::Recover(fault(Cause::Hang, Scope::Device))
        } else if c.is_set(RbbmInt0::CP_HW_ERROR) {
            Action::Report(fault(Cause::Command, Scope::Work))
        } else if c.0 & ERRORS.0 != 0 {
            Action::Report(fault(Cause::Bus, Scope::Work))
        } else {
            Action::Collect
        }
    }
}
