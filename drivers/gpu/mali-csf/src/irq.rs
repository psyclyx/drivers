//! The three interrupt lines.
//!
//! Each has a handle for its top half: registers only, no memory, no lock.
//! It reads what happened, quiets the line and returns plain data for the
//! control context, which hands it to the matching `on_` method.
//!
//! # Who writes the masks
//!
//! A top half and the control context may run at the same time, so neither
//! may read, change and write a mask the other writes. A top half only ever
//! writes a fixed value that turns more off, and the control context always
//! writes the whole mask from its own knowledge. If both write at once, the
//! worst is an interrupt too many.

use crate::ctrl::Controller;
use crate::error::{Error, Fault as Broke, Result};
use crate::fault;
use crate::power::{Power, RESTING};
use crate::regs::{self, AsFaultStatus, GpuFaultStatus, GpuIrq, JobIrq, MmuIrq};
use crate::sched::{Groups, Seen};
use gpu::{Fault, Scope};
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio};

/// The line the firmware uses.
#[derive(Debug, Clone)]
pub struct JobIrqHandle<M> {
    regs: M,
}

impl<M: Mmio> JobIrqHandle<M> {
    /// Read and clear. `None` if the line is someone else's.
    ///
    /// What the bits point at is read later, by
    /// [`on_job_irq`](Controller::on_job_irq), and must be: news that comes
    /// between that reading and a clear that followed it would be lost.
    #[inline]
    #[must_use]
    pub fn take_irq(&self) -> Option<JobIrq> {
        let irq = self.regs.read(regs::JOB_IRQ_STATUS);
        if irq.raw() == 0 {
            return None;
        }
        self.regs.write(regs::JOB_IRQ_CLEAR, irq);
        Some(irq)
    }
}

/// Page faults as the slots reported them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PageFaults {
    /// The slots, a bit each.
    pub slots: u16,
    /// Cause, by slot.
    pub status: [AsFaultStatus; regs::MMU_AS_COUNT],
    /// Address, by slot.
    pub address: [u64; regs::MMU_AS_COUNT],
    /// The page table in use, by slot: it tells whose fault it is, should
    /// the slot change hands before anyone looks at this.
    pub root: [u64; regs::MMU_AS_COUNT],
}

/// The MMU's line.
#[derive(Debug, Clone)]
pub struct MmuIrqHandle<M> {
    regs: M,
}

impl<M: Mmio> MmuIrqHandle<M> {
    /// Read the faults, mask the line and clear it. The line stays masked
    /// until [`on_mmu_irq`](Controller::on_mmu_irq): a slot faults for as
    /// long as it is not shut.
    ///
    /// linux: `panthor_mmu_irq_handler()`
    #[inline]
    #[must_use]
    pub fn take_irq(&self) -> Option<PageFaults> {
        let irq = self.regs.read(regs::MMU_IRQ_STATUS);
        if irq.raw() == 0 {
            return None;
        }
        let mut out = PageFaults {
            slots: irq.get(MmuIrq::PAGE_FAULT) as u16,
            status: [AsFaultStatus(0); regs::MMU_AS_COUNT],
            address: [0; regs::MMU_AS_COUNT],
            root: [0; regs::MMU_AS_COUNT],
        };
        for n in 0..regs::MMU_AS_COUNT {
            if out.slots & 1 << n != 0 {
                let at = regs::MMU_AS_STRIDE;
                out.root[n] = self.regs.read(regs::AS_TRANSTAB.at(n, at));
                out.status[n] = self.regs.read(regs::AS_FAULTSTATUS.at(n, at));
                out.address[n] = self.regs.read(regs::AS_FAULTADDRESS.at(n, at));
            }
        }
        self.regs.write(regs::MMU_IRQ_MASK, MmuIrq(0));
        self.regs.write(regs::MMU_IRQ_CLEAR, irq);
        Some(out)
    }
}

/// What the GPU's own line said.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpuEvents {
    /// The bits.
    pub irq: GpuIrq,
    /// With `FAULT`: the cause.
    pub status: GpuFaultStatus,
    /// With `FAULT`: the address.
    pub address: u64,
    /// With `FAULT` from an address space slot: the page table in use.
    pub root: u64,
}

/// The line for bus faults, resets and flushes.
#[derive(Debug, Clone)]
pub struct GpuIrqHandle<M> {
    regs: M,
}

impl<M: Mmio> GpuIrqHandle<M> {
    /// Read, quiet the line, clear what is ours to clear.
    ///
    /// The end of a flush or a reset is masked, not cleared. Whoever waits
    /// for it looks at that bit. An embedder that wakes the driver's
    /// sleeping future from here makes those waits interrupt-driven.
    ///
    /// linux: kbase `kbase_gpu_interrupt()`, `kbase_clean_caches_done()`
    #[inline]
    #[must_use]
    pub fn take_irq(&self) -> Option<GpuEvents> {
        let irq = self.regs.read(regs::GPU_IRQ_STATUS);
        if irq.raw() == 0 {
            return None;
        }
        let mut out = GpuEvents {
            irq,
            status: GpuFaultStatus(0),
            address: 0,
            root: 0,
        };
        if irq.is_set(GpuIrq::FAULT) {
            out.status = self.regs.read(regs::GPU_FAULT_STATUS);
            out.address = self.regs.read(regs::GPU_FAULT_ADDR);
            let slot = out.status.get(GpuFaultStatus::JASID) as usize;
            if slot < regs::MMU_AS_COUNT {
                let table = regs::AS_TRANSTAB.at(slot, regs::MMU_AS_STRIDE);
                out.root = self.regs.read(table);
            }
        }
        let mask = if irq.is_set(GpuIrq::PROTM_FAULT) {
            GpuIrq(0)
        } else {
            RESTING
        };
        self.regs.write(regs::GPU_IRQ_MASK, mask);
        let theirs = GpuIrq(0)
            .with(GpuIrq::RESET_COMPLETED, 1)
            .with(GpuIrq::CLEAN_CACHES_COMPLETED, 1);
        self.regs
            .write(regs::GPU_IRQ_CLEAR, GpuIrq(irq.raw() & !theirs.raw()));
        Some(out)
    }
}

impl<M: Mmio + Clone, D: DmaBuffer, const N: usize, const Q: usize> Controller<M, D, N, Q> {
    /// The top half of the JOB line.
    pub fn job_irq_handle(&self) -> JobIrqHandle<M> {
        JobIrqHandle {
            regs: self.gpu.regs.clone(),
        }
    }
    /// The top half of the MMU line.
    pub fn mmu_irq_handle(&self) -> MmuIrqHandle<M> {
        MmuIrqHandle {
            regs: self.gpu.regs.clone(),
        }
    }
    /// The top half of the GPU line.
    pub fn gpu_irq_handle(&self) -> GpuIrqHandle<M> {
        GpuIrqHandle {
            regs: self.gpu.regs.clone(),
        }
    }
}

impl<M: Mmio, D: DmaBuffer, const N: usize, const Q: usize> Controller<M, D, N, Q> {
    /// The firmware has news.
    ///
    /// linux: kbase `kbase_csf_interrupt()`,
    /// `order_job_irq_clear_with_iface_mem_read()`
    pub fn on_job_irq<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        irq: JobIrq,
    ) -> Result<Seen> {
        if self.running().is_err() {
            // Late news of a GPU that has been put down or given up.
            return Ok(Seen::default());
        }
        if irq.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        // The top half's clear comes before every read of memory here.
        hal.fence(Fence::Full);
        let r = self.job_news(hal, groups, irq);
        r.map_err(|e| self.fail(hal, e))
    }
    fn job_news<H: Hal, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        irq: JobIrq,
    ) -> Result<Seen> {
        if irq.is_set(JobIrq::GLOBAL_IF) {
            self.sched.seen.idle |= self.fw.global_events()?;
        }
        for k in 0..N {
            if irq.raw() & 1 << k != 0 {
                self.slot_events(hal, groups, k)?;
            }
        }
        Ok(self.news())
    }

    /// Address spaces faulted. Their groups end at the next tick. Each
    /// fault is reported by [`space_fault`](Self::space_fault).
    pub fn on_mmu_irq<H: Diag, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        irq: &PageFaults,
    ) -> Result<Seen> {
        if self.running().is_err() {
            return Ok(Seen::default());
        }
        let mut seen = Seen::default();
        for n in 0..regs::MMU_AS_COUNT {
            if irq.slots & 1 << n == 0 {
                continue;
            }
            let (status, va) = (irq.status[n], irq.address[n]);
            if status.is_all_ones() {
                return Err(self.fail(hal, Error::Gone));
            }
            let access = fault::access(status.get(AsFaultStatus::ACCESS_TYPE));
            let code = status.get(AsFaultStatus::EXCEPTION_TYPE) as u8;
            let fault = Fault {
                cause: fault::cause(code, va, access),
                scope: Scope::Space,
                code: status.raw().into(),
            };
            seen = seen.or(self.space_faulted(hal, groups, (n as u8, irq.root[n]), fault)?);
        }
        self.mmu.rearm();
        Ok(seen)
    }

    fn space_faulted<H: Diag, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        (slot, root): (u8, u64),
        fault: Fault,
    ) -> Result<Seen> {
        if slot == crate::mmu::MCU {
            // linux: kbase kbase_mmu_report_mcu_as_fault_and_reset()
            return Err(self.fail(hal, Broke::Bus(fault.code as u32).into()));
        }
        if let Some(id) = self.mmu.faulted(slot, root, fault) {
            groups.fail_space(id, fault);
        }
        Ok(Seen {
            tick: true,
            ..Seen::default()
        })
    }

    /// The next fault of an address space, by its id. Give it to
    /// [`Space::fail`](crate::mmu::Space::fail).
    pub fn space_fault(&mut self) -> Option<(u64, Fault)> {
        self.mmu.report()
    }

    /// Bus faults, and the ends of flushes and resets, which need nothing
    /// more here.
    ///
    /// linux: kbase `kbase_report_gpu_fault()`
    pub fn on_gpu_irq<H: Diag, const G: usize>(
        &mut self,
        hal: &H,
        groups: &mut Groups<D, Q, G>,
        irq: &GpuEvents,
    ) -> Result<Seen> {
        if self.running().is_err() || self.gpu.power() < Power::L2 {
            return Ok(Seen::default());
        }
        if irq.irq.is_all_ones() {
            return Err(self.fail(hal, Error::Gone));
        }
        if irq.irq.is_set(GpuIrq::PROTM_FAULT) {
            return Err(self.fail(hal, Self::protected()));
        }
        if !irq.irq.is_set(GpuIrq::FAULT) {
            return Ok(Seen::default());
        }
        let status = irq.status;
        let slot = status.get(GpuFaultStatus::JASID) as u8;
        self.gpu.clear_fault();
        if !status.is_set(GpuFaultStatus::JASID_VALID) || slot == crate::mmu::MCU {
            return Err(self.fail(hal, Broke::Bus(status.raw()).into()));
        }
        let access = fault::access(status.get(GpuFaultStatus::ACCESS_TYPE));
        let code = status.get(GpuFaultStatus::EXCEPTION_TYPE) as u8;
        let fault = Fault {
            cause: fault::cause(code, irq.address, access),
            scope: Scope::Space,
            code: status.raw().into(),
        };
        self.space_faulted(hal, groups, (slot, irq.root), fault)
    }
}
