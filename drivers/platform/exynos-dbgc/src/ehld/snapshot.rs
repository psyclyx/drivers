//! Snapshot header. Linux debug-snapshot-utils.c dbg_snapshot_set_core_pmu_val,
//! dbg_snapshot_set_core_ehld_stat, debug-snapshot-def.h and exynos-ehld.h.
use super::counter_error;
use crate::{Error, Invalid, Result, plugins::Cause};
use hw::{Mmio, Reg};
use perf::Pinned;

hw::regs! {
    /// ELD words within the uncached debug snapshot header.
    pub map HEADER {
        /// Instruction count or power state.
        CORE_PMU_VAL: u32 = 0x440, array(16, 4), unordered;
        /// Firmware lockup classification.
        CORE_EHLD_STAT: u32 = 0x480, array(16, 4), unordered;
    }
}
/// CPU slots before the next snapshot field.
pub const CPUS: usize = 16;
/// Entering CPU low power.
pub const PM_PREPARE: u32 = 0xc1;
/// No active instruction counter.
pub const PM: u32 = 0xc2;
/// Returning from system suspend.
pub const PM_POST: u32 = 0xc3;
/// Report was consumed by the host.
pub const HANDLED: u32 = 0x80;

/// First observation after CPU resume uses a clock-derived offset.
/// Linux exynos_ehld_value_raw_update.
#[inline]
#[must_use]
pub const fn shifted(raw: u64, offset: u32) -> u32 {
    (raw as u32).wrapping_add(offset)
}

/// Decode one fresh firmware report. Unknown reports are still marked
/// handled and returned with their raw value.
#[inline]
#[must_use]
pub const fn classify(value: u32) -> Option<Status> {
    if value == 0 || value & HANDLED != 0 {
        return None;
    }
    let cause = match value {
        1 => Some(Cause::Warning),
        2 => Some(Cause::Software),
        3 => Some(Cause::Hardware),
        _ => None,
    };
    Some(Status { cause, raw: value })
}
/// One snapshot word before acknowledgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Decoded severity, when recognized.
    pub cause: Option<Cause>,
    /// Original flags and error code.
    pub raw: u32,
}
#[derive(Clone)]
pub(super) struct Slot<M> {
    header: M,
    progress: Reg<u32>,
    status: Reg<u32>,
}
impl<M: Mmio> Slot<M> {
    pub(super) fn new(header: M, cpu: u8) -> Result<Self> {
        let i = usize::from(cpu);
        if i >= CPUS {
            return Err(Invalid::Cpu.into());
        }
        Ok(Self {
            header,
            progress: CORE_PMU_VAL.at(i, 4),
            status: CORE_EHLD_STAT.at(i, 4),
        })
    }
    #[inline]
    fn status(&self) -> Result<u32> {
        let v = self.header.read(self.status);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(v)
    }
    #[inline]
    pub(super) fn publish(&self, value: u32) -> Result<()> {
        // All ones can be a real counter. Check presence via the status word.
        self.status()?;
        self.header.write(self.progress, value);
        Ok(())
    }
}
/// IRQ or periodic reader for one eligible CPU. Assign one consumer.
#[derive(Clone)]
pub struct IrqHandle<M>(pub(super) Slot<M>);
impl<M: Mmio> IrqHandle<M> {
    /// Capture and mark an unhandled status. No report is delivered twice.
    /// Linux exynos_ehld_do_policy.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Status>> {
        let raw = self.0.status()?;
        if let Some(status) = classify(raw) {
            self.0.header.write(self.0.status, raw | HANDLED);
            Ok(Some(status))
        } else {
            Ok(None)
        }
    }
}

/// Per-CPU progress publisher. Do not use after the counter is detached.
/// Serialize sampling with local idle notifications.
pub struct Sampler<M, I> {
    slot: Slot<M>,
    id: I,
    index: u8,
    offset: u32,
    asleep: bool,
}
impl<M: Mmio, I: Copy + Eq> Sampler<M, I> {
    pub(super) fn new(slot: Slot<M>, id: I, index: u8) -> Self {
        Self {
            slot,
            id,
            index,
            offset: 0,
            asleep: false,
        }
    }
    /// Publish one live PMU sample. Linux exynos_ehld_value_raw_update.
    #[inline]
    pub fn tick(&self, p: &(impl Pinned<Id = I> + ?Sized)) -> Result<u32> {
        if self.asleep {
            return Err(Invalid::State.into());
        }
        let v = p.physical(self.id).map_err(counter_error)?;
        if v.index != self.index {
            return Err(Invalid::Counter.into());
        }
        let word = shifted(v.raw, self.offset);
        self.slot.publish(word)?;
        Ok(word)
    }
    /// Notify firmware before losing CPU state.
    pub fn idle(&mut self) -> Result<()> {
        if self.asleep {
            return Err(Invalid::State.into());
        }
        self.slot.publish(PM_PREPARE)?;
        self.asleep = true;
        Ok(())
    }
    /// The local counter has stopped. Discontinue ticks until wakeup.
    pub fn inactive(&mut self) -> Result<()> {
        self.slot.publish(PM)?;
        self.asleep = true;
        Ok(())
    }
    /// Resume or abort idle. Use a fresh per-CPU clock reading so the
    /// firmware observes progress even when the PMU has been reset.
    pub fn wake(&mut self, cpu_clock_ns: u64) -> Result<()> {
        if !self.asleep {
            return Err(Invalid::State.into());
        }
        let offset = cpu_clock_ns as u32;
        self.slot.publish(offset)?;
        self.offset = offset;
        self.asleep = false;
        Ok(())
    }
}
