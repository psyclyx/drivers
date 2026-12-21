//! UTP Task Management: the UTMRL (UFSHCI §5.4, §7.3; Linux
//! `__ufshcd_issue_tm_cmd()`, `ufshcd_tmc_handler()`,
//! `ufshcd_clear_tm_cmd()`, `ufshcd_utmrl_clear()`).
//!
//! A [`TaskList`] is up to eight 80-byte UTMRDs (1 KiB aligned), the slot
//! set, and a register handle for `UTMRLDBR`/`UTMRLCLR`. Issue and poll
//! are synchronous; the bounded wait is
//! [`Controller::task_management`](crate::ctrl::Controller::task_management).

use hw::tags::TagSet;
use hw::{Barrier, BusAddr, Diag, DmaBuffer, DmaBytes, Fence, Mmio, Sleep, wait};

use crate::ctrl::Timeouts;
use crate::error::{Error, Fault, Invalid, IssueError, Wait};
use crate::quirks::Quirks;
use crate::regs::{REG_UTP_TASK_REQ_DOOR_BELL, REG_UTP_TASK_REQ_LIST_CLEAR};
use crate::wire::upiu::{TaskRequest, TaskResponse};
use crate::wire::utrd::{LIST_ALIGN, UTMRD_SIZE, read_utmrd, utmrd};

/// The UTP Task Management Request List.
pub struct TaskList<M, D> {
    mmio: M,
    // Exynos requires the task type before each UTMRL doorbell.
    nexus: Option<M>,
    utmrl: D,
    quirks: Quirks,
    /// Slots whose doorbell bit was written and not yet consumed
    /// (`hba->outstanding_tasks`).
    slots: TagSet<u8>,
    running: bool,
}

/// Bytes of UTMRL memory for `nutmrs` slots.
#[inline]
#[must_use]
pub const fn utmrl_bytes(nutmrs: u8) -> usize {
    nutmrs as usize * UTMRD_SIZE
}

impl<M: Mmio, D: DmaBuffer> TaskList<M, D> {
    /// Assemble over `utmrl` (1 KiB aligned, [`utmrl_bytes`] long).
    /// `nutmrs` is [`Controller::nutmrs`](crate::ctrl::Controller::nutmrs).
    pub fn new(nutmrs: u8, quirks: Quirks, mmio: M, utmrl: D) -> Result<Self, Invalid> {
        Self::attach(nutmrs, quirks, mmio, None, utmrl)
    }

    /// Exynos variant with independent standard and vendor HCI mappings.
    /// The latter is used only for `HCI_UTMRL_NEXUS_TYPE`.
    pub fn new_exynos(
        nutmrs: u8,
        quirks: Quirks,
        mmio: M,
        hci: M,
        utmrl: D,
    ) -> Result<Self, Invalid> {
        Self::attach(nutmrs, quirks, mmio, Some(hci), utmrl)
    }

    fn attach(
        nutmrs: u8,
        quirks: Quirks,
        mmio: M,
        nexus: Option<M>,
        utmrl: D,
    ) -> Result<Self, Invalid> {
        if nexus.is_some() != quirks.contains(Quirks::EXYNOS) {
            return Err(Invalid::Nexus);
        }
        if nutmrs == 0 || nutmrs > 8 {
            return Err(Invalid::Depth {
                depth: u32::from(nutmrs),
                max: 8,
            });
        }
        if utmrl.len() < utmrl_bytes(nutmrs) {
            return Err(Invalid::BufferTooSmall {
                need: utmrl_bytes(nutmrs),
                have: utmrl.len(),
            });
        }
        if !utmrl.bus_addr().is_aligned(LIST_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: LIST_ALIGN });
        }
        Ok(Self {
            mmio,
            nexus,
            utmrl,
            quirks,
            slots: TagSet::with_count(u32::from(nutmrs)),
            running: false,
        })
    }

    pub(crate) const fn has_nexus(&self) -> bool {
        self.nexus.is_some()
    }

    /// Bus address of the UTMRL (`UTMRLBA`).
    #[inline]
    #[must_use]
    pub fn utmrl_addr(&self) -> BusAddr {
        self.utmrl.bus_addr()
    }
    /// Slots outstanding.
    #[inline(always)]
    #[must_use]
    pub fn outstanding(&self) -> u8 {
        self.slots.reserved()
    }
    /// Is the list running (`UTMRLRSR`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running
    }
    pub(crate) fn set_running(&mut self, on: bool) {
        self.running = on;
    }
    /// The UTMRL buffer.
    pub fn buffer(&self) -> &D {
        &self.utmrl
    }
    /// The UTMRL memory back (after the controller was stopped).
    pub fn into_buffer(self) -> D {
        self.utmrl
    }

    /// Write `req` into the lowest free slot with that slot as its task
    /// tag and ring the doorbell. Returns the slot.
    pub fn issue<B: Barrier + ?Sized>(&mut self, b: &B, mut req: TaskRequest) -> Result<u8, Error> {
        if !self.running {
            return Err(IssueError::NotRunning.into());
        }
        let slot = self.slots.reserve().ok_or(Fault::Busy)?;
        if let Some(hci) = &self.nexus {
            // linux: exynos_ufs_set_nexus_t_task_mgmt(). Only this queue
            // writes the register, even when several tasks are pending.
            use crate::exynos::regs::HCI_UTMRL_NEXUS_TYPE as NEXUS;
            let old = hci.read(NEXUS);
            if old == u32::MAX
                && self
                    .mmio
                    .read(crate::regs::REG_CONTROLLER_STATUS)
                    .is_all_ones()
            {
                self.slots.release(slot);
                return Err(Error::Gone);
            }
            hci.write(NEXUS, crate::exynos::task_nexus(old, slot, req.function));
            b.fence(Fence::Full);
        }
        req.task_tag = slot;
        let off = slot as usize * UTMRD_SIZE;
        self.utmrl.write_bytes(off, &utmrd(&req));
        self.utmrl.sync_for_device(off, UTMRD_SIZE);
        b.fence(Fence::DmaWrite);
        self.mmio.write(REG_UTP_TASK_REQ_DOOR_BELL, 1 << slot);
        Ok(slot)
    }

    /// Slots the controller has finished (`ufshcd_tmc_handler()`:
    /// `outstanding_tasks & ~UTMRLDBR`).
    #[inline]
    #[must_use]
    pub fn done_mask(&self) -> u8 {
        let out = self.slots.reserved();
        if out == 0 {
            return 0;
        }
        out & !(self.mmio.read(REG_UTP_TASK_REQ_DOOR_BELL) as u8)
    }

    /// If `slot` is done, consume it: `(OCS, response)`.
    pub fn take<B: Barrier + ?Sized>(&mut self, b: &B, slot: u8) -> Option<(u8, TaskResponse)> {
        if slot >= 8 || self.done_mask() & (1 << slot) == 0 {
            return None;
        }
        b.fence(Fence::DmaRead);
        let off = slot as usize * UTMRD_SIZE;
        self.utmrl.sync_for_cpu(off, UTMRD_SIZE);
        let r = read_utmrd(&DmaBytes(&self.utmrl), off);
        self.slots.release(slot);
        Some(r)
    }

    /// Clear `slot` from the controller (`ufshcd_clear_tm_cmd()`: write
    /// `UTMRLCLR`, wait up to 1 s for the doorbell bit) and forget it.
    pub async fn clear<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        slot: u8,
    ) -> Result<(), Error> {
        if slot >= 8 || !self.slots.is_reserved(slot) {
            return Ok(());
        }
        let mask = 1u32 << slot;
        let v = if self.quirks.contains(Quirks::BROKEN_REQ_LIST_CLR) {
            mask
        } else {
            !mask
        };
        self.mmio.write(REG_UTP_TASK_REQ_LIST_CLEAR, v);
        let mmio = &self.mmio;
        let r = wait::until(hal, Wait::ClearTask { slot }, timeouts.clear_cmd, || {
            let d = mmio.read(REG_UTP_TASK_REQ_DOOR_BELL);
            if d == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (d & mask == 0).then_some(Ok(()))
        })
        .await;
        r??;
        self.slots.release(slot);
        Ok(())
    }

    /// Forget every outstanding slot (after a controller reset).
    pub fn abort_all(&mut self) -> u8 {
        self.slots.take_all()
    }
}
