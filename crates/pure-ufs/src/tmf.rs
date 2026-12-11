//! UTP Task Management: the UTMRL (UFSHCI §5.4, §7.3; Linux
//! `__ufshcd_issue_tm_cmd()`, `ufshcd_tmc_handler()`,
//! `ufshcd_clear_tm_cmd()`, `ufshcd_utmrl_clear()`).
//!
//! A [`TaskList`] is up to eight 80-byte UTMRDs (1 KiB aligned), the slot
//! mask, and a register handle for `UTMRLDBR`/`UTMRLCLR`. Issue and poll
//! are synchronous; the bounded wait is
//! [`Controller::task_management`](crate::ctrl::Controller::task_management).

use pure_hw::{BusAddr, DmaBuffer, DmaBytes, Fence, Hal, Mmio, wait::wait_for};

use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, Wait};
use crate::quirks::Quirks;
use crate::regs::{REG_UTP_TASK_REQ_DOOR_BELL, REG_UTP_TASK_REQ_LIST_CLEAR};
use crate::wire::upiu::{TaskRequest, TaskResponse};
use crate::wire::utrd::{LIST_ALIGN, UTMRD_SIZE, read_utmrd, utmrd};

/// The UTP Task Management Request List.
pub struct TaskList<H: Hal> {
    mmio: H::Mmio,
    utmrl: H::Dma,
    nutmrs: u8,
    quirks: Quirks,
    /// Slots whose doorbell bit was written and not yet consumed
    /// (`hba->outstanding_tasks`).
    outstanding: u8,
    running: bool,
}

impl<H: Hal> TaskList<H> {
    /// Bytes of UTMRL memory for `nutmrs` slots.
    #[inline]
    #[must_use]
    pub const fn bytes(nutmrs: u8) -> usize {
        nutmrs as usize * UTMRD_SIZE
    }

    /// Assemble over `utmrl` (1 KiB aligned, [`bytes`](Self::bytes) long).
    /// `nutmrs` is [`Controller::nutmrs`](crate::ctrl::Controller::nutmrs).
    pub fn new(nutmrs: u8, quirks: Quirks, mmio: H::Mmio, utmrl: H::Dma) -> Result<Self, Invalid> {
        if nutmrs == 0 || nutmrs > 8 {
            return Err(Invalid::Depth {
                depth: u32::from(nutmrs),
                max: 8,
            });
        }
        if utmrl.len() < Self::bytes(nutmrs) {
            return Err(Invalid::BufferTooSmall {
                need: Self::bytes(nutmrs),
                have: utmrl.len(),
            });
        }
        if !utmrl.bus_addr().is_aligned(LIST_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: LIST_ALIGN });
        }
        Ok(Self {
            mmio,
            utmrl,
            nutmrs,
            quirks,
            outstanding: 0,
            running: false,
        })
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
    pub const fn outstanding(&self) -> u8 {
        self.outstanding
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
    pub fn buffer(&self) -> &H::Dma {
        &self.utmrl
    }

    /// Write `req` into the lowest free slot with that slot as its task
    /// tag and ring the doorbell. Returns the slot.
    pub fn issue(&mut self, hal: &H, mut req: TaskRequest) -> Result<u8, Error> {
        if !self.running {
            return Err(Error::Issue(crate::error::IssueError::NotRunning));
        }
        let mask = ((1u32 << self.nutmrs) - 1) as u8;
        let free = !self.outstanding & mask;
        if free == 0 {
            return Err(Error::Busy);
        }
        let slot = free.trailing_zeros() as u8;
        req.task_tag = slot;
        let off = slot as usize * UTMRD_SIZE;
        self.utmrl.write_bytes(off, &utmrd(&req));
        self.utmrl.sync_for_device(off, UTMRD_SIZE);
        self.outstanding |= 1 << slot;
        hal.fence(Fence::DmaWrite);
        self.mmio.write(REG_UTP_TASK_REQ_DOOR_BELL, 1 << slot);
        Ok(slot)
    }

    /// Slots the controller has finished (`ufshcd_tmc_handler()`:
    /// `outstanding_tasks & ~UTMRLDBR`).
    #[inline]
    #[must_use]
    pub fn done_mask(&self) -> u8 {
        if self.outstanding == 0 {
            return 0;
        }
        self.outstanding & !(self.mmio.read(REG_UTP_TASK_REQ_DOOR_BELL) as u8)
    }

    /// If `slot` is done, consume it: `(OCS, response)`.
    pub fn take(&mut self, hal: &H, slot: u8) -> Option<(u8, TaskResponse)> {
        if slot >= 8 || self.done_mask() & (1 << slot) == 0 {
            return None;
        }
        hal.fence(Fence::DmaRead);
        let off = slot as usize * UTMRD_SIZE;
        self.utmrl.sync_for_cpu(off, UTMRD_SIZE);
        let r = read_utmrd(&DmaBytes(&self.utmrl), off);
        self.outstanding &= !(1 << slot);
        Some(r)
    }

    /// Clear `slot` from the controller (`ufshcd_clear_tm_cmd()`: write
    /// `UTMRLCLR`, wait up to 1 s for the doorbell bit) and forget it.
    pub async fn clear(&mut self, hal: &H, timeouts: &Timeouts, slot: u8) -> Result<(), Error> {
        if slot >= 8 || self.outstanding & (1 << slot) == 0 {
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
        let r = wait_for(hal, timeouts.clear_cmd, timeouts.clear_cmd_poll, || {
            let d = mmio.read(REG_UTP_TASK_REQ_DOOR_BELL);
            if d == u32::MAX {
                return Some(Err(Error::ControllerGone));
            }
            (d & mask == 0).then_some(Ok(()))
        })
        .await;
        self.outstanding &= !(1 << slot);
        match r {
            Ok(r) => r,
            Err(t) => Err(Error::Timeout {
                waiting_for: Wait::ClearTask { slot },
                timeout: t,
            }),
        }
    }

    /// Forget every outstanding slot (after a controller reset).
    pub fn abort_all(&mut self) -> u8 {
        core::mem::take(&mut self.outstanding)
    }
}
