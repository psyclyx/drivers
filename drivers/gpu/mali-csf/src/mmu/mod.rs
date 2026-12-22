//! Address spaces of the GPU.
//!
//! [`Mmu`] owns the hardware: a few slots, of which slot 0 is the
//! firmware's, and one command at a time on each. A [`Space`] is the
//! caller's. It sits in a slot while groups in it run, and stays there
//! afterwards until someone else needs the slot.
//!
//! # Changing a space that is in a slot
//!
//! *Adding* to it: write the entries, `LOCK` the range, `FLUSH_PT`. The new
//! pages are in no GPU cache, but a failed translation may be remembered.
//!
//! *Removing* from it is one uninterruptible exchange with the hardware:
//!
//! 1. `LOCK` the range. Accesses to it stall.
//! 2. Clear the entries.
//! 3. Flush L2 and the load/store caches, so that what the GPU wrote there
//!    reaches the pages while they are still its own.
//! 4. Wait for shader cores to finish power transitions.
//! 5. `FLUSH_PT` drops the translations and lets go of the range.
//!
//! `FLUSH_MEM` would do 3 to 5 at once and hangs on this chip
//! (GPU2019_3901). If the future is dropped midway, the range stays locked
//! and the `Mmu` remembers it. Every later call first runs 3 to 5 again, so
//! a retry is always safe, and so is a reset.
//!
//! linux: `panthor_vm_lock_region()`, `panthor_vm_unlock_region()`; kbase
//! `kbase_mmu_hw_do_flush()`, `apply_hw_issue_GPU2019_3901_wa()`,
//! `mmu_flush_invalidate_insert_pages()`

pub mod encode;
mod space;
pub use encode::{Attributes, MemoryType};
pub use space::Space;
pub(crate) use space::SpaceKey;

use crate::chip::Chip;
use crate::config::Timeouts;
use crate::error::{Error, Invalid, Result, Wait};
use crate::power::{Gpu, Power};
use crate::regs::{self, AsLockaddr, AsStatus, AsTranscfg, MmuIrq, adrmode, as_command};
use crate::slots::{Acquire, Slot, Slots};
use gpu::Fault;
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, wait};
use iommu::arm::tree::Extent;

const STRIDE: usize = regs::MMU_AS_STRIDE;
/// The firmware's slot, and the id of its space.
pub(crate) const MCU: u8 = 0;

/// A change in progress: `region` is locked, or about to be.
#[derive(Debug, Clone, Copy)]
struct Edit {
    slot: u8,
    region: AsLockaddr,
    /// Did it take pages away?
    removal: bool,
}

/// The address space slots.
#[derive(Debug)]
pub struct Mmu<M> {
    regs: M,
    t: Timeouts,
    slots: Slots<{ regs::MMU_AS_COUNT }>,
    /// Slots whose faults should interrupt.
    enabled: u16,
    /// Slots that faulted and still translate.
    faulted: u16,
    /// The table each slot was last pointed at.
    roots: [u64; regs::MMU_AS_COUNT],
    /// Faults the caller has not heard of, by slot.
    news: [Option<(u64, Fault)>; regs::MMU_AS_COUNT],
    edit: Option<Edit>,
    next_id: u64,
    transcfg: AsTranscfg,
    /// Slots a caller can get, the firmware's not counted.
    present: u32,
}

impl<M: Mmio> Mmu<M> {
    pub(crate) fn new(regs: M, t: &Timeouts) -> Self {
        Self {
            regs,
            t: *t,
            slots: Slots::new(0),
            enabled: 0,
            faulted: 0,
            roots: [0; regs::MMU_AS_COUNT],
            news: [None; regs::MMU_AS_COUNT],
            edit: None,
            next_id: 1,
            transcfg: AsTranscfg(0),
            present: 0,
        }
    }

    /// Take the slot count and address width from the chip.
    pub(crate) fn adopt(&mut self, chip: &Chip) -> Result<()> {
        let cfg = encode::transcfg(chip.va_bits)
            .ok_or(crate::Unsupported::AddressWidth(chip.va_bits.into()))?;
        let present = chip.spaces & 0xfffe;
        if self.present != present {
            self.slots = Slots::new(present);
            self.present = present;
        }
        self.transcfg = AsTranscfg(cfg);
        Ok(())
    }

    /// How many spaces can be in use at the same moment.
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.slots.count()
    }

    /// The hardware has forgotten everything: reset or power loss.
    pub(crate) fn forget(&mut self) {
        self.slots.reset();
        self.enabled = 0;
        self.faulted = 0;
        self.edit = None;
    }

    /// Make a space over the caller's table pages.
    pub(crate) fn create<D: DmaBuffer, const C: usize>(
        &mut self,
        chunk: D,
        chip: &Chip,
    ) -> core::result::Result<Space<D, C>, (Error, D)> {
        let space = Space::new(chunk, self.next_id, chip)?;
        self.next_id += 1;
        Ok(space)
    }
    /// The firmware's space, which is only ever in slot 0.
    pub(crate) fn create_mcu<D: DmaBuffer, const C: usize>(
        chunk: D,
        chip: &Chip,
    ) -> core::result::Result<Space<D, C>, (Error, D)> {
        Space::new(chunk, u64::from(MCU), chip)
    }

    // ---- one slot ----------------------------------------------------------

    /// linux: `mmu_hw_wait_ready()`
    async fn idle<H: Sleep + Diag>(&self, hal: &H, slot: u8) -> Result<()> {
        wait::bit(
            hal,
            Wait::AsCommand,
            &self.regs,
            regs::AS_STATUS.at(slot.into(), STRIDE),
            AsStatus::AS_ACTIVE,
            false,
            self.t.as_command,
        )
        .await?;
        Ok(())
    }

    /// Run one command. The fence puts the table entries in memory before
    /// the hardware is told to look.
    ///
    /// linux: `as_send_cmd_and_wait()`
    async fn command<H: Hal>(&self, hal: &H, slot: u8, command: u32) -> Result<()> {
        self.idle(hal, slot).await?;
        hal.fence(Fence::DmaWrite);
        self.regs
            .write(regs::AS_COMMAND.at(slot.into(), STRIDE), command);
        self.idle(hal, slot).await
    }

    fn write_mask(&self) {
        self.regs
            .write(regs::MMU_IRQ_MASK, MmuIrq(self.enabled.into()));
    }

    /// Point a slot at a table. linux: `panthor_mmu_as_enable()`
    pub(crate) async fn enable<H: Hal>(&mut self, hal: &H, slot: u8, root: u64) -> Result<()> {
        // A fault left over from the last owner is not this one's.
        self.regs.write(regs::MMU_IRQ_CLEAR, MmuIrq(1 << slot));
        self.faulted &= !(1 << slot);
        self.enabled |= 1 << slot;
        self.write_mask();
        self.roots[usize::from(slot)] = root;
        self.program(slot, root, encode::MEMATTR, self.transcfg);
        self.command(hal, slot, as_command::UPDATE).await
    }

    fn program(&self, slot: u8, root: u64, memattr: u64, cfg: AsTranscfg) {
        let n = usize::from(slot);
        self.regs.write(regs::AS_TRANSTAB.at(n, STRIDE), root);
        self.regs.write(regs::AS_MEMATTR.at(n, STRIDE), memattr);
        self.regs.write(regs::AS_TRANSCFG.at(n, STRIDE), cfg);
    }

    /// Make every access through a slot fault, then empty the caches of
    /// what came through it. Only after that may its pages be reused.
    ///
    /// linux: `panthor_mmu_as_disable()`
    async fn disable<H: Hal>(&mut self, hal: &H, gpu: &mut Gpu<M>, slot: u8) -> Result<()> {
        self.enabled &= !(1 << slot);
        self.write_mask();
        self.close(hal, slot).await?;
        gpu.flush(hal).await?;
        self.faulted &= !(1 << slot);
        Ok(())
    }

    async fn close<H: Hal>(&self, hal: &H, slot: u8) -> Result<()> {
        let nothing = AsTranscfg(0).with(AsTranscfg::ADRMODE, adrmode::UNMAPPED);
        self.program(slot, 0, 0, nothing);
        self.command(hal, slot, as_command::UPDATE).await
    }

    /// Point no caller's slot at anything, before a rest. The caller flushes.
    /// If the rails stay on, the slots would otherwise still know tables that
    /// may be gone when the GPU wakes up. The firmware's slot stays as it is:
    /// its tables cannot go away, and it is only halted.
    ///
    /// linux: `panthor_mmu_suspend()`
    pub(crate) async fn shut<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.enabled = 0;
        self.write_mask();
        for slot in 0..regs::MMU_AS_COUNT as u8 {
            if self.present & 1 << slot != 0 {
                self.close(hal, slot).await?;
            }
        }
        Ok(())
    }

    // ---- residency -----------------------------------------------------------

    /// Bring a space into a slot, putting out the least recently used one
    /// if need be. `None` while groups run in all of them.
    ///
    /// linux: `panthor_vm_active()`
    pub(crate) async fn bind<H: Hal>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        key: SpaceKey,
    ) -> Result<Option<Slot>> {
        self.finish_edit(hal, gpu).await?;
        loop {
            match self.slots.acquire(key.id) {
                Acquire::Hit(slot) => return Ok(Some(slot)),
                Acquire::Vacant(slot) => {
                    self.enable(hal, slot.index(), key.root).await?;
                    if self.slots.programmed(slot) {
                        return Ok(Some(slot));
                    }
                }
                Acquire::Evict(slot) => {
                    self.disable(hal, gpu, slot.index()).await?;
                    if !self.slots.vacated(slot) {
                        return Err(Invalid::State.into());
                    }
                }
                Acquire::Busy => return Ok(None),
            }
        }
    }

    /// A group starts to run through `slot`.
    pub(crate) fn pin(&mut self, slot: Slot) -> bool {
        self.slots.pin(slot)
    }
    /// It has stopped. The space stays for the next one. A slot that
    /// faulted meanwhile has already been taken away, which is fine.
    pub(crate) fn unpin(&mut self, slot: Slot) {
        let _was_live = self.slots.unpin(slot);
    }

    /// Take a space out of its slot, if it is in one. Nothing of it is
    /// cached afterwards.
    pub(crate) async fn evict<H: Hal>(&mut self, hal: &H, gpu: &mut Gpu<M>, id: u64) -> Result<()> {
        self.finish_edit(hal, gpu).await?;
        while let Some(slot) = self.slots.held_by(id) {
            if self.slots.pins(slot) != 0 {
                return Err(Invalid::SpaceBusy.into());
            }
            if !self.slots.retire(slot) {
                return Err(Invalid::State.into());
            }
            self.disable(hal, gpu, slot.index()).await?;
            if !self.slots.vacated(slot) {
                return Err(Invalid::State.into());
            }
        }
        Ok(())
    }

    // ---- faults --------------------------------------------------------------

    /// A slot faulted. Its space cannot be acquired again, and
    /// [`stop_faulted`](Self::stop_faulted) will shut it. Returns whose it
    /// was.
    ///
    /// `root` is the table the slot used at the time. The slot may have
    /// changed hands since, and its new owner has done nothing wrong. The
    /// old one is off its slot, and will fault again if it still would.
    pub(crate) fn faulted(&mut self, slot: u8, root: u64, fault: Fault) -> Option<u64> {
        let (owner, slot) = self.slots.owner(slot)?;
        if self.roots[usize::from(slot.index())] != root {
            return None;
        }
        self.news[usize::from(slot.index())] = Some((owner, fault));
        self.faulted |= 1 << slot.index();
        self.enabled &= !(1 << slot.index());
        self.slots.retire(slot).then_some(owner)
    }
    /// The next fault nobody has heard of, with the id of its space.
    pub(crate) fn report(&mut self) -> Option<(u64, Fault)> {
        self.news.iter_mut().find_map(Option::take)
    }
    /// Enable the interrupt again for every slot that should have it. The
    /// top half turned all of them off.
    pub(crate) fn rearm(&self) {
        self.write_mask();
    }
    /// Shut the slots that faulted, which makes the work in them fail
    /// instead of hanging. They are not given to anyone else here: the
    /// firmware still runs groups through them until those are terminated.
    pub(crate) async fn stop_faulted<H: Hal>(&mut self, hal: &H, gpu: &mut Gpu<M>) -> Result<()> {
        self.finish_edit(hal, gpu).await?;
        while self.faulted != 0 {
            let slot = self.faulted.trailing_zeros() as u8;
            self.disable(hal, gpu, slot).await?;
        }
        Ok(())
    }

    // ---- edits ---------------------------------------------------------------

    /// The slot a space's translations may be cached under, if any.
    fn resident(&self, id: u64) -> Option<u8> {
        if id == u64::from(MCU) {
            return (self.enabled & 1 << MCU != 0).then_some(MCU);
        }
        self.slots.held_by(id).map(Slot::index)
    }

    /// Step 1, if the space is in a slot.
    async fn lock<H: Hal>(
        &mut self,
        hal: &H,
        id: u64,
        va: u64,
        len: u64,
        removal: bool,
    ) -> Result<()> {
        let Some(slot) = self.resident(id) else {
            return Ok(());
        };
        let region = AsLockaddr(encode::lock_region(va, len).ok_or(Invalid::State)?);
        self.edit = Some(Edit {
            slot,
            region,
            removal,
        });
        self.idle(hal, slot).await?;
        self.regs
            .write(regs::AS_LOCKADDR.at(slot.into(), STRIDE), region);
        self.command(hal, slot, as_command::LOCK).await
    }

    /// Steps 3 to 5, if a change is open.
    async fn finish_edit<H: Hal>(&mut self, hal: &H, gpu: &mut Gpu<M>) -> Result<()> {
        let Some(edit) = self.edit else {
            return Ok(());
        };
        if edit.removal {
            gpu.flush(hal).await?;
        }
        gpu.cores_settled(hal).await?;
        // Again, because a dropped future may not have got that far.
        self.idle(hal, edit.slot).await?;
        self.regs
            .write(regs::AS_LOCKADDR.at(edit.slot.into(), STRIDE), edit.region);
        self.command(hal, edit.slot, as_command::FLUSH_PT).await?;
        self.edit = None;
        Ok(())
    }

    /// Map `backing` at `va`. Refused with nothing changed when any of the
    /// range is mapped or table pages run short.
    ///
    /// If the future is dropped the range may or may not be mapped: unmap
    /// it, which tolerates both.
    pub(crate) async fn map<H: Hal, D: DmaBuffer, const C: usize>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        space: &mut Space<D, C>,
        va: u64,
        backing: impl Iterator<Item = Extent> + Clone,
        attributes: Attributes,
    ) -> Result<()> {
        self.finish_edit(hal, gpu).await?;
        space.settle();
        let len = backing.clone().map(|e| e.len).sum();
        space.write(hal, va, backing, attributes)?;
        self.lock(hal, space.id(), va, len, false).await?;
        self.finish_edit(hal, gpu).await
    }

    /// Unmap whatever `va..va + len` maps. When this returns `Ok`, the GPU
    /// neither reads nor writes the pages any more and they may be reused.
    /// If it fails or is dropped, they may not: call it again, or reset.
    pub(crate) async fn unmap<H: Hal, D: DmaBuffer, const C: usize>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        space: &mut Space<D, C>,
        va: u64,
        len: u64,
    ) -> Result<()> {
        self.finish_edit(hal, gpu).await?;
        space.settle();
        // Refuse a bad range before anything is locked.
        space.tree.widen(va, len).map_err(Invalid::Table)?;
        self.lock(hal, space.id(), va, len, true).await?;
        let r = space.tree.unmap(hal, va, len);
        // Whatever came of it, the range must not stay locked.
        let r = r.map(|flush| space.owed = flush);
        self.finish_edit(hal, gpu).await?;
        space.settle();
        Ok(r.map_err(Invalid::Table)?)
    }

    /// Take a space off the hardware for good, so that
    /// [`Space::into_chunks`] may hand its table pages back. If this fails
    /// or is dropped, call it again.
    pub(crate) async fn release<H: Hal, D: DmaBuffer, const C: usize>(
        &mut self,
        hal: &H,
        gpu: &mut Gpu<M>,
        space: &mut Space<D, C>,
    ) -> Result<()> {
        if gpu.power() == Power::L2 {
            self.evict(hal, gpu, space.id()).await?;
        }
        space.released();
        Ok(())
    }
}
