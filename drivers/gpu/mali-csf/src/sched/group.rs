//! [`Group`] and [`Queue`]: what runs, in memory the caller owns.

use super::plan::Class;
use super::wait::SyncWait;
use crate::error::{Error, Invalid, Result};
use crate::fw::shared;
use crate::iface;
use crate::mmu::SpaceKey;
use crate::power::Mark;
use gpu::{Cause, Fault};
use hw::{Barrier, DmaBuffer, Fence};
use iommu::arm::tree::Extent;

const PAGE: usize = 0x1000;

/// A command ring and the two pages through which its producer and the
/// firmware tell each other how far they are.
///
/// The ring itself is memory in the group's address space, filled by
/// whoever submits: user code, or [`Jobs`](crate::jobs::Jobs).
///
/// # The pages
///
/// The first holds `INSERT`, which the producer writes, and `EXTRACT_INIT`,
/// which this driver writes when the queue goes on a slot. The hardware
/// puts both in one cache line. If user code is the producer, the kernel's
/// view of the pages must therefore be uncached, like the user's, or the
/// kernel would write a stale `INSERT` back over a new one. The second page
/// is the firmware's.
#[derive(Debug)]
pub struct Queue<D> {
    pub(super) pages: D,
    ring: u64,
    size: u32,
    priority: u8,
}

impl<D: DmaBuffer> Queue<D> {
    /// A queue over the ring of `size` bytes at `ring`. `size` is a power of
    /// two from 4 KiB, `priority` up to 15 orders the queues of a group.
    /// `pages` is 8 KiB, page aligned. It comes back if anything is wrong.
    ///
    /// linux: `group_create_queue()`
    pub fn new(
        mut pages: D,
        ring: u64,
        size: u32,
        priority: u8,
    ) -> core::result::Result<Self, (Error, D)> {
        let good = size.is_power_of_two()
            && size as usize >= PAGE
            && ring.is_multiple_of(PAGE as u64)
            && ring >> 48 == 0
            && priority <= 15;
        if !good {
            return Err((Invalid::Queue.into(), pages));
        }
        if let Err(e) = whole_pages(&pages, 2 * PAGE) {
            return Err((e, pages));
        }
        pages.zero(0, 2 * PAGE);
        pages.sync_for_device(0, 2 * PAGE);
        Ok(Self {
            pages,
            ring,
            size,
            priority,
        })
    }

    /// Address of the ring.
    #[must_use]
    pub const fn ring(&self) -> u64 {
        self.ring
    }
    /// Bytes in the ring.
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }
    /// Priority among the queues of its group.
    #[must_use]
    pub const fn priority(&self) -> u8 {
        self.priority
    }
    /// End of what has been submitted, in bytes since the beginning.
    #[inline]
    #[must_use]
    pub fn insert(&self) -> u64 {
        shared::get(&self.pages, 0, iface::CS_INSERT)
    }
    /// How far the firmware has read, in bytes since the beginning.
    #[inline]
    #[must_use]
    pub fn extract(&self) -> u64 {
        shared::get(&self.pages, iface::CS_USER_OUTPUT_PAGE, iface::CS_EXTRACT)
    }
    /// Submit everything up to `end`, in bytes since the beginning: for a
    /// producer inside the kernel. The commands, already synced, reach memory
    /// first. Then [`Controller::kick`](crate::Controller::kick).
    #[inline]
    pub fn publish<B: Barrier>(&mut self, b: &B, end: u64) {
        b.fence(Fence::DmaWrite);
        shared::set(&mut self.pages, 0, iface::CS_INSERT, end);
    }
    /// Continue from where the firmware stopped. Anything else would skip or
    /// repeat commands. linux: `cs_slot_prog_locked()`
    pub(super) fn rewind(&mut self) {
        let extract = self.extract();
        shared::set(&mut self.pages, 0, iface::CS_EXTRACT_INIT, extract);
    }

    /// Act the firmware: it has read up to `at`.
    #[cfg(test)]
    pub(crate) fn read_up_to(&mut self, at: u64) {
        shared::set(
            &mut self.pages,
            iface::CS_USER_OUTPUT_PAGE,
            iface::CS_EXTRACT,
            at,
        );
    }

    /// The pages. The queue must have left its group.
    pub fn into_buffer(self) -> D {
        self.pages
    }
}

fn whole_pages<D: DmaBuffer>(d: &D, need: usize) -> Result<()> {
    if d.len() < need || !d.bus_addr().is_aligned(PAGE as u64) {
        return Err(Invalid::Memory {
            need: need as u64,
            have: d.len() as u64,
        }
        .into());
    }
    Ok(())
}

/// The cores a group may run on, and how many at once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Endpoints {
    /// Shader cores allowed for compute work, a bit each.
    pub compute: u64,
    /// Shader cores allowed for fragment work.
    pub fragment: u64,
    /// Tilers allowed.
    pub tiler: u32,
    /// Most compute cores at once.
    pub max_compute: u8,
    /// Most fragment cores at once.
    pub max_fragment: u8,
    /// Most tilers at once: 0 or 1.
    pub max_tiler: u8,
}

impl Endpoints {
    /// Everything the chip has.
    #[must_use]
    pub const fn all(chip: &crate::Chip) -> Self {
        let cores = chip.cores.count_ones() as u8;
        Self {
            compute: chip.cores,
            fragment: chip.cores,
            tiler: chip.tilers as u32,
            max_compute: cores,
            max_fragment: cores,
            max_tiler: 1,
        }
    }
}

/// Where a group is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Has never run.
    New,
    /// Asked to start or to resume.
    Starting,
    /// On a slot.
    Running,
    /// Asked to save itself.
    Suspending,
    /// Off its slot, its state in the suspend buffer.
    Saved,
    /// Asked to end.
    Ending,
    /// Ended. It cannot run again.
    Over,
}

/// Queues that are scheduled, suspended and terminated together.
///
/// `state` is where the firmware keeps the group while it is off its slot.
#[derive(Debug)]
pub struct Group<D, const Q: usize> {
    pub(super) state: D,
    pub(super) queues: [Option<Queue<D>>; Q],
    pub(super) class: Class,
    pub(super) endpoints: Endpoints,
    // What the driver knows about it.
    pub(super) space: Option<SpaceKey>,
    pub(super) place: Option<u16>,
    /// Its memory is mapped for the firmware.
    pub(super) mapped: bool,
    pub(super) phase: Phase,
    pub(super) slot: Option<u8>,
    pub(super) turn: u64,
    /// The caller wants it gone.
    pub(super) doomed: bool,
    /// Queues without work, and what the blocked ones wait for.
    pub(super) idle: u32,
    pub(super) waits: [Option<SyncWait>; Q],
    /// Queues whose tiler heap ran out.
    pub(super) oom: u32,
    pub(super) fault: Option<Fault>,
    /// By queue.
    pub(super) warnings: [Option<Fault>; Q],
    /// `fault` has not been reported yet.
    pub(super) news: bool,
    /// When it last left a slot, and whether the state it saved then has
    /// reached memory.
    pub(super) left: Option<Mark>,
    pub(super) durable: bool,
}

impl<D: DmaBuffer, const Q: usize> Group<D, Q> {
    /// A group that has never run. `state` has at least the
    /// [`suspend_size`](crate::fw::Layout::suspend_size) of the firmware,
    /// page aligned.
    pub fn new(state: D, class: Class, endpoints: Endpoints) -> Self {
        Self {
            state,
            queues: [const { None }; Q],
            class,
            endpoints,
            space: None,
            place: None,
            mapped: false,
            phase: Phase::New,
            slot: None,
            turn: 0,
            doomed: false,
            idle: 0,
            waits: [None; Q],
            oom: 0,
            fault: None,
            warnings: [None; Q],
            news: false,
            left: None,
            durable: false,
        }
    }

    /// Add a queue at place `index`. Only before the group is attached.
    pub fn set_queue(
        &mut self,
        index: usize,
        queue: Queue<D>,
    ) -> core::result::Result<(), Queue<D>> {
        match self.queues.get_mut(index) {
            Some(q @ None) if self.place.is_none() => {
                *q = Some(queue);
                Ok(())
            }
            _ => Err(queue),
        }
    }

    /// Queue `index`.
    #[must_use]
    pub fn queue(&self, index: usize) -> Option<&Queue<D>> {
        self.queues.get(index)?.as_ref()
    }
    /// Its class.
    #[must_use]
    pub const fn class(&self) -> Class {
        self.class
    }
    /// Where it is in its life.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// What ended it.
    #[must_use]
    pub const fn fault(&self) -> Option<&Fault> {
        self.fault.as_ref()
    }
    /// The id of its address space.
    #[must_use]
    pub fn space(&self) -> Option<u64> {
        self.space.map(|s| s.id)
    }
    /// The doorbell page that announces work while it is on a slot. Pages of
    /// 64 KiB, see [`CSF_DOORBELL`](crate::regs::CSF_DOORBELL). Off its slot
    /// a user's doorbell must lead nowhere: slots change hands.
    #[must_use]
    pub fn doorbell(&self) -> Option<usize> {
        self.slot.map(|s| usize::from(s) + 1)
    }
    /// The recorded wait of a blocked queue.
    #[must_use]
    pub fn wait(&self, index: usize) -> Option<&SyncWait> {
        self.waits.get(index)?.as_ref()
    }

    pub(super) fn state_extent(&self, size: u32) -> Result<Extent> {
        let len = (size as usize).next_multiple_of(PAGE);
        whole_pages(&self.state, len)?;
        Ok(Extent {
            pa: self.state.bus_addr().0,
            len: len as u64,
        })
    }
    pub(super) fn page_extents(&self) -> [Option<Extent>; Q] {
        core::array::from_fn(|i| {
            self.queues[i].as_ref().map(|q| Extent {
                pa: q.pages.bus_addr().0,
                len: 2 * PAGE as u64,
            })
        })
    }
    /// The queues that exist, a bit each.
    pub(super) fn present(&self) -> u32 {
        self.queues
            .iter()
            .enumerate()
            .filter(|(_, q)| q.is_some())
            .fold(0, |m, (i, _)| m | 1 << i)
    }
    /// No queue can make progress by itself.
    pub(super) fn is_idle(&self) -> bool {
        self.idle == self.present()
    }
    /// May it be on a slot?
    pub(super) const fn usable(&self) -> bool {
        self.mapped && !self.doomed && self.fault.is_none() && !matches!(self.phase, Phase::Over)
    }

    /// Record what ended it. The first cause stands, with one exception:
    /// once an address space is shut, its queues report bus faults, and the
    /// page fault behind them is the better answer.
    pub(super) fn fail(&mut self, fault: Fault) {
        let better = match &self.fault {
            None => true,
            Some(old) => {
                self.news
                    && !matches!(old.cause, Cause::Translation { .. })
                    && matches!(fault.cause, Cause::Translation { .. })
            }
        };
        if better {
            self.fault = Some(fault);
            self.news = true;
        }
    }

    /// The memory: suspend buffer and queues. The group must have been
    /// removed from the table.
    pub fn into_buffers(self) -> (D, [Option<Queue<D>>; Q]) {
        (self.state, self.queues)
    }
}

/// Names a group in a [`Groups`] table. Stale once the group is removed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Handle {
    pub(super) index: u16,
    generation: u32,
}

/// News about a group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Report {
    /// The group is over. Nothing it had submitted will finish any more. A
    /// fault of [`gpu::Scope::Space`] ended every group in the space, and
    /// [`Space::fail`](crate::mmu::Space::fail) keeps new ones out.
    Ended(Fault),
    /// One submission of this queue went wrong. The queue continues after
    /// its next error barrier.
    Fault {
        /// The queue.
        queue: u8,
        /// What happened.
        fault: Fault,
    },
}

/// A table of up to `G` groups, owned by the caller and lent to the driver
/// with each call.
#[derive(Debug)]
pub struct Groups<D, const Q: usize, const G: usize> {
    pub(super) entries: [Option<Group<D, Q>>; G],
    generations: [u32; G],
}

impl<D: DmaBuffer, const Q: usize, const G: usize> Default for Groups<D, Q, G> {
    fn default() -> Self {
        Self::new()
    }
}

impl<D: DmaBuffer, const Q: usize, const G: usize> Groups<D, Q, G> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(G > 0 && G <= 256) };
        Self {
            entries: [const { None }; G],
            generations: [0; G],
        }
    }

    /// Add a group. It runs once it has been attached. A full table gives it
    /// back.
    #[allow(clippy::result_large_err)]
    pub fn insert(&mut self, group: Group<D, Q>) -> core::result::Result<Handle, Group<D, Q>> {
        match self.entries.iter().position(Option::is_none) {
            Some(i) => {
                self.entries[i] = Some(group);
                Ok(self.handle(i))
            }
            None => Err(group),
        }
    }
    /// Take a group out. `None` until it has been detached: the firmware
    /// could still use its memory.
    pub fn remove(&mut self, handle: Handle) -> Option<Group<D, Q>> {
        let i = self.index(handle).ok()?;
        if self.entries[i].as_ref()?.place.is_some() {
            return None;
        }
        self.generations[i] = self.generations[i].wrapping_add(1);
        self.entries[i].take()
    }

    pub(super) const fn handle(&self, i: usize) -> Handle {
        Handle {
            index: i as u16,
            generation: self.generations[i],
        }
    }
    pub(super) fn index(&self, handle: Handle) -> Result<usize> {
        let i = usize::from(handle.index);
        let live = self.generations.get(i) == Some(&handle.generation)
            && self.entries.get(i).is_some_and(Option::is_some);
        if live {
            Ok(i)
        } else {
            Err(Invalid::Handle.into())
        }
    }
    /// The group behind a handle.
    #[must_use]
    pub fn get(&self, handle: Handle) -> Option<&Group<D, Q>> {
        self.entries[self.index(handle).ok()?].as_ref()
    }
    /// One queue of a group, to [`publish`](Queue::publish) to.
    pub fn queue_mut(&mut self, handle: Handle, queue: usize) -> Result<&mut Queue<D>> {
        let i = self.index(handle)?;
        self.entries[i]
            .as_mut()
            .and_then(|g| g.queues.get_mut(queue))
            .and_then(Option::as_mut)
            .ok_or_else(|| Invalid::Queue.into())
    }

    /// The next thing the caller has not heard yet.
    pub fn report(&mut self) -> Option<(Handle, Report)> {
        for i in 0..G {
            let handle = self.handle(i);
            let Some(g) = &mut self.entries[i] else {
                continue;
            };
            for (queue, warning) in g.warnings.iter_mut().enumerate() {
                if let Some(fault) = warning.take() {
                    let queue = queue as u8;
                    return Some((handle, Report::Fault { queue, fault }));
                }
            }
            // Once it is off its slot: before that it may still write.
            if g.news && g.slot.is_none() {
                g.news = false;
                return g.fault.map(|f| (handle, Report::Ended(f)));
            }
        }
        None
    }

    pub(super) fn iter_mut(&mut self) -> impl Iterator<Item = &mut Group<D, Q>> {
        self.entries.iter_mut().flatten()
    }
    /// End every group in an address space.
    pub(crate) fn fail_space(&mut self, id: u64, fault: Fault) {
        for g in self.iter_mut().filter(|g| g.space() == Some(id)) {
            g.fail(fault);
        }
    }
    pub(crate) fn uses_space(&self, id: u64) -> bool {
        self.entries.iter().flatten().any(|g| g.space() == Some(id))
    }
}
