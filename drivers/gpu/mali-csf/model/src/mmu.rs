//! Address space slots, their translation buffers and the table walker.
//!
//! The translation buffer is as unhelpful as the architecture permits: it
//! remembers everything it ever saw, failed walks included, until the page
//! is invalidated. Beside each cached translation the model walks memory
//! again and compares, which is how it notices a missing invalidation.

use crate::{
    cache::{BusFault, Caches, Unit},
    config::ModelConfig,
    irq::Block,
    violation::Violation,
};
use core::time::Duration;
use hw::{
    BusAddr,
    time::{Instant, us},
};
use mali_csf::regs::{
    AS_LOCK_REGION_MIN_SIZE_LOG2, AsFaultStatus, AsLockaddr, AsStatus, AsTranscfg, MMU_AS_COUNT,
    MemAttr, MmuFeatures, access_type, adrmode, as_command, exception,
};
use sim::Bus;
use std::collections::BTreeMap;

const PAGE: u64 = 0x1000;
/// Time a slot stays busy inside the GPU after its last access.
const ACTIVE_INT: Duration = us(2);

/// Why an access did not happen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Stop {
    /// Try again: the region is locked, or a fault awaits the host.
    Stall,
    /// Terminated: the slot is unmapped or the bus refused.
    Terminated,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Leaf {
    pa: u64,
    attr: u8,
    /// Shareable between the units of the GPU, at least.
    shared: bool,
    writable: bool,
    exec: bool,
}

/// What a walk found: a page, or an exception type.
type Entry = Result<Leaf, u8>;

/// Where a translation leads.
#[derive(Clone, Copy)]
pub(crate) struct Target {
    pub(crate) pa: u64,
    pub(crate) cached: bool,
    pub(crate) writable: bool,
    pub(crate) exec: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Tables {
    root: u64,
    attrs: [u8; 8],
    cfg: AsTranscfg,
}

#[derive(Default)]
pub(crate) struct Slot {
    pub(crate) transtab: u64,
    pub(crate) memattr: u64,
    pub(crate) lockaddr: u64,
    pub(crate) transcfg: u64,
    pub(crate) fault_status: u32,
    pub(crate) fault_address: u64,
    /// In force since the last `UPDATE`.
    tables: Option<Tables>,
    tlb: BTreeMap<u64, Entry>,
    /// Locked region: base and log2 of the size.
    lock: Option<(u64, u32)>,
    command: Option<(u32, Instant)>,
    /// A command that never ends.
    pub(crate) stuck: bool,
    /// Accesses wait since a fault, until the host invalidates.
    faulted: bool,
    /// Busy inside until then.
    active_until: Instant,
}

impl Slot {
    pub(crate) fn mapped(&self) -> bool {
        self.tables.is_some()
    }

    pub(crate) fn locked(&self) -> bool {
        self.lock.is_some()
    }

    /// Do the registers name other tables than the ones in force, rather
    /// than none?
    pub(crate) fn retargeted(&self) -> bool {
        let mapped = AsTranscfg(self.transcfg).get(AsTranscfg::ADRMODE) == adrmode::AARCH64_4K;
        mapped && self.tables.is_none_or(|t| t.root != self.transtab)
    }
}

/// Address, block mapping and PBHA of every entry a walk used.
type Seen = Vec<(u64, bool, u8)>;

/// Walk the tables. `read` fetches an entry.
fn walk(
    t: &Tables,
    va: u64,
    cfg: &ModelConfig,
    seen: &mut Seen,
    mut read: impl FnMut(u64) -> Result<u64, BusFault>,
) -> Result<Entry, BusFault> {
    let mut va_bits = cfg.mmu_features.get(MmuFeatures::VA_BITS);
    let ina = t.cfg.get(AsTranscfg::INA_BITS) as u32;
    if ina != 0 {
        va_bits = va_bits.min(55 - ina);
    }
    if va >> va_bits != 0 {
        return Ok(Err(exception::TRANSLATION_FAULT_0));
    }
    let mut table = t.root & !(PAGE - 1);
    for level in 0..4_u8 {
        let shift = 39 - 9 * u32::from(level);
        let at = table + (va >> shift & 0x1ff) * 8;
        let pte = read(at)?;
        let out = pte & 0x0000_ffff_ffff_f000;
        let pbha = (pte >> 59 & 0xf) as u8;
        if out >> cfg.mmu_features.get(MmuFeatures::PA_BITS) != 0 && pte & 1 != 0 {
            return Ok(Err(exception::ADDR_SIZE_FAULT_OUT0 + level));
        }
        let table_entry = pte & 3 == 3 && level < 3;
        let leaf = match level {
            1 | 2 => pte & 3 == 1,
            3 => pte & 3 == 3,
            _ => false,
        };
        seen.push((at, leaf && level < 3, pbha));
        if table_entry {
            table = out;
            continue;
        }
        if !leaf {
            return Ok(Err(exception::TRANSLATION_FAULT_0 + level));
        }
        if pte & 1 << 10 == 0 {
            return Ok(Err(exception::ACCESS_FLAG_1 + level - 1));
        }
        let attr = t.attrs[(pte >> 2 & 7) as usize];
        if MemAttr(attr).get(MemAttr::MEMORY_TYPE) == MemAttr::FAULT {
            return Ok(Err(exception::MEM_ATTR_FAULT_0 + level));
        }
        if pte & 1 << 6 == 0 {
            return Ok(Err(exception::PERM_FAULT_0 + level));
        }
        let within = (1 << shift) - 1;
        return Ok(Ok(Leaf {
            pa: out & !within | va & within & !(PAGE - 1),
            attr,
            shared: pte >> 8 & 3 >= 2,
            writable: pte & 1 << 7 == 0,
            exec: pte & 1 << 54 == 0,
        }));
    }
    unreachable!("level 3 returns")
}

fn raw_read(bus: &Bus, at: u64) -> Result<u64, BusFault> {
    let mut b = [0; 8];
    bus.try_read(BusAddr(at), &mut b).map_err(|_| BusFault)?;
    Ok(u64::from_le_bytes(b))
}

pub(crate) struct Mmu {
    pub(crate) slots: Vec<Slot>,
    pub(crate) irq: Block,
    pub(crate) caches: Caches,
    /// The last refused bus access: slot, address, access type.
    pub(crate) bus_fault: Option<(u8, u64, u32)>,
    /// PBHA of the leaf last used, per page.
    pub(crate) pbha: BTreeMap<(u8, u64), u8>,
}

impl Mmu {
    pub(crate) fn new() -> Self {
        Self {
            slots: (0..MMU_AS_COUNT).map(|_| Slot::default()).collect(),
            irq: Block::default(),
            caches: Caches::default(),
            bus_fault: None,
            pbha: BTreeMap::new(),
        }
    }

    /// Forget all slots.
    pub(crate) fn reset(&mut self) {
        self.slots.iter_mut().for_each(|s| *s = Slot::default());
        self.irq.reset(false);
        self.bus_fault = None;
    }

    pub(crate) fn note(&mut self, v: Violation) {
        self.caches.note(v);
    }

    /// The region `AS_LOCKADDR` describes, if it is a legal one.
    fn region(&mut self, n: u8) -> Option<(u64, u32)> {
        let lockaddr = self.slots[usize::from(n)].lockaddr;
        let r = AsLockaddr(lockaddr);
        let log2 = r.get(AsLockaddr::SIZE) as u32 + 1;
        let legal = (AS_LOCK_REGION_MIN_SIZE_LOG2..=48).contains(&log2)
            && !r.is_set(AsLockaddr::FLUSH_SKIP_LEVELS);
        if !legal {
            self.note(Violation::LockRegion { slot: n, lockaddr });
            return None;
        }
        Some((lockaddr & !((1 << log2) - 1), log2))
    }

    /// `AS_COMMAND` was written. The caller checked that L2 is on.
    pub(crate) fn command(&mut self, n: u8, command: u32, at: Instant) {
        if self.slots[usize::from(n)].command.is_some() {
            self.note(Violation::AsCommandWhileBusy(n));
            return;
        }
        if command == as_command::FLUSH_MEM {
            self.note(Violation::FlushMem(n));
        }
        if command != as_command::NOP {
            self.slots[usize::from(n)].command = Some((command, at));
        }
    }

    /// Finish due commands. The time of the next event, if any.
    pub(crate) fn tick(&mut self, bus: &mut Bus, now: Instant) -> Option<Instant> {
        for n in 0..self.slots.len() {
            let slot = &mut self.slots[n];
            if let Some((command, at)) = slot.command
                && at <= now
                && !slot.stuck
            {
                slot.command = None;
                self.finish(bus, n as u8, command);
            }
        }
        let commands = self.slots.iter().filter(|s| !s.stuck);
        let next = commands.filter_map(|s| s.command.map(|(_, at)| at)).min();
        next.into_iter().chain(self.irq.tick(now)).min()
    }

    fn finish(&mut self, bus: &mut Bus, n: u8, command: u32) {
        match command {
            as_command::UPDATE => self.update(n),
            as_command::LOCK => {
                let region = self.region(n);
                if self.slots[usize::from(n)].lock.is_some() {
                    self.note(Violation::NestedLock(n));
                }
                self.slots[usize::from(n)].lock = region;
            }
            as_command::UNLOCK | as_command::FLUSH_PT => {
                if command == as_command::FLUSH_PT {
                    // The workaround for GPU2019_3901 replaces FLUSH_MEM by
                    // an LSC flush and this, so this includes L2.
                    self.caches.flush(bus, 0x3);
                }
                self.invalidate(n);
            }
            // Broken: releases the lock and flushes nothing.
            as_command::FLUSH_MEM => self.slots[usize::from(n)].lock = None,
            _ => {}
        }
    }

    fn invalidate(&mut self, n: u8) {
        let region = self.region(n);
        let slot = &mut self.slots[usize::from(n)];
        let held = slot.lock.take();
        slot.faulted = false;
        let Some((base, log2)) = region else { return };
        let end = base.saturating_add(1 << log2);
        slot.tlb.retain(|va, _| !(base..end).contains(va));
        if let Some((held, held_log2)) = held
            && (held < base || held + (1 << held_log2) > end)
        {
            self.note(Violation::UnlockElsewhere(n));
        }
    }

    fn update(&mut self, n: u8) {
        let slot = &mut self.slots[usize::from(n)];
        let cfg = AsTranscfg(slot.transcfg);
        let attrs = slot.memattr.to_le_bytes();
        let was_locked = slot.lock.is_some();
        let mode = cfg.get(AsTranscfg::ADRMODE);
        slot.tables = (mode == adrmode::AARCH64_4K).then_some(Tables {
            root: slot.transtab,
            attrs,
            cfg,
        });
        slot.tlb.clear();
        slot.faulted = false;
        if was_locked {
            self.note(Violation::UpdateWhileLocked(n));
        }
        if mode == adrmode::UNMAPPED {
            return;
        }
        if mode != adrmode::AARCH64_4K {
            self.note(Violation::Transcfg(n));
        }
        for (index, attr) in (0..).zip(attrs.map(MemAttr)) {
            if attr.get(MemAttr::MEMORY_TYPE) == MemAttr::INNER_OUTER_WB
                && attr.get(MemAttr::COHERENCY) != MemAttr::SH_MIDGARD_INNER
            {
                self.note(Violation::CoherentMemattr { slot: n, index });
            }
        }
    }

    pub(crate) fn status(&self, n: u8, now: Instant) -> AsStatus {
        let slot = &self.slots[usize::from(n)];
        AsStatus(0)
            .with(AsStatus::AS_ACTIVE, slot.command.is_some().into())
            .with(AsStatus::AS_ACTIVE_INT, (slot.active_until > now).into())
    }

    /// Keep `AS_ACTIVE_INT` of every slot in use up.
    pub(crate) fn busy_inside(&mut self, until: Instant) {
        for slot in self.slots.iter_mut().filter(|s| s.mapped()) {
            slot.active_until = until;
        }
    }

    /// Is a region of the slot locked, or a command running?
    pub(crate) fn held(&self, n: u8) -> bool {
        let slot = &self.slots[usize::from(n)];
        slot.lock.is_some() || slot.command.is_some()
    }

    /// Translate one access as the hardware does.
    #[allow(clippy::too_many_arguments)] // An access has that many sides.
    pub(crate) fn translate(
        &mut self,
        bus: &Bus,
        cfg: &ModelConfig,
        now: Instant,
        n: u8,
        unit: Unit,
        va: u64,
        access: u32,
    ) -> Result<Target, Stop> {
        let slot = &mut self.slots[usize::from(n)];
        let tables = slot.tables.ok_or(Stop::Terminated)?;
        slot.active_until = slot.active_until.max(now + ACTIVE_INT);
        if slot.faulted
            || slot
                .lock
                .is_some_and(|(base, log2)| va >> log2 == base >> log2)
        {
            return Err(Stop::Stall);
        }
        let page = va & !(PAGE - 1);
        let cached = slot.tlb.get(&page).copied();
        let entry = if let Some(entry) = cached {
            entry
        } else {
            let entry = self.fetch(bus, cfg, n, &tables, va)?;
            self.slots[usize::from(n)].tlb.insert(page, entry);
            entry
        };
        let truth = walk(&tables, page, cfg, &mut Vec::new(), |at| raw_read(bus, at));
        // A page that was not there and still is not may be remembered with
        // the level at which the walk ended then: a neighbour's new table
        // changes that, and nobody flushes for it.
        // linux: kbase `mmu_flush_invalidate_insert_pages()` takes the
        // range of the new pages only.
        if truth != Ok(entry) && !(matches!(truth, Ok(Err(_))) && entry.is_err()) {
            self.note(Violation::StaleTranslation { slot: n, va: page });
        }
        let fault = match entry {
            Err(e) => Some(e),
            Ok(leaf) if access == access_type::WRITE && !leaf.writable => {
                Some(exception::PERM_FAULT_0 + 3)
            }
            Ok(leaf) if access == access_type::EXECUTE && !leaf.exec => {
                Some(exception::PERM_FAULT_0 + 3)
            }
            Ok(_) => None,
        };
        if let Some(kind) = fault {
            self.page_fault(now, n, va, kind, access);
            return Err(Stop::Stall);
        }
        let leaf = entry.expect("faults returned");
        let cached = MemAttr(leaf.attr).get(MemAttr::MEMORY_TYPE) == MemAttr::INNER_OUTER_WB;
        if unit == Unit::Core && access == access_type::WRITE && cached && !leaf.shared {
            self.note(Violation::NotShareable { slot: n, va: page });
        }
        Ok(Target {
            pa: leaf.pa + (va - page),
            cached,
            writable: leaf.writable,
            exec: leaf.exec,
        })
    }

    /// Walk through L2 as `AS_TRANSCFG` says, and judge the entries used.
    fn fetch(
        &mut self,
        bus: &Bus,
        cfg: &ModelConfig,
        n: u8,
        tables: &Tables,
        va: u64,
    ) -> Result<Entry, Stop> {
        let write_back = tables.cfg.get(AsTranscfg::PTW_MEMATTR) == AsTranscfg::PTW_MEMATTR_WB;
        let mut seen = Vec::new();
        let caches = &mut self.caches;
        let entry = walk(tables, va, cfg, &mut seen, |at| {
            if bus.unclean(BusAddr(at), 8) {
                caches.note(Violation::UncleanPageTable(at));
                return raw_read(bus, at);
            }
            let mut b = [0; 8];
            // An old line shows as a stale translation, not as stale data.
            let known = caches.log.len();
            caches.read(bus, Unit::Mcu, write_back, at, &mut b)?;
            caches.log.truncate(known);
            Ok(u64::from_le_bytes(b))
        });
        let Ok(entry) = entry else {
            self.bus_fault = Some((n, va, access_type::READ));
            return Err(Stop::Terminated);
        };
        let page = va & !(PAGE - 1);
        for (i, (_, block, pbha)) in seen.iter().enumerate() {
            let leaf = i + 1 == seen.len() && entry.is_ok();
            if *block {
                self.note(Violation::BlockMapping { slot: n, va: page });
            }
            if leaf {
                self.pbha.insert((n, page), *pbha);
            }
            let allowed = if leaf { cfg.pbha_allowed } else { 1 };
            if allowed & 1 << pbha == 0 {
                self.note(Violation::StalePbha {
                    slot: n,
                    va: page,
                    pbha: *pbha,
                });
            }
        }
        Ok(entry)
    }

    fn page_fault(&mut self, now: Instant, n: u8, va: u64, kind: u8, access: u32) {
        let slot = &mut self.slots[usize::from(n)];
        slot.faulted = true;
        slot.fault_address = va;
        slot.fault_status = AsFaultStatus(0)
            .with(AsFaultStatus::EXCEPTION_TYPE, kind.into())
            .with(AsFaultStatus::ACCESS_TYPE, access)
            .raw();
        self.irq.raise(now, 1 << n);
    }

    /// The translation in memory, without side effects.
    pub(crate) fn look(&self, bus: &Bus, cfg: &ModelConfig, n: u8, va: u64) -> Option<Target> {
        let tables = self.slots[usize::from(n)].tables?;
        let entry = walk(&tables, va, cfg, &mut Vec::new(), |at| raw_read(bus, at));
        let leaf = entry.ok()?.ok()?;
        Some(Target {
            pa: leaf.pa + va % PAGE,
            cached: MemAttr(leaf.attr).get(MemAttr::MEMORY_TYPE) == MemAttr::INNER_OUTER_WB,
            writable: leaf.writable,
            exec: leaf.exec,
        })
    }

    /// The first page of a physical range that a slot can still reach, as
    /// data or as a table.
    pub(crate) fn reaches(&self, bus: &Bus, pa: u64, len: usize) -> Option<(u8, u64)> {
        let range = pa..pa + len as u64;
        let hit = |at: u64, size: u64| at < range.end && at + size > range.start;
        for (n, slot) in (0_u8..).zip(&self.slots) {
            let Some(tables) = slot.tables else { continue };
            let leaves = slot.tlb.values().filter_map(|e| e.ok());
            if let Some(leaf) = leaves.into_iter().find(|l| hit(l.pa, PAGE)) {
                return Some((n, leaf.pa));
            }
            let mut todo = vec![(tables.root & !(PAGE - 1), 0_u32)];
            while let Some((table, level)) = todo.pop() {
                if hit(table, PAGE) {
                    return Some((n, table));
                }
                for i in 0..512 {
                    let pte = raw_read(bus, table + i * 8).unwrap_or_default();
                    let out = pte & 0x0000_ffff_ffff_f000;
                    match (pte & 3, level) {
                        (3, 0..=2) => todo.push((out, level + 1)),
                        (1, 1 | 2) | (3, 3) if hit(out, 1 << (39 - 9 * level)) => {
                            return Some((n, out));
                        }
                        _ => {}
                    }
                }
            }
        }
        None
    }
}
