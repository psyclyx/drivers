//! The built-in translation: one AArch64 stage-1 context with a 4 KiB
//! granule, written from the Arm ARM (D8, "VMSAv8-64 translation table
//! format descriptors") and independent of the workspace's table code.
//!
//! Leaves and table pointers are both cached, tagged with the ASID they
//! were walked under, and stay until invalidated. Every use of a cached
//! entry is compared with the tables as they are now; a difference is kept
//! in [`Mmu::stale`]. Between an unmap and its invalidation that is normal.
//! After the driver believes the invalidation complete it is a use after
//! free.

use crate::translate::{Access, Client, Refused, Request, Translate};
use crate::violation::Violation;
use hw::BusAddr;
use sim::Ctx;
use std::collections::BTreeMap;

const PAGE: u64 = 4096;
const ADDRESS: u64 = 0x0000_ffff_ffff_f000;

/// What was wrong with a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// No table was installed.
    Disabled,
    /// Beyond the input address range.
    AddressSize,
    /// An invalid descriptor at this level.
    Translation(u8),
    /// The access flag is clear.
    AccessFlag,
    /// Forbidden by the entry or a table above it.
    Permission,
    /// The table is not in memory.
    ExternalWalk,
}

/// One recorded fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    /// The refused request.
    pub request: Request,
    /// Why.
    pub cause: Cause,
    /// The table it happened under. For a test to know the truth by: no
    /// register keeps this. A driver gets [`Mmu::record`].
    pub ttbr0: u64,
    /// Whether the transaction was held.
    pub stalled: bool,
}

/// A fault as the SMMU's registers tell it when they are read. The table
/// registers are not latched with the fault, so these two are the ones in
/// force at that moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// The refused request.
    pub request: Request,
    /// Whether the transaction was held.
    pub stalled: bool,
    /// `CB_TTBR0` now.
    pub ttbr0: u64,
    /// `CB_CONTEXTIDR` now.
    pub contextidr: u32,
}

/// A translation that no longer matches the tables, and was used.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stale {
    /// Page.
    pub iova: u64,
    /// Tag it was found under.
    pub asid: u16,
    /// Where the access went.
    pub physical: u64,
}

/// How to resume a held transaction (`CB_RESUME`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Resume {
    /// Walk again.
    Retry,
    /// Abort it.
    Terminate,
}

/// A leaf with the permissions of the whole walk applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Leaf {
    /// Physical address of the page (not of the block).
    page: u64,
    unprivileged: bool,
    read_only: bool,
    no_execute: bool,
    accessed: bool,
    global: bool,
}

/// Attributes inherited from table descriptors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Table {
    address: u64,
    privileged_only: bool,
    read_only: bool,
    no_execute: bool,
}

/// An entry's tag: `None` is global.
type Tag = Option<u16>;

/// One stage-1 context bank.
pub struct Mmu {
    /// Input address bits.
    bits: u32,
    ttbr0: Option<u64>,
    contextidr: u32,
    leaves: BTreeMap<(Tag, u64), Leaf>,
    /// Keyed by ASID, level and the address bits above the level.
    tables: BTreeMap<(u16, u8, u64), Table>,
    held: Option<(Request, Option<Resume>)>,
    unclean: Vec<Violation>,
    /// Hold faulting transactions (`SCTLR.CFCFG`) instead of ending them.
    pub stall: bool,
    /// Whether `CP_SMMU_TABLE_UPDATE` also invalidates the TLB. Off, so that
    /// entries of both tables coexist, told apart by ASID alone. Upstream
    /// gives every table ASID 0, which needs the real packet to invalidate,
    /// and in linux-firmware's microcode it does. A driver should not need
    /// it to: the phone's version is unknown.
    pub switch_invalidates: bool,
    /// Every fault, oldest first.
    pub faults: Vec<Fault>,
    /// Every use of an outdated entry, oldest first.
    pub stale: Vec<Stale>,
    /// Every table the CP installed: bank, TTBR0, CONTEXTIDR.
    pub switches: Vec<(u32, u64, u32)>,
}

impl Mmu {
    /// A disabled context for `bits`-bit input addresses.
    #[must_use]
    pub fn new(bits: u32) -> Self {
        assert!((25..=48).contains(&bits));
        Self {
            bits,
            ttbr0: None,
            contextidr: 0,
            leaves: BTreeMap::new(),
            tables: BTreeMap::new(),
            held: None,
            unclean: Vec::new(),
            stall: false,
            switch_invalidates: false,
            faults: Vec::new(),
            stale: Vec::new(),
            switches: Vec::new(),
        }
    }
    /// The embedder starts the SMMU with a default table.
    pub fn start(&mut self, ttbr0: u64) {
        self.ttbr0 = Some(ttbr0);
        self.contextidr = 0;
        self.held = None;
        self.invalidate_all();
    }
    /// The live TTBR0.
    #[must_use]
    pub const fn ttbr0(&self) -> Option<u64> {
        self.ttbr0
    }
    /// Read the record of fault number `index` now.
    #[must_use]
    pub fn record(&self, index: usize) -> Option<Record> {
        self.faults.get(index).map(|f| Record {
            request: f.request,
            stalled: f.stalled,
            ttbr0: self.ttbr0.unwrap_or(0),
            contextidr: self.contextidr,
        })
    }
    /// `TLBIALL`.
    pub fn invalidate_all(&mut self) {
        self.leaves.clear();
        self.tables.clear();
    }
    /// `TLBIASID`.
    pub fn invalidate_asid(&mut self, asid: u16) {
        self.leaves.retain(|(tag, _), _| *tag != Some(asid));
        self.tables.retain(|(tag, ..), _| *tag != asid);
    }
    /// `TLBIVA`: the page, and the tables on the way to it.
    pub fn invalidate_page(&mut self, asid: u16, iova: u64) {
        let page = iova & !(PAGE - 1);
        self.leaves.remove(&(Some(asid), page));
        self.leaves.remove(&(None, page));
        self.tables
            .retain(|&(tag, level, prefix), _| tag != asid || prefix != iova >> shift(level - 1));
    }
    /// Resume the held transaction, if there is one.
    pub fn resume(&mut self, how: Resume) {
        if let Some((_, answer)) = &mut self.held {
            *answer = Some(how);
        }
    }

    const fn first_level(&self) -> u8 {
        (4 - (self.bits - 12).div_ceil(9)) as u8
    }

    /// Read one descriptor, and whether the CPU has yet to clean it. `None`:
    /// nothing answers at its address.
    fn descriptor(cx: &Ctx, table: u64, level: u8, iova: u64) -> Option<(u64, bool)> {
        let at = BusAddr(table + ((iova >> shift(level)) & 511) * 8);
        let mut raw = [0; 8];
        cx.try_read(at, &mut raw).ok()?;
        Some((u64::from_le_bytes(raw), cx.unclean(at, 8)))
    }

    /// Walk from the deepest table in `known`, or the root. Returns the
    /// leaf, the tables passed and whether a descriptor was unclean.
    fn walk(
        &self,
        cx: &Ctx,
        ttbr0: u64,
        iova: u64,
        known: Option<(u8, Table)>,
    ) -> (Result<Leaf, Cause>, Vec<(u8, Table)>, bool) {
        let root = Table {
            address: ttbr0 & 0x0000_ffff_ffff_fffe,
            privileged_only: false,
            read_only: false,
            no_execute: false,
        };
        let (mut level, mut table) = known.unwrap_or((self.first_level(), root));
        let (mut passed, mut unclean) = (Vec::new(), false);
        let result = loop {
            let Some((raw, dirty)) = Self::descriptor(cx, table.address, level, iova) else {
                break Err(Cause::ExternalWalk);
            };
            unclean |= dirty;
            match (raw & 3, level) {
                (3, 0..=2) => {
                    table = Table {
                        address: raw & ADDRESS,
                        privileged_only: table.privileged_only || raw & 1 << 61 != 0,
                        read_only: table.read_only || raw & 1 << 62 != 0,
                        no_execute: table.no_execute || raw & 1 << 60 != 0,
                    };
                    level += 1;
                    passed.push((level, table));
                }
                (3, 3) | (1, 1 | 2) => {
                    let block = (1_u64 << shift(level)) - 1;
                    break Ok(Leaf {
                        page: (raw & ADDRESS & !block) | (iova & block & !(PAGE - 1)),
                        unprivileged: raw & 1 << 6 != 0 && !table.privileged_only,
                        read_only: raw & 1 << 7 != 0 || table.read_only,
                        no_execute: raw & 1 << 54 != 0 || table.no_execute,
                        accessed: raw & 1 << 10 != 0,
                        global: raw & 1 << 11 == 0,
                    });
                }
                _ => break Err(Cause::Translation(level)),
            }
        };
        (result, passed, unclean)
    }

    fn lookup(&mut self, cx: &Ctx, iova: u64) -> Result<Leaf, Cause> {
        let ttbr0 = self.ttbr0.ok_or(Cause::Disabled)?;
        if iova >> self.bits != 0 {
            return Err(Cause::AddressSize);
        }
        let asid = (ttbr0 >> 48) as u16;
        let page = iova & !(PAGE - 1);
        let hit = [Some(asid), None]
            .iter()
            .find_map(|tag| self.leaves.get(&(*tag, page)).copied());
        let known = (1..=3_u8).rev().find_map(|level| {
            let key = (asid, level, iova >> shift(level - 1));
            self.tables.get(&key).map(|t| (level, *t))
        });
        let leaf = if let Some(leaf) = hit {
            leaf
        } else {
            let (result, passed, unclean) = self.walk(cx, ttbr0, iova, known);
            if unclean {
                let line = Violation::Uncleaned(Client::Walker, page);
                self.unclean.push(line);
            }
            for (level, table) in passed {
                self.tables
                    .insert((asid, level, iova >> shift(level - 1)), table);
            }
            let leaf = result?;
            if !leaf.accessed {
                // Never cached with the access flag clear.
                return Err(Cause::AccessFlag);
            }
            let tag = (!leaf.global).then_some(asid);
            self.leaves.insert((tag, page), leaf);
            leaf
        };
        if (hit.is_some() || known.is_some()) && self.walk(cx, ttbr0, iova, None).0 != Ok(leaf) {
            self.stale.push(Stale {
                iova: page,
                asid,
                physical: leaf.page,
            });
        }
        Ok(leaf)
    }
}

/// The lowest input address bit that indexes a table at `level`.
const fn shift(level: u8) -> u32 {
    12 + 9 * (3 - level as u32)
}

impl Translate for Mmu {
    fn translate(&mut self, cx: &mut Ctx, request: Request) -> Result<BusAddr, Refused> {
        match self.held {
            Some((_, None)) => return Err(Refused::Stalled),
            Some((held, Some(Resume::Terminate))) if held == request => {
                self.held = None;
                return Err(Refused::Terminated);
            }
            _ => self.held = None,
        }
        let cause = match self.lookup(cx, request.iova) {
            Ok(leaf) => {
                let refused = (!request.privileged && !leaf.unprivileged)
                    || (request.access == Access::Write && leaf.read_only)
                    || (request.access == Access::Execute && leaf.no_execute);
                if !refused {
                    return Ok(BusAddr(leaf.page | (request.iova & (PAGE - 1))));
                }
                Cause::Permission
            }
            Err(cause) => cause,
        };
        // Without a table there is no context to hold the fault.
        let stalled = self.stall && cause != Cause::Disabled;
        self.faults.push(Fault {
            request,
            cause,
            ttbr0: self.ttbr0.unwrap_or(0),
            stalled,
        });
        if stalled {
            self.held = Some((request, None));
            return Err(Refused::Stalled);
        }
        Err(Refused::Terminated)
    }
    fn switch_table(&mut self, _cx: &mut Ctx, bank: u32, ttbr0: u64, contextidr: u32) -> bool {
        self.switches.push((bank, ttbr0, contextidr));
        if bank != 0 || self.ttbr0.is_none() {
            return false;
        }
        self.ttbr0 = Some(ttbr0);
        self.contextidr = contextidr;
        if self.switch_invalidates {
            self.invalidate_all();
        }
        true
    }
    fn stalled(&self) -> bool {
        matches!(self.held, Some((_, None)))
    }
    fn user_writable(&self, cx: &Ctx, iova: u64) -> bool {
        self.ttbr0.is_some_and(|ttbr0| {
            let leaf = self.walk(cx, ttbr0, iova, None).0;
            leaf.is_ok_and(|l| l.unprivileged && !l.read_only)
        })
    }
    fn power_lost(&mut self) {
        self.ttbr0 = None;
        self.held = None;
        self.invalidate_all();
    }
    fn take_violations(&mut self) -> Vec<Violation> {
        std::mem::take(&mut self.unclean)
    }
}
