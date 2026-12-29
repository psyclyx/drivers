//! Arm SMMUv2 register and translation model. The table walker reads
//! the simulated bus, with a separate cache per ASID. Neither domain
//! methods nor software translations are used for DMA.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
mod capture;
mod client;
pub use capture::{CaptureError, WalkError, dma_pages};
pub use client::{Held, Interrupted, Refusal, Transaction};

use hw::BusAddr;
use iommu::Access;
use sim::{Bus, Ctx, Device, Presence, Width, regfile::DwordRegs};
use smmu_v2::{
    Caps, Ids, Query, Route, Stream,
    regs::{
        ACR, ACTLR, ATS1PR, ATSR, CACHE_LOCK, CBFRSYNRA, CFCFG, CFIE, CFRE, CLIENTPD, EXIDENABLE,
        EXIDVALID, FAR, FENCE, FENCE_ACK, FSR, FSYNR0, FSYNR1, GFSR, GFSYNR1, HALT, HALT_ACK,
        HW_VERSION, ID0, ID1, ID2, IDLE, INFLD0, INFLD1, INFLD2, LOCAL_HALT_REQ, MULTI, OUTFLD0,
        PAR, RESUME, S2CR, SCR0, SCTLR, SID_HALT, SMR, SMR_VALID, SS, STATUS, TBU_PAR, TCR, TCR2,
        TLBGSTATUS, TLBGSYNC, TLBIALL, TLBIALLNSNH, TLBIASID, TLBIVA, TLBIVAL, TLBSTATUS, TLBSYNC,
        TRIGGER, TTBR0, TTBR1, TXN_TRIGGER, USFCFG, VA_ADDR,
    },
};
use std::collections::BTreeMap;
/// Hardware ID registers define this model's geometry.
pub type ModelConfig = Ids;
/// Simulated 4 KiB register pages, four context banks, eight SMRs.
pub const IDS: Ids = Ids {
    id0: 1 << 30 | 1 << 27 | 13 << 9 | 8,
    id1: 1 << 28 | 4,
    id2: 1 << 15 | 1 << 12 | 5 << 8 | 2 << 4 | 2,
};
/// The layout inferred for an Adreno SMMU of 64 KiB: eight global pages
/// and eight context banks. The number of match registers is made up.
pub const GPU_IDS: Ids = Ids {
    id0: 1 << 30 | 1 << 27 | 1 << 26 | 13 << 9 | 5,
    id1: 2 << 28 | 8,
    id2: IDS.id2,
};
/// Span of [`GPU_IDS`].
pub const GPU_BYTES: usize = 0x1_0000;
/// Span of the default layout.
pub const BYTES: usize = 0x8000;
/// TBU window in the simulated aperture.
pub const TBU_BASE: usize = 0x0200_0000;
/// TCU window.
pub const TCU_BASE: usize = TBU_BASE + 4096;
/// TBU lock register.
pub const LOCK_BASE: usize = TBU_BASE + 8192;
/// A QTB500 for the same streams.
pub const QTB_BASE: usize = TBU_BASE + 0x4000;
/// Per-TBU stream ID prefix for the synthetic fabric.
pub const FIRST: u16 = 0x400;
/// Disturbance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Never reach the local halt.
    LocalHalt,
    /// Hold global TLB sync.
    Global,
    /// Hold context TLB sync.
    Context,
    /// Stall TBU halt.
    Halt,
    /// Deny ECATS lock.
    Lock,
    /// Hang ECATS.
    Ecats,
    /// Hang ATS.
    Ats,
    /// Ignore the next write at a byte offset.
    Reject(usize),
    /// Return a spurious PAR fault on the next ECATS request.
    Stale,
    /// Disappear.
    Gone,
}

/// Refused bus access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Abort {
    /// No usable route.
    Stream,
    /// Translation or address size.
    Translation,
    /// Permission fault.
    Permission,
    /// Transaction held pending resume.
    Stalled,
}

#[derive(Clone, Copy, Debug)]
struct Leaf {
    asid: u16,
    va: u64,
    pa: u64,
    mask: u64,
    attrs: u64,
}
impl Leaf {
    fn covers(self, asid: u16, va: u64) -> bool {
        (self.asid == asid || self.global()) && self.va == va & !self.mask
    }
    /// Not tagged with an ASID, as nG is clear.
    fn global(self) -> bool {
        self.attrs & (1 << 11) == 0
    }
    fn apply(self, q: Query) -> Result<u64, Abort> {
        if (!q.privileged && self.attrs & (1 << 6) == 0)
            || (q.instruction && self.attrs & (3 << 53) != 0)
            || (q.access == Access::Write && self.attrs & (1 << 7) != 0)
        {
            return Err(Abort::Permission);
        }
        Ok(self.pa | (q.iova & self.mask))
    }
}
/// A cached pointer to the next table. Only TLBIVAL leaves these alone.
#[derive(Clone, Copy, Debug)]
struct Link {
    asid: u16,
    /// Address bits resolved so far.
    va: u64,
    shift: u32,
    table: u64,
}
impl Link {
    fn covers(self, asid: u16, va: u64) -> bool {
        self.asid == asid && self.va == va >> self.shift
    }
}
/// One non-secure SMMU instance and a translation buffer unit.
pub struct Model {
    cfg: ModelConfig,
    caps: Caps,
    presence: Presence,
    regs: BTreeMap<usize, u32>,
    tlb: Vec<Leaf>,
    links: Vec<Link>,
    fault: Option<Injection>,
    stalled: u128,
    locked: bool,
    /// An MMU-500, whose auxiliary control locks the one of the banks.
    lockable: bool,
    /// A Qualcomm hypervisor between the kernel and the registers.
    trapped: bool,
    lag: u32,
    busy: u32,
    absent: BTreeMap<usize, u32>,
    /// Ordered context resumes. True means terminate.
    pub resumed: Vec<(u8, bool)>,
    /// Fully assembled TLBI VA operands.
    pub invalidations: Vec<u64>,
    /// ECATS transaction attempts.
    pub queries: usize,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(IDS)
    }
}
impl Model {
    /// Build an arbitrary valid register geometry.
    #[must_use]
    pub fn new(ids: Ids) -> Self {
        let caps = ids.decode(TBU_BASE).unwrap();
        let regs = BTreeMap::from([
            (ID0.offset, ids.id0),
            (ID1.offset, ids.id1),
            (ID2.offset, ids.id2),
            (SCR0.offset, if caps.extended { EXIDENABLE } else { 0 }),
            (TCU_BASE + HW_VERSION.offset, 0x0200_0000),
        ]);
        Self {
            cfg: ids,
            caps,
            presence: Presence::new(QTB_BASE + 0x1000),
            regs,
            tlb: Vec::new(),
            links: Vec::new(),
            fault: None,
            stalled: 0,
            locked: false,
            lockable: false,
            trapped: false,
            lag: 0,
            absent: BTreeMap::new(),
            busy: 0,
            resumed: Vec::new(),
            invalidations: Vec::new(),
            queries: 0,
        }
    }
    /// Behave like SM4350 under its hypervisor. SCR0 has no configuration
    /// fault reports, SCTLR no ASIDPNE, and TCR2 always ignores the top
    /// byte. Writes of a fault route are dropped, and a bypass route
    /// becomes a fault route.
    pub fn trap(&mut self) {
        self.trapped = true;
    }
    /// Behave like an MMU-500 out of reset: the bank `ACTLR` ignores writes
    /// until the cache lock is cleared.
    pub fn lock_actlr(&mut self) {
        self.lockable = true;
        self.set(ACR.offset, CACHE_LOCK);
    }
    /// Seed an existing route before handoff.
    pub fn firmware(&mut self, slot: u8, stream: Stream, route: Route) {
        let p = usize::from(slot) * 4;
        self.set(SMR.offset + p, stream.encode(self.caps.extended));
        let dest = match route {
            Route::Translate(n) => u32::from(n),
            Route::Bypass => 1 << 16,
            Route::Abort => 2 << 16,
        };
        self.set(
            S2CR.offset + p,
            dest | if self.caps.extended { EXIDVALID } else { 0 },
        );
    }
    /// Initial geometry.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disconnect the register bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Install a disturbance.
    pub fn inject(&mut self, f: Injection) {
        if f == Injection::Gone {
            self.presence.vanish();
        }
        self.fault = Some(f);
    }
    /// Release a stall injection.
    pub fn repair(&mut self) {
        self.fault = None;
    }
    /// Report every halt and synchronization as busy for this many looks.
    pub fn delay(&mut self, looks: u32) {
        self.lag = looks;
    }
    /// Leave `bits` of the register at `offset` unimplemented. They read
    /// as zero and ignore writes.
    pub fn omit(&mut self, offset: usize, bits: u32) {
        *self.absent.entry(offset).or_default() |= bits;
    }
    /// Lose power and get it back. The identification stays, the TLB is
    /// empty and translation is off. Stream entries come up undefined, so
    /// they are valid and pass traffic through untranslated, which is the
    /// worst a driver can overlook.
    pub fn collapse(&mut self) {
        let fresh = Self::new(self.cfg);
        self.regs = fresh.regs;
        if self.lockable {
            self.lock_actlr();
        }
        self.set(SCR0.offset, self.reg(SCR0.offset) | CLIENTPD);
        self.forget();
        self.stalled = 0;
        self.locked = false;
        self.busy = 0;
        for slot in 0..self.caps.slots {
            self.firmware(slot, Stream::exact(slot.into()), Route::Bypass);
        }
    }
    fn forget(&mut self) {
        self.tlb.clear();
        self.links.clear();
    }
    /// The register of the local halt, if the layout has its page.
    fn halt_control(&self) -> Option<usize> {
        (self.caps.pages > 6).then_some(6 * self.caps.page)
    }
    fn halted(&self) -> bool {
        self.halt_control()
            .is_some_and(|o| self.reg(o) & LOCAL_HALT_REQ != 0)
    }
    fn busy(&mut self, stuck: Injection) -> bool {
        self.busy = self.busy.saturating_sub(1);
        self.busy != 0 || self.fault == Some(stuck)
    }
    /// Raw register read without side effects.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        self.regs.get(&offset).copied().unwrap_or(0)
    }
    /// Set a register directly.
    pub fn set(&mut self, offset: usize, value: u32) {
        self.regs.insert(offset, value);
    }
    fn pair(&self, off: usize) -> u64 {
        u64::from(self.reg(off)) | u64::from(self.reg(off + 4)) << 32
    }
    fn put(&mut self, off: usize, v: u64) {
        self.set(off, v as u32);
        self.set(off + 4, (v >> 32) as u32);
    }
    /// TBU is no longer held.
    #[must_use]
    pub fn released(&self) -> bool {
        !self.locked
            && self.reg(TBU_BASE + SID_HALT.offset) & HALT == 0
            && self.reg(QTB_BASE + FENCE.offset) & 1 == 0
            && self.reg(QTB_BASE + TRIGGER.offset) & 1 == 0
    }
    fn find(&self, sid: u16) -> Route {
        if self.reg(SCR0.offset) & CLIENTPD != 0 {
            return Route::Bypass;
        }
        let extended = self.reg(SCR0.offset) & EXIDENABLE != 0;
        for slot in 0..usize::from(self.caps.slots) {
            let s = self.reg(SMR.offset + slot * 4);
            let cr = self.reg(S2CR.offset + slot * 4);
            let (valid, mask) = if extended {
                (cr & EXIDVALID != 0, (s >> 16) as u16)
            } else {
                (s & SMR_VALID != 0, ((s >> 16) & 0x7fff) as u16)
            };
            if valid && (s as u16 ^ sid) & !mask == 0 {
                return match (cr >> 16) & 3 {
                    0 => Route::Translate(cr as u8),
                    1 => Route::Bypass,
                    _ => Route::Abort,
                };
            }
        }
        if self.reg(SCR0.offset) & USFCFG != 0 {
            Route::Abort
        } else {
            Route::Bypass
        }
    }

    fn walk(&mut self, bus: &Bus, bank: u8, q: Query) -> Result<u64, Abort> {
        if bank >= self.caps.banks {
            return Err(Abort::Stream);
        }
        if self.stalled & (1 << bank) != 0 {
            return Err(Abort::Stalled);
        }
        self.lookup(bus, bank, q)
    }
    /// TLB, then walk caches, then the live table base.
    fn lookup(&mut self, bus: &Bus, bank: u8, q: Query) -> Result<u64, Abort> {
        let page = self.caps.bank(bank);
        if self.reg(page + SCTLR.offset) & 1 == 0 {
            return Ok(q.iova);
        }
        let ttbr = self.pair(page + TTBR0.offset);
        let asid = (ttbr >> 48) as u16;
        let tcr = self.reg(page + TCR.offset);
        // The upper half has a table and a size of its own. Values nobody
        // set do not stop the walk: it starts wherever TTBR1 points.
        let upper = q.iova >> 48 == 0xffff && tcr & 1 << 23 == 0;
        let (base, bits) = if upper {
            let bits = (64 - (tcr >> 16 & 63)).clamp(25, 48);
            (self.pair(page + TTBR1.offset), bits)
        } else {
            (ttbr, 64 - (tcr & 63))
        };
        let outside = if upper { !q.iova } else { q.iova };
        if !(25..=48).contains(&bits) || outside >> bits != 0 {
            return Err(Abort::Translation);
        }
        if let Some(leaf) = self.tlb.iter().find(|leaf| leaf.covers(asid, q.iova)) {
            return leaf.apply(q);
        }
        let mut table = base & 0x0000_ffff_ffff_f000;
        let mut shift = 12 + 9 * ((bits - 13) / 9);
        let links = self.links.iter().filter(|l| l.covers(asid, q.iova));
        if let Some(link) = links.min_by_key(|l| l.shift) {
            (table, shift) = (link.table, link.shift - 9);
        }
        loop {
            let pte = bus.read_u64_le(BusAddr(table + 8 * ((q.iova >> shift) & 511)));
            let pa = pte & 0x0000_ffff_ffff_f000;
            match (pte & 3, shift) {
                (3, 12) | (1, 21 | 30) if pte & (1 << 10) != 0 => {
                    let mask = (1_u64 << shift) - 1;
                    let leaf = Leaf {
                        asid,
                        va: q.iova & !mask,
                        pa: pa & !mask,
                        mask,
                        attrs: pte,
                    };
                    self.tlb.push(leaf);
                    return leaf.apply(q);
                }
                (3, 21..=39) => {
                    self.links.push(Link {
                        asid,
                        va: q.iova >> shift,
                        shift,
                        table: pa,
                    });
                    table = pa;
                    shift -= 9;
                }
                _ => return Err(Abort::Translation),
            }
        }
    }
    fn unmatched(&mut self, sid: u16) {
        self.set(GFSR.offset, 2);
        self.set(GFSYNR1.offset, u32::from(sid));
    }
    /// Record a context fault, and hold the transaction if so configured.
    fn latch(&mut self, bank: u8, t: Transaction, fault: Abort) {
        let q = t.query;
        let page = self.caps.bank(bank);
        let status = self.reg(page + FSR.offset);
        let control = self.reg(page + SCTLR.offset);
        if status != 0 {
            self.set(page + FSR.offset, status | MULTI);
        } else {
            let mut fsr = if fault == Abort::Permission { 8 } else { 2 };
            if control & CFCFG != 0 {
                fsr |= SS;
                self.stalled |= 1 << bank;
            }
            self.set(page + FSR.offset, fsr);
            self.put(page + FAR.offset, q.iova);
            self.set(
                page + FSYNR0.offset,
                u32::from(q.access == Access::Write) << 4,
            );
            self.set(page + FSYNR1.offset, t.client);
            self.set(
                self.caps.page + CBFRSYNRA.offset + usize::from(bank) * 4,
                u32::from(q.sid),
            );
        }
    }
    /// Translate with cached leaves and latch faults.
    pub fn translate(&mut self, cx: &Ctx, q: Query) -> Result<u64, Abort> {
        match self.find(q.sid) {
            Route::Bypass => Ok(q.iova),
            Route::Abort => {
                self.unmatched(q.sid);
                Err(Abort::Stream)
            }
            Route::Translate(bank) => {
                let result = self.walk(cx, bank, q);
                if let Err(fault @ (Abort::Permission | Abort::Translation)) = result {
                    self.latch(bank, q.into(), fault);
                }
                result
            }
        }
    }
    fn hides(&self, sid: u16) -> bool {
        let Route::Translate(bank) = self.find(sid) else {
            return false;
        };
        self.reg(self.caps.bank(bank) + SCTLR.offset) & CFRE == 0
    }
    /// Execute one DMA operation, splitting at granule boundaries.
    pub fn dma(&mut self, cx: &mut Ctx, mut q: Query, mut data: &mut [u8]) -> Result<(), Abort> {
        while !data.is_empty() {
            let n = data.len().min(4096 - (q.iova as usize & 4095));
            match (self.translate(cx, q), q.access) {
                (Ok(pa), Access::Read) => cx.read(BusAddr(pa), &mut data[..n]),
                (Ok(pa), Access::Write) => cx.write(BusAddr(pa), &data[..n]),
                // The context records the fault but hides it from the
                // master.
                (Err(Abort::Translation | Abort::Permission), access) if self.hides(q.sid) => {
                    if access == Access::Read {
                        data[..n].fill(0);
                    }
                }
                (Err(e), _) => return Err(e),
            }
            q.iova = q.iova.wrapping_add(n as u64);
            data = &mut data[n..];
        }
        Ok(())
    }
    fn irq(&self) -> bool {
        self.reg(GFSR.offset) != 0 && self.reg(SCR0.offset) & 4 != 0
            || (0..self.caps.banks).any(|bank| {
                let page = self.caps.bank(bank);
                self.reg(page + FSR.offset) != 0 && self.reg(page + SCTLR.offset) & CFIE != 0
            })
    }
    fn ecats(&mut self, cx: &Ctx, trigger: u32) {
        let p = TBU_BASE;
        if trigger & 1 == 0 {
            self.set(p + HALT_ACK.offset, self.reg(p + HALT_ACK.offset) & !1);
            return;
        }
        self.queries += 1;
        if self.fault == Some(Injection::Ecats) {
            self.set(p + HALT_ACK.offset, 3);
            return;
        }
        let q = Query {
            sid: FIRST | (self.reg(p + SID_HALT.offset) as u16 & 1023),
            iova: self.pair(p + VA_ADDR.offset),
            access: if trigger & 2 == 0 {
                Access::Read
            } else {
                Access::Write
            },
            privileged: trigger & 64 != 0,
            instruction: trigger & 256 != 0,
        };
        let par = if self.fault == Some(Injection::Stale) {
            self.fault = None;
            1
        } else if self.reg(p + HALT_ACK.offset) & 2 == 0
            || (!self.locked && self.reg(TCU_BASE + HW_VERSION.offset) != 0x0100_0000)
        {
            1
        } else {
            self.translate(cx, q).map_or(1, |pa| pa & !4095)
        };
        self.put(p + TBU_PAR.offset, par);
    }
}

impl Model {
    fn qtb(&mut self, cx: &Ctx, trigger: u32) {
        let p = QTB_BASE;
        self.put(p + STATUS.offset, 0);
        self.put(p + OUTFLD0.offset, 0);
        if trigger & 1 == 0 {
            return;
        }
        self.queries += 1;
        let (stream, kind) = (self.pair(p + INFLD0.offset), self.pair(p + INFLD1.offset));
        // Anything but a shareable non-secure request is not modelled.
        assert_eq!(stream >> 10, 0);
        assert_eq!(kind & 0xffff_ffff_ffff_cff8, 0x408);
        let q = Query {
            sid: FIRST | stream as u16,
            iova: self.pair(p + INFLD2.offset),
            access: if kind & 7 == 1 {
                Access::Write
            } else {
                Access::Read
            },
            privileged: kind & 1 << 13 != 0,
            instruction: kind & 1 << 12 != 0,
        };
        match self.fault {
            Some(Injection::Ecats) => (),
            Some(Injection::Stale) => {
                self.fault = None;
                self.put(p + OUTFLD0.offset, 1);
            }
            _ => {
                // A fault never sets the completion bit.
                match self.translate(cx, q) {
                    Ok(pa) => {
                        self.put(p + OUTFLD0.offset, pa & !4095);
                        self.put(p + STATUS.offset, 1);
                    }
                    Err(_) => self.put(p + OUTFLD0.offset, 1),
                }
            }
        }
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, _cx: &mut Ctx, o: usize) -> u32 {
        if o == LOCK_BASE {
            if self.locked || self.fault == Some(Injection::Lock) {
                return 0;
            }
            self.locked = true;
            return 1;
        }
        if o == TLBGSTATUS.offset {
            return self.busy(Injection::Global).into();
        }
        if Some(o) == self.halt_control() {
            let idle = self.halted() && !self.busy(Injection::LocalHalt);
            return self.reg(o) & !IDLE | if idle { IDLE } else { 0 };
        }
        if (self.caps.bank(0)..self.caps.bank(self.caps.banks)).contains(&o) {
            let r = o % self.caps.page;
            // FORMAT reads as AArch64 whether or not there is a fault.
            if r == FSR.offset {
                return self.reg(o) | 2 << 9;
            }
            if r == TCR2.offset && self.trapped {
                return self.reg(o) | 3 << 5;
            }
            if r == TLBSTATUS.offset {
                return self.busy(Injection::Context).into();
            }
            if r == ATSR.offset {
                return u32::from(self.fault == Some(Injection::Ats));
            }
        }
        self.reg(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        if self.fault == Some(Injection::Reject(o)) {
            self.fault = None;
            return;
        }
        let value = value & !self.absent.get(&o).copied().unwrap_or(0);
        if o == GFSR.offset {
            self.set(o, self.reg(o) & !value);
            return;
        }
        if o == LOCK_BASE {
            self.locked = false;
            return;
        }
        let banks = self.caps.pages * self.caps.page;
        let actlr = o >= banks && o % self.caps.page == ACTLR.offset;
        if self.lockable && actlr && self.reg(ACR.offset) & CACHE_LOCK != 0 {
            return;
        }
        let old = self.reg(o);
        let routes = S2CR.offset..S2CR.offset + 4 * usize::from(self.caps.slots);
        let value = match (self.trapped, value >> 16 & 3) {
            (true, _) if o == SCR0.offset => value & !0x30,
            (true, 1) if routes.contains(&o) => value & !(3 << 16) | 2 << 16,
            (true, 2) if routes.contains(&o) => return,
            _ => value,
        };
        self.set(o, value);
        if o == TLBIALLNSNH.offset {
            self.forget();
        }
        if o == TLBGSYNC.offset || Some(o) == self.halt_control() {
            self.busy = self.lag + 1;
        }
        if o == TBU_BASE + SID_HALT.offset {
            self.set(
                TBU_BASE + HALT_ACK.offset,
                u32::from(value & HALT != 0 && self.fault != Some(Injection::Halt)) * 2,
            );
        }
        if o == QTB_BASE + FENCE.offset {
            let on = value & 1 != 0 && self.fault != Some(Injection::Halt);
            self.set(QTB_BASE + FENCE_ACK.offset, on.into());
        }
        if o == QTB_BASE + TRIGGER.offset {
            self.qtb(cx, value);
        }
        if o == TBU_BASE + TXN_TRIGGER.offset {
            self.ecats(cx, value);
        }
        if !(self.caps.bank(0)..self.caps.bank(self.caps.banks)).contains(&o) {
            return;
        }
        let reg = o % self.caps.page;
        if reg == SCTLR.offset && self.trapped {
            self.set(o, value & !(1 << 12));
        }
        let page = o - reg;
        let bank = ((page - self.caps.bank(0)) / self.caps.page) as u8;
        if reg == RESUME.offset {
            self.stalled &= !(1 << bank);
            self.set(page + FSR.offset, self.reg(page + FSR.offset) & !SS);
            self.resumed.push((bank, value != 0));
        } else if reg == FSR.offset {
            // Only RESUME ends a stall.
            self.set(o, old & !(value & !SS));
        } else if reg == TLBSYNC.offset {
            self.busy = self.lag + 1;
        } else if reg == TLBIASID.offset {
            self.tlb.retain(|l| l.global() || l.asid != value as u16);
            self.links.retain(|l| l.asid != value as u16);
        } else if reg == TLBIALL.offset {
            self.forget();
        } else if reg == TLBIVA.offset + 4 || reg == TLBIVAL.offset + 4 {
            let op = self.pair(o - 4);
            self.invalidations.push(op);
            let (asid, va) = ((op >> 48) as u16, (op << 16) >> 4);
            self.tlb.retain(|l| !l.covers(asid, va));
            if reg == TLBIVA.offset + 4 {
                self.links.retain(|l| !l.covers(asid, va));
            }
        } else if reg == ATS1PR.offset + 4 {
            let query = Query {
                sid: 0,
                iova: self.pair(o - 4),
                access: Access::Read,
                privileged: true,
                instruction: false,
            };
            let par = self.walk(cx, bank, query).map_or(1, |pa| pa & !4095);
            self.put(page + PAR.offset, par);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, value: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, value);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.irq())
    }
}
