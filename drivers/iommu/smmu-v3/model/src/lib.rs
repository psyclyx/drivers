//! # halos-smmu-v3-model
//!
//! A software Arm SMMUv3 implementing [`sim::Device`], derived from the
//! architecture specification (IHI 0070) and checked against QEMU's
//! `hw/arm/smmuv3.c`/`smmu-common.c`:
//!
//! * the page-0/page-1 register file at the driver's [`smmu_v3::regs`]
//!   offsets: ID registers from [`ModelConfig`], `CR0`→`CR0ACK` and
//!   `IRQ_CTRL`→`IRQ_CTRLACK` after [`ModelConfig::ack_delay`], `GBPA` with
//!   its update handshake, `GERROR`/`GERRORN` toggles;
//! * the command queue, consumed on [`tick`](sim::Device::tick) while
//!   `CMDQEN` is acknowledged: `CFGI_STE`/`CD`/`CD_ALL`/`ALL`,
//!   `TLBI_NH_VA` (single and range, honouring `TTL` and `LEAF`),
//!   `TLBI_NH_ASID`/`NH_ALL`/`NSNH_ALL`/`EL2_ALL`/`S12_VMALL`,
//!   `PREFETCH_CFG`, `CMD_SYNC`; any other opcode is `CERROR_ILL`
//!   (`GERROR.CMDQ_ERR`, the queue stops until acknowledged);
//! * device DMA through the SMMU ([`SmmuModel::dma`]): `GBPA` while
//!   disabled; linear and two-level stream tables; abort, bypass and
//!   stage-1 STEs; linear CD tables; a 4 KiB-granule AArch64 stage-1 walk
//!   checking valid, type, `AF`, `AP[2:1]` (accesses are unprivileged);
//! * caches the driver must invalidate: STEs and CDs (until `CFGI_*`), leaf
//!   TLB entries (until a `TLBI` covers them) and walk-cache entries for
//!   intermediate tables (until a non-leaf `TLBI`), so a missing or wrong
//!   invalidation shows up as a stale translation;
//! * event records written to the event queue (`F_TRANSLATION`,
//!   `F_PERMISSION`, `F_ACCESS` when the CD's `R` is set; `C_BAD_STE`,
//!   `C_BAD_CD`, `C_BAD_STREAMID` with `CR2.RECINVSID`), the overflow
//!   flag when it is full, and the wired interrupts' levels;
//! * fault injection ([`Fault`]) and [`SmmuModel::vanish`].
//!
//! Simplifications: no stage 2 walks, no SubstreamIDs (`SSV` traffic), no
//! two-level CD tables, no PRI queue, no MSIs, no ATS, no stalls; every
//! command completes at the tick after it is published.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::HashMap;
use std::time::Duration;

use hw::{BusAddr, Instant};
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};
use smmu_v3::regs::{
    ARM_SMMU_AIDR, ARM_SMMU_CMDQ_BASE, ARM_SMMU_CMDQ_CONS, ARM_SMMU_CMDQ_PROD, ARM_SMMU_CR0,
    ARM_SMMU_CR0ACK, ARM_SMMU_CR1, ARM_SMMU_CR2, ARM_SMMU_EVTQ_BASE, ARM_SMMU_GBPA,
    ARM_SMMU_GERROR, ARM_SMMU_GERRORN, ARM_SMMU_IDR0, ARM_SMMU_IDR1, ARM_SMMU_IDR2, ARM_SMMU_IDR3,
    ARM_SMMU_IDR4, ARM_SMMU_IDR5, ARM_SMMU_IIDR, ARM_SMMU_IRQ_CTRL, ARM_SMMU_IRQ_CTRLACK,
    ARM_SMMU_STRTAB_BASE, ARM_SMMU_STRTAB_BASE_CFG, REG_WINDOW, evtq_cons, evtq_prod, page1,
};

/// `CR0` bits.
const SMMUEN: u32 = 1 << 0;
const EVTQEN: u32 = 1 << 2;
const CMDQEN: u32 = 1 << 3;
/// `GERROR` bits.
const CMDQ_ERR: u32 = 1 << 0;
const SFM_ERR: u32 = 1 << 8;
/// `GBPA` bits.
const GBPA_ABORT: u32 = 1 << 20;
const GBPA_UPDATE: u32 = 1 << 31;
/// `IRQ_CTRL` bits.
const GERROR_IRQEN: u32 = 1 << 0;
const EVTQ_IRQEN: u32 = 1 << 2;
/// `CR2.RECINVSID`.
const RECINVSID: u32 = 1 << 1;
/// The overflow flag of `EVTQ_PROD`/`CONS`.
const OVF: u32 = 1 << 31;

/// The QEMU-like identification the model reports by default (QEMU 11
/// `smmuv3_init_regs()`, with smaller queues).
pub mod qemu {
    /// `IDR0` as QEMU 11 reports it: two-level stream tables, TERM_MODEL,
    /// no stall, LE tables, VMID16, ASID16, COHACC, AArch64 tables, S1P
    /// and S2P.
    pub const IDR0: u32 = 0x0d44_101b;
    /// `IDR1`: CMDQS/EVTQS (set by the model config), SIDSIZE 16.
    pub const IDR1_SIDSIZE: u32 = 16;
    /// `IDR3`: RIL, BBML2 (and bits 2, 4).
    pub const IDR3: u32 = 0x1414;
    /// `IDR5`: 4K/16K/64K granules, 44-bit OAS.
    pub const IDR5: u32 = 0x74;
}

/// What the model is built as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// `IDR0`.
    pub idr0: u32,
    /// `IDR1.SIDSIZE`.
    pub sid_bits: u32,
    /// `IDR1.CMDQS`.
    pub cmdqs: u32,
    /// `IDR1.EVTQS`.
    pub evtqs: u32,
    /// `IDR3`.
    pub idr3: u32,
    /// `IDR5`.
    pub idr5: u32,
    /// `IIDR`.
    pub iidr: u32,
    /// `CR0` is reported in `CR0ACK` (and `IRQ_CTRL` in `IRQ_CTRLACK`)
    /// this long after the write.
    pub ack_delay: Duration,
    /// The page-1 registers are in page 0 (Cavium CN99xx).
    pub page0_only: bool,
    /// `CR0.SMMUEN` reads as set at reset (firmware left translation on).
    pub enabled_at_reset: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            idr0: qemu::IDR0,
            sid_bits: qemu::IDR1_SIDSIZE,
            cmdqs: 8,
            evtqs: 7,
            idr3: qemu::IDR3,
            idr5: qemu::IDR5,
            iidr: 0,
            ack_delay: Duration::from_micros(5),
            page0_only: false,
            enabled_at_reset: false,
        }
    }
}

/// Faults the device itself can show.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `CR0ACK` stops following `CR0`.
    StuckAck,
    /// Commands stop being consumed.
    StallCmdq,
    /// The next command fetch aborts once (`CERROR_ABT`).
    FetchAbort,
    /// Enter Service Failure Mode (`GERROR.SFM_ERR`).
    ServiceFailure,
    /// `GBPA.Update` never clears.
    StuckGbpa,
}

/// Why a DMA did not complete.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Abort {
    /// Aborted with this event code (recorded in the event queue when the
    /// configuration asks for it).
    Event(u8),
    /// Aborted silently: an abort STE or `GBPA.ABORT`.
    Terminated,
}

/// One cached leaf translation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TlbEntry {
    asid: u16,
    va: u64,
    size: u64,
    level: u8,
    pte: u64,
}

/// One cached intermediate-table pointer: the table at `level` for VAs
/// under `va` (aligned to the region it covers).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct WalkEntry {
    asid: u16,
    level: u8,
    va: u64,
    table: u64,
}

/// A software SMMUv3.
#[derive(Debug)]
pub struct SmmuModel {
    cfg: ModelConfig,
    presence: Presence,
    cr0: u32,
    cr0ack: u32,
    cr0_at: Instant,
    cr1: u32,
    cr2: u32,
    gbpa: u32,
    gbpa_pending: bool,
    irq_ctrl: u32,
    irq_ctrlack: u32,
    irq_at: Instant,
    gerror: u32,
    gerrorn: u32,
    strtab_base: u64,
    strtab_cfg: u32,
    cmdq_base: u64,
    cmdq_prod: u32,
    cmdq_cons: u32,
    evtq_base: u64,
    evtq_prod: u32,
    evtq_cons: u32,
    ste_cache: HashMap<u32, [u64; 8]>,
    cd_cache: HashMap<u32, [u64; 8]>,
    tlb: Vec<TlbEntry>,
    walk: Vec<WalkEntry>,
    stalled: bool,
    fetch_abort: bool,
    gbpa_stuck: bool,
    /// Every command consumed, in order.
    pub commands: Vec<[u64; 2]>,
    /// Every event record written (or dropped on overflow).
    pub events: Vec<[u64; 4]>,
}

fn bits(v: u64, lo: u32, hi: u32) -> u64 {
    (v >> lo) & ((1u64 << (hi - lo + 1)) - 1)
}

impl SmmuModel {
    /// A model built as `cfg`, out of reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let cr0 = if cfg.enabled_at_reset { SMMUEN } else { 0 };
        Self {
            cfg,
            presence: Presence::new(REG_WINDOW),
            cr0,
            cr0ack: cr0,
            cr0_at: Instant::ZERO,
            cr1: 0,
            cr2: 0,
            gbpa: 0,
            gbpa_pending: false,
            irq_ctrl: 0,
            irq_ctrlack: 0,
            irq_at: Instant::ZERO,
            gerror: 0,
            gerrorn: 0,
            strtab_base: 0,
            strtab_cfg: 0,
            cmdq_base: 0,
            cmdq_prod: 0,
            cmdq_cons: 0,
            evtq_base: 0,
            evtq_prod: 0,
            evtq_cons: 0,
            ste_cache: HashMap::new(),
            cd_cache: HashMap::new(),
            tlb: Vec::new(),
            walk: Vec::new(),
            stalled: false,
            fetch_abort: false,
            gbpa_stuck: false,
            commands: Vec::new(),
            events: Vec::new(),
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Inject a device-level fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::StuckAck => self.cr0_at = Instant::from_nanos(u64::MAX),
            Fault::StallCmdq => self.stalled = true,
            Fault::FetchAbort => self.fetch_abort = true,
            Fault::ServiceFailure => self.gerror ^= SFM_ERR & !(self.gerror ^ self.gerrorn),
            Fault::StuckGbpa => self.gbpa_stuck = true,
        }
    }

    /// Leave the bus: every register reads all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// `CR0ACK` as of `now`.
    fn cr0ack(&mut self, now: Instant) -> u32 {
        if now >= self.cr0_at {
            self.cr0ack = self.cr0;
        }
        self.cr0ack
    }

    /// Is translation on (`SMMUEN` acknowledged)?
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.cr0ack & SMMUEN != 0
    }

    fn page1(&self) -> usize {
        page1(self.cfg.page0_only)
    }

    /// Cached STEs (for tests that check invalidation).
    #[must_use]
    pub fn cached_stes(&self) -> usize {
        self.ste_cache.len()
    }

    /// Cached leaf translations.
    #[must_use]
    pub fn cached_translations(&self) -> usize {
        self.tlb.len()
    }

    /// Cached table pointers.
    #[must_use]
    pub fn cached_walks(&self) -> usize {
        self.walk.len()
    }

    // ------------------------------------------------------------------
    // Command queue
    // ------------------------------------------------------------------

    fn cmdq_shift(&self) -> u32 {
        (self.cmdq_base & 0x1f) as u32
    }

    fn process_commands(&mut self, cx: &mut Ctx) {
        if self.cr0ack & CMDQEN == 0 || self.stalled {
            return;
        }
        if (self.gerror ^ self.gerrorn) & CMDQ_ERR != 0 {
            return; // stopped until the error is acknowledged
        }
        let shift = self.cmdq_shift().min(self.cfg.cmdqs);
        let mask = (1u32 << (shift + 1)) - 1;
        let idx_mask = (1u32 << shift) - 1;
        let base = self.cmdq_base & 0x000f_ffff_ffff_ffe0;
        while (self.cmdq_prod & mask) != (self.cmdq_cons & mask) {
            if self.fetch_abort {
                self.fetch_abort = false;
                self.cmdq_cons = (self.cmdq_cons & mask) | (2 << 24);
                self.gerror ^= CMDQ_ERR;
                return;
            }
            let idx = self.cmdq_cons & idx_mask;
            let at = BusAddr(base + u64::from(idx) * 16);
            let cmd = [cx.read_u64_le(at), cx.read_u64_le(at.offset(8))];
            if !self.execute(cx, cmd) {
                // CERROR_ILL: CONS stays on the command.
                self.cmdq_cons = (self.cmdq_cons & mask) | (1 << 24);
                self.gerror ^= CMDQ_ERR;
                return;
            }
            self.commands.push(cmd);
            self.cmdq_cons = (self.cmdq_cons & mask).wrapping_add(1) & mask;
        }
    }

    /// Execute one command; `false` for an illegal one.
    fn execute(&mut self, cx: &mut Ctx, cmd: [u64; 2]) -> bool {
        let op = cmd[0] & 0xff;
        let sid = (cmd[0] >> 32) as u32;
        let asid = (cmd[0] >> 48) as u16;
        match op {
            // PREFETCH_CFG: fetch the STE into the cache.
            0x01 => {
                if let Ok(ste) = self.fetch_ste(cx, sid) {
                    self.ste_cache.insert(sid, ste);
                }
            }
            // CFGI_STE
            0x03 => {
                self.ste_cache.remove(&sid);
            }
            // CFGI_ALL
            0x04 => {
                self.ste_cache.clear();
                self.cd_cache.clear();
            }
            // CFGI_CD / CFGI_CD_ALL (substream 0 only)
            0x05 | 0x06 => {
                self.cd_cache.remove(&sid);
            }
            // TLBI_NH_ASID
            0x11 => {
                self.tlb.retain(|e| e.asid != asid);
                self.walk.retain(|e| e.asid != asid);
            }
            // TLBI_NH_VA
            0x12 => self.tlbi_va(asid, cmd),
            // TLBI_NH_ALL, TLBI_EL2_ALL, TLBI_S12_VMALL, TLBI_NSNH_ALL
            0x10 | 0x20 | 0x28 | 0x30 => {
                self.tlb.clear();
                self.walk.clear();
            }
            // CMD_SYNC
            0x46 => {}
            _ => return false,
        }
        true
    }

    fn tlbi_va(&mut self, asid: u16, cmd: [u64; 2]) {
        let num = bits(cmd[0], 12, 16);
        let scale = bits(cmd[0], 20, 25);
        let leaf = cmd[1] & 1 != 0;
        let ttl = bits(cmd[1], 8, 9) as u8;
        let tg = bits(cmd[1], 10, 11);
        let addr = cmd[1] & !0xfff;
        let (start, end) = if tg == 0 {
            (addr, addr + 1)
        } else {
            // TG = 1: 4 KiB granules (the only granule the model walks).
            (addr, addr + ((num + 1) << scale << 12))
        };
        self.tlb.retain(|e| {
            let hit = e.asid == asid
                && e.va < end
                && start < e.va + e.size
                && (ttl == 0 || e.level == ttl);
            !hit
        });
        if !leaf {
            self.walk.retain(|w| {
                let size = 1u64 << (12 + 9 * (4 - u32::from(w.level)));
                !(w.asid == asid && w.va < end && start < w.va + size)
            });
        }
    }

    // ------------------------------------------------------------------
    // Configuration fetch
    // ------------------------------------------------------------------

    fn fetch_ste(&self, cx: &Ctx, sid: u32) -> Result<[u64; 8], u8> {
        let log2size = self.strtab_cfg & 0x3f;
        let split = (self.strtab_cfg >> 6) & 0x1f;
        let fmt = (self.strtab_cfg >> 16) & 3;
        if u64::from(sid) >> log2size != 0 {
            return Err(0x02); // C_BAD_STREAMID
        }
        let base = self.strtab_base & 0x000f_ffff_ffff_ffc0;
        let at = if fmt == 1 {
            let desc = cx.read_u64_le(BusAddr(base + u64::from(sid >> split) * 8));
            let span = (desc & 0x1f) as u32;
            let l2 = desc & 0x000f_ffff_ffff_ffc0;
            let low = sid & ((1 << split) - 1);
            if span == 0 || u64::from(low) >= 1u64 << (span - 1) {
                return Err(0x02);
            }
            l2 + u64::from(low) * 64
        } else {
            base + u64::from(sid) * 64
        };
        let mut ste = [0u64; 8];
        for (i, q) in ste.iter_mut().enumerate() {
            *q = cx.read_u64_le(BusAddr(at + i as u64 * 8));
        }
        Ok(ste)
    }

    fn ste(&mut self, cx: &Ctx, sid: u32) -> Result<[u64; 8], u8> {
        if let Some(s) = self.ste_cache.get(&sid) {
            return Ok(*s);
        }
        let s = self.fetch_ste(cx, sid)?;
        self.ste_cache.insert(sid, s);
        Ok(s)
    }

    fn cd(&mut self, cx: &Ctx, sid: u32, ste: &[u64; 8]) -> [u64; 8] {
        if let Some(c) = self.cd_cache.get(&sid) {
            return *c;
        }
        let ptr = ste[0] & 0x000f_ffff_ffff_ffc0;
        let mut cd = [0u64; 8];
        for (i, q) in cd.iter_mut().enumerate() {
            *q = cx.read_u64_le(BusAddr(ptr + i as u64 * 8));
        }
        self.cd_cache.insert(sid, cd);
        cd
    }

    // ------------------------------------------------------------------
    // Translation
    // ------------------------------------------------------------------

    /// Translate one access of `sid` at `iova` (no substream,
    /// unprivileged, data). `Ok(pa)` or why it aborted; faults are
    /// recorded as events where the configuration asks.
    pub fn translate(
        &mut self,
        cx: &mut Ctx,
        sid: u32,
        iova: u64,
        write: bool,
    ) -> Result<u64, Abort> {
        if self.cr0ack & SMMUEN == 0 {
            return if self.gbpa & GBPA_ABORT != 0 {
                Err(Abort::Terminated)
            } else {
                Ok(iova)
            };
        }
        let ste = match self.ste(cx, sid) {
            Ok(s) => s,
            Err(code) => {
                if self.cr2 & RECINVSID != 0 {
                    self.record(cx, code, sid, iova, write, 0);
                }
                return Err(Abort::Event(code));
            }
        };
        if ste[0] & 1 == 0 {
            return Err(self.fault(cx, 0x04, sid, iova, write)); // C_BAD_STE
        }
        match bits(ste[0], 1, 3) {
            0b000 => Err(Abort::Terminated),
            0b100 => Ok(iova),
            0b101 => self.translate_s1(cx, sid, &ste, iova, write),
            _ => Err(self.fault(cx, 0x04, sid, iova, write)),
        }
    }

    fn fault(&mut self, cx: &mut Ctx, code: u8, sid: u32, iova: u64, write: bool) -> Abort {
        self.record(cx, code, sid, iova, write, 0);
        Abort::Event(code)
    }

    fn translate_s1(
        &mut self,
        cx: &mut Ctx,
        sid: u32,
        ste: &[u64; 8],
        iova: u64,
        write: bool,
    ) -> Result<u64, Abort> {
        // Only linear CD tables, substreams disabled or S1DSS = SSID0.
        if bits(ste[0], 4, 5) != 0 {
            return Err(self.fault(cx, 0x04, sid, iova, write));
        }
        let cd = self.cd(cx, sid, ste);
        let v = cd[0] >> 31 & 1 != 0;
        let aa64 = cd[0] >> 41 & 1 != 0;
        let tg0 = bits(cd[0], 6, 7);
        let t0sz = bits(cd[0], 0, 5) as u32;
        if !v || !aa64 || tg0 != 0 || !(16..=39).contains(&t0sz) {
            self.cd_cache.remove(&sid);
            return Err(self.fault(cx, 0x0a, sid, iova, write)); // C_BAD_CD
        }
        let record = cd[0] >> 45 & 1 != 0;
        let asid = (cd[0] >> 48) as u16;
        let ttb = cd[1] & 0x000f_ffff_ffff_fff0;
        let epd0 = cd[0] >> 14 & 1 != 0;
        let ias = 64 - t0sz;
        let fault = |m: &mut Self, cx: &mut Ctx, code: u8| {
            if record {
                m.record(cx, code, sid, iova, write, 2);
            }
            Err(Abort::Event(code))
        };
        if epd0 || iova >> ias != 0 {
            return fault(self, cx, 0x10);
        }
        let pte = if let Some(e) = self
            .tlb
            .iter()
            .find(|e| e.asid == asid && e.va <= iova && iova < e.va + e.size)
        {
            (e.pte, e.size)
        } else {
            match self.walk_tables(cx, asid, ttb, ias, iova) {
                Some((pte, level)) => {
                    let size = 1u64 << (12 + 9 * (3 - u32::from(level)));
                    if pte & (1 << 10) == 0 {
                        return fault(self, cx, 0x12); // F_ACCESS
                    }
                    self.tlb.push(TlbEntry {
                        asid,
                        va: iova & !(size - 1),
                        size,
                        level,
                        pte,
                    });
                    (pte, size)
                }
                None => return fault(self, cx, 0x10), // F_TRANSLATION
            }
        };
        let (pte, size) = pte;
        // AP[1] = EL0 access allowed (device traffic is unprivileged),
        // AP[2] = read-only.
        if pte & (1 << 6) == 0 || (write && pte & (1 << 7) != 0) {
            return fault(self, cx, 0x13); // F_PERMISSION
        }
        Ok((pte & 0x0000_ffff_ffff_f000 & !(size - 1)) | (iova & (size - 1)))
    }

    /// The stage-1 walk: the leaf and its level, using and filling the
    /// walk cache for intermediate tables.
    fn walk_tables(
        &mut self,
        cx: &Ctx,
        asid: u16,
        ttb: u64,
        ias: u32,
        iova: u64,
    ) -> Option<(u64, u8)> {
        let levels = (ias - 12).div_ceil(9);
        let start = 4 - levels as u8;
        let mut table = ttb;
        let mut level = start;
        // Resume from the deepest cached table.
        for l in (start + 1..4).rev() {
            let region = 1u64 << (12 + 9 * (4 - u32::from(l)));
            if let Some(w) = self
                .walk
                .iter()
                .find(|w| w.asid == asid && w.level == l && w.va == iova & !(region - 1))
            {
                table = w.table;
                level = l;
                break;
            }
        }
        loop {
            let shift = 12 + 9 * (3 - u32::from(level));
            let bits_here = if level == start { ias - shift } else { 9 };
            let idx = (iova >> shift) & ((1 << bits_here) - 1);
            let pte = cx.read_u64_le(BusAddr(table + idx * 8));
            if pte & 1 == 0 {
                return None;
            }
            let is_table_or_page = pte & 2 != 0;
            if level == 3 {
                return is_table_or_page.then_some((pte, 3));
            }
            if !is_table_or_page {
                // A block: only at levels 1 and 2 with a 4 KiB granule.
                return (level >= 1).then_some((pte, level));
            }
            table = pte & 0x0000_ffff_ffff_f000;
            level += 1;
            let region = 1u64 << (12 + 9 * (4 - u32::from(level)));
            self.walk.push(WalkEntry {
                asid,
                level,
                va: iova & !(region - 1),
                table,
            });
        }
    }

    /// A device's DMA of `data.len()` bytes at `iova` through the SMMU, as
    /// StreamID `sid`: written to memory (`write`) or read from it into
    /// `data`. Stops at the first page that aborts.
    pub fn dma(
        &mut self,
        cx: &mut Ctx,
        sid: u32,
        iova: u64,
        data: &mut [u8],
        write: bool,
    ) -> Result<(), Abort> {
        let mut done = 0usize;
        while done < data.len() {
            let a = iova + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(data.len() - done);
            let pa = self.translate(cx, sid, a, write)?;
            if write {
                cx.write(BusAddr(pa), &data[done..done + n]);
            } else {
                cx.read(BusAddr(pa), &mut data[done..done + n]);
            }
            done += n;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Event queue
    // ------------------------------------------------------------------

    fn record(&mut self, cx: &mut Ctx, code: u8, sid: u32, iova: u64, write: bool, class: u64) {
        let raw = [
            u64::from(code) | (u64::from(sid) << 32),
            (u64::from(!write) << 35) | (class << 40),
            iova,
            0,
        ];
        self.events.push(raw);
        if self.cr0ack & EVTQEN == 0 {
            return;
        }
        let shift = ((self.evtq_base & 0x1f) as u32).min(self.cfg.evtqs);
        let mask = (1u32 << (shift + 1)) - 1;
        let idx_mask = (1u32 << shift) - 1;
        let (p, c) = (self.evtq_prod & mask, self.evtq_cons & mask);
        let full = p & idx_mask == c & idx_mask && p != c;
        if full {
            // Overflow: flag it (once) and drop the record.
            if (self.evtq_prod ^ self.evtq_cons) & OVF == 0 {
                self.evtq_prod ^= OVF;
            }
            return;
        }
        let base = self.evtq_base & 0x000f_ffff_ffff_ffe0;
        let at = base + u64::from(p & idx_mask) * 32;
        for (i, q) in raw.iter().enumerate() {
            cx.write_u64_le(BusAddr(at + i as u64 * 8), *q);
        }
        self.evtq_prod = (self.evtq_prod & OVF) | (p.wrapping_add(1) & mask);
    }
}

impl DwordRegs for SmmuModel {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        let now = cx.now();
        let p1 = self.page1();
        match off {
            o if o == ARM_SMMU_IDR0.offset => self.cfg.idr0,
            o if o == ARM_SMMU_IDR1.offset => {
                (self.cfg.cmdqs << 21) | (self.cfg.evtqs << 16) | self.cfg.sid_bits
            }
            o if o == ARM_SMMU_IDR2.offset || o == ARM_SMMU_IDR4.offset => 0,
            o if o == ARM_SMMU_IDR3.offset => self.cfg.idr3,
            o if o == ARM_SMMU_IDR5.offset => self.cfg.idr5,
            o if o == ARM_SMMU_IIDR.offset => self.cfg.iidr,
            o if o == ARM_SMMU_AIDR.offset => 0,
            o if o == ARM_SMMU_CR0.offset => self.cr0,
            o if o == ARM_SMMU_CR0ACK.offset => self.cr0ack(now),
            o if o == ARM_SMMU_CR1.offset => self.cr1,
            o if o == ARM_SMMU_CR2.offset => self.cr2,
            o if o == ARM_SMMU_GBPA.offset => {
                if self.gbpa_pending && !self.gbpa_stuck {
                    self.gbpa_pending = false;
                    self.gbpa &= !GBPA_UPDATE;
                }
                self.gbpa
            }
            o if o == ARM_SMMU_IRQ_CTRL.offset => self.irq_ctrl,
            o if o == ARM_SMMU_IRQ_CTRLACK.offset => {
                if now >= self.irq_at {
                    self.irq_ctrlack = self.irq_ctrl;
                }
                self.irq_ctrlack
            }
            o if o == ARM_SMMU_GERROR.offset => self.gerror,
            o if o == ARM_SMMU_GERRORN.offset => self.gerrorn,
            o if o == ARM_SMMU_STRTAB_BASE.offset => self.strtab_base as u32,
            o if o == ARM_SMMU_STRTAB_BASE.offset + 4 => (self.strtab_base >> 32) as u32,
            o if o == ARM_SMMU_STRTAB_BASE_CFG.offset => self.strtab_cfg,
            o if o == ARM_SMMU_CMDQ_BASE.offset => self.cmdq_base as u32,
            o if o == ARM_SMMU_CMDQ_BASE.offset + 4 => (self.cmdq_base >> 32) as u32,
            o if o == ARM_SMMU_CMDQ_PROD.offset => self.cmdq_prod,
            o if o == ARM_SMMU_CMDQ_CONS.offset => self.cmdq_cons,
            o if o == ARM_SMMU_EVTQ_BASE.offset => self.evtq_base as u32,
            o if o == ARM_SMMU_EVTQ_BASE.offset + 4 => (self.evtq_base >> 32) as u32,
            o if o == evtq_prod(p1).offset => self.evtq_prod,
            o if o == evtq_cons(p1).offset => self.evtq_cons,
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let now = cx.now();
        let p1 = self.page1();
        let lo = |r: u64| (r & !0xffff_ffff) | u64::from(v);
        let hi = |r: u64| (r & 0xffff_ffff) | (u64::from(v) << 32);
        match off {
            o if o == ARM_SMMU_CR0.offset => {
                self.cr0 = v & 0x1f;
                if self.cr0_at != Instant::from_nanos(u64::MAX) {
                    self.cr0_at = now + self.cfg.ack_delay;
                }
                if v & CMDQEN == 0 {
                    // Disabling the queue drops nothing but stops it.
                }
            }
            o if o == ARM_SMMU_CR1.offset => self.cr1 = v,
            o if o == ARM_SMMU_CR2.offset => self.cr2 = v,
            o if o == ARM_SMMU_GBPA.offset => {
                if v & GBPA_UPDATE != 0 {
                    self.gbpa = (v & GBPA_ABORT) | GBPA_UPDATE;
                    self.gbpa_pending = true;
                }
            }
            o if o == ARM_SMMU_IRQ_CTRL.offset => {
                self.irq_ctrl = v & 7;
                self.irq_at = now + self.cfg.ack_delay;
            }
            o if o == ARM_SMMU_GERRORN.offset => self.gerrorn = v,
            o if o == ARM_SMMU_STRTAB_BASE.offset => self.strtab_base = lo(self.strtab_base),
            o if o == ARM_SMMU_STRTAB_BASE.offset + 4 => self.strtab_base = hi(self.strtab_base),
            o if o == ARM_SMMU_STRTAB_BASE_CFG.offset => self.strtab_cfg = v,
            o if o == ARM_SMMU_CMDQ_BASE.offset => self.cmdq_base = lo(self.cmdq_base),
            o if o == ARM_SMMU_CMDQ_BASE.offset + 4 => self.cmdq_base = hi(self.cmdq_base),
            o if o == ARM_SMMU_CMDQ_PROD.offset => self.cmdq_prod = v,
            o if o == ARM_SMMU_CMDQ_CONS.offset => self.cmdq_cons = v,
            o if o == ARM_SMMU_EVTQ_BASE.offset => self.evtq_base = lo(self.evtq_base),
            o if o == ARM_SMMU_EVTQ_BASE.offset + 4 => self.evtq_base = hi(self.evtq_base),
            o if o == evtq_prod(p1).offset => self.evtq_prod = v,
            o if o == evtq_cons(p1).offset => self.evtq_cons = v,
            _ => {}
        }
    }
}

impl Device for SmmuModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.cr0ack(now);
        if self.presence.is_present() {
            self.process_commands(cx);
        }
        (self.cr0ack != self.cr0 && self.cr0_at != Instant::from_nanos(u64::MAX))
            .then_some(self.cr0_at)
    }

    fn irq_asserted(&self) -> bool {
        let gerror =
            (self.gerror ^ self.gerrorn) & 0x1fd != 0 && self.irq_ctrlack & GERROR_IRQEN != 0;
        let events =
            (self.evtq_prod ^ self.evtq_cons) & !OVF != 0 && self.irq_ctrlack & EVTQ_IRQEN != 0;
        gerror || events
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idrs_and_acks() {
        let mut m = SmmuModel::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0x1000_0000));
        assert_eq!(m.mmio_read(&mut cx, 0, Width::W32) as u32, qemu::IDR0);
        m.mmio_write(&mut cx, ARM_SMMU_CR0.offset, Width::W32, u64::from(CMDQEN));
        assert_eq!(m.mmio_read(&mut cx, ARM_SMMU_CR0ACK.offset, Width::W32), 0);
        cx.set_now(Instant::ZERO + Duration::from_micros(10));
        assert_eq!(
            m.mmio_read(&mut cx, ARM_SMMU_CR0ACK.offset, Width::W32),
            u64::from(CMDQEN)
        );
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, 0, Width::W32), 0xffff_ffff);
    }
}
