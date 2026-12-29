//! # halos-intel-iommu-model
//!
//! A software Intel VT-d remapping unit implementing [`sim::Device`],
//! written from the VT-d specification and checked against QEMU's
//! `hw/i386/intel_iommu.c` (whose register offsets and capability values
//! the defaults copy), for exercising `halos-intel-iommu` against something
//! that behaves like the hardware:
//!
//! * the register file: `VER`, `CAP`/`ECAP` from a [`ModelConfig`], the
//!   `GCMD`/`GSTS` handshakes (`SRTP` latches `RTADDR`, `TE`, `QIE`,
//!   `WBF`), `PMEN`, the fault status, control and event registers;
//! * DMA translation for the requests tests make on behalf of devices
//!   ([`IommuModel::dma_read`], [`dma_write`](IommuModel::dma_write),
//!   [`translate`](IommuModel::translate)): the legacy-mode walk (root
//!   entry, context entry, 3- to 5-level second-level table, 2 MiB/1 GiB
//!   pages, permissions ANDed down the walk, pass-through), with the
//!   legacy fault reasons;
//! * caches that make a missing invalidation visible: a context cache and
//!   an IOTLB that keep serving stale entries until invalidated, and under
//!   caching mode also cache not-present results (context entries tagged
//!   domain 0, translations per domain), as the specification allows;
//! * register-based (`CCMD`, `IVA`/`IOTLB` at `ECAP.IRO`) and queued
//!   invalidation (context, IOTLB, wait descriptors with status write;
//!   anything else malformed raises `IQE` and stops the queue until it is
//!   cleared), optionally completing after a latency;
//! * fault recording into `CAP.NFR + 1` records at `CAP.FRO`, with `PPF`,
//!   `FRI`, overflow and `FPD`, and the fault event (`FECTL.IM`/`IP`);
//! * fault injection: handshakes that never complete, a descriptor type
//!   rejected with `IQE`, a unit that vanishes.
//!
//! The model decodes with `intel_iommu::regs` offsets and `wire` entry
//! layouts, but every behaviour is written here independently.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::BTreeMap;
use std::time::Duration;

use hw::{BusAddr, Instant};
use intel_iommu::regs::{
    Cap, DMAR_CAP_REG, DMAR_CCMD_REG, DMAR_ECAP_REG, DMAR_FEADDR_REG, DMAR_FECTL_REG,
    DMAR_FEDATA_REG, DMAR_FEUADDR_REG, DMAR_FSTS_REG, DMAR_GCMD_REG, DMAR_GSTS_REG, DMAR_ICS_REG,
    DMAR_IQA_REG, DMAR_IQER_REG, DMAR_IQH_REG, DMAR_IQT_REG, DMAR_IRTA_REG, DMAR_PMEN_REG,
    DMAR_RTADDR_REG, DMAR_VER_REG, Ecap,
};
use intel_iommu::wire::fault::{Access, FaultRecord, reason};
use intel_iommu::wire::{Desc, SourceId};
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// QEMU's `DMAR_IOTLB_REG_OFFSET`: `ECAP.IRO` = 0xf.
pub const IOTLB_REG_OFFSET: usize = 0xf0;
/// QEMU's `DMAR_FRCD_REG_OFFSET`: `CAP.FRO` = 0x22.
pub const FRCD_REG_OFFSET: usize = 0x220;

/// Static unit properties (the defaults are QEMU's `-device intel-iommu`
/// with `aw-bits=48`, `caching-mode=off`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// `MGAW + 1` (39, 48 or 57). `SAGAW` offers every depth up to it.
    pub aw_bits: u8,
    /// `CAP.CM`.
    pub caching_mode: bool,
    /// `CAP.RWBF`.
    pub rwbf: bool,
    /// `CAP.PSI`.
    pub psi: bool,
    /// `CAP.MAMV`.
    pub mamv: u8,
    /// `CAP.SLLPS` (bit 0 = 2 MiB, bit 1 = 1 GiB).
    pub large_pages: u8,
    /// `CAP.NFR + 1`: number of fault recording registers.
    pub fault_records: u8,
    /// `CAP.ND` (domains = `2^(4 + 2 * ND)`).
    pub nd: u8,
    /// `CAP.DRD` and `CAP.DWD`.
    pub drain: bool,
    /// `CAP.ESRTPS`.
    pub esrtps: bool,
    /// `CAP.PLMR | CAP.PHMR`, with `PMEN.EPM` set at reset.
    pub pmr: bool,
    /// `ECAP.QI`.
    pub queued_invalidation: bool,
    /// `ECAP.PT`.
    pub pass_through: bool,
    /// `ECAP.C`.
    pub coherent: bool,
    /// Firmware left translation on with this root table address.
    pub firmware_translation: Option<u64>,
    /// Queued invalidations complete this long after the `IQT` write
    /// (`None`: during the write, as QEMU).
    pub queue_latency: Option<Duration>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            aw_bits: 48,
            caching_mode: false,
            rwbf: false,
            psi: true,
            mamv: 18,
            large_pages: 0b11,
            fault_records: 1,
            nd: 6,
            drain: true,
            esrtps: false,
            pmr: false,
            queued_invalidation: true,
            pass_through: true,
            coherent: false,
            firmware_translation: None,
            queue_latency: None,
        }
    }
}

impl ModelConfig {
    /// QEMU with `caching-mode=on`.
    #[must_use]
    pub fn caching_mode() -> Self {
        Self {
            caching_mode: true,
            ..Self::default()
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `GSTS` stops following `GCMD`, `ICC`/`IVT` never clear, and queued
    /// descriptors are never processed.
    Hang,
    /// The next queued descriptor of this type raises `IQE` (`IQEI` 1).
    RejectDescriptor(u8),
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Context-cache invalidations (register or queued).
    pub context_invalidations: u64,
    /// IOTLB invalidations (register or queued).
    pub iotlb_invalidations: u64,
    /// Write-buffer flushes.
    pub write_buffer_flushes: u64,
    /// Queued descriptors processed.
    pub descriptors: u64,
    /// Wait descriptors whose status was written.
    pub waits: u64,
    /// Faults recorded.
    pub faults: u64,
    /// Faults dropped (overflow or `FPD`).
    pub faults_dropped: u64,
    /// Translations answered from the IOTLB.
    pub iotlb_hits: u64,
    /// Translations that walked the tables.
    pub walks: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ctxt {
    /// Translated: domain, depth (aw), table.
    Walk {
        did: u16,
        aw: u8,
        table: u64,
        fpd: bool,
    },
    /// Pass-through.
    PassThrough { did: u16, fpd: bool },
    /// Cached not-present or invalid (caching mode only), with the reason.
    Bad { reason: u8 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tlb {
    /// A 4 KiB page frame and the access allowed.
    Page { frame: u64, read: bool, write: bool },
    /// A cached not-present result (caching mode only).
    NotPresent,
}

/// The remapping unit.
#[derive(Debug, Clone)]
pub struct IommuModel {
    cfg: ModelConfig,
    presence: Presence,
    cap: u64,
    ecap: u64,
    gsts: u32,
    rtaddr: u64,
    /// The root table latched by `SRTP`.
    root: Option<u64>,
    ccmd: u64,
    fsts: u32,
    fectl: u32,
    fedata: u32,
    feaddr: u32,
    feuaddr: u32,
    pmen: u32,
    iqa: u64,
    iqh: u32,
    iqt: u32,
    ics: u32,
    iqer: u64,
    irta: u64,
    iva: u64,
    iotlb: u64,
    frcd: Vec<[u32; 4]>,
    next_frcd: usize,
    context_cache: BTreeMap<u16, Ctxt>,
    tlb: BTreeMap<(u16, u64), Tlb>,
    hang: bool,
    reject: Option<u8>,
    queue_due: Option<Instant>,
    stats: Stats,
}

const fn bit(v: u64, b: u32) -> bool {
    (v >> b) & 1 != 0
}

impl IommuModel {
    /// A unit in its reset state (or as firmware left it).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let aw = cfg.aw_bits.clamp(39, 57);
        let mut sagaw = 1 << 1;
        if aw >= 48 {
            sagaw |= 1 << 2;
        }
        if aw >= 57 {
            sagaw |= 1 << 3;
        }
        let nfr = usize::from(cfg.fault_records.max(1));
        let cap = Cap(0)
            .with(Cap::ND, u64::from(cfg.nd.min(6)))
            .with(Cap::RWBF, cfg.rwbf.into())
            .with(Cap::PLMR, cfg.pmr.into())
            .with(Cap::PHMR, cfg.pmr.into())
            .with(Cap::CM, cfg.caching_mode.into())
            .with(Cap::SAGAW, sagaw)
            .with(Cap::MGAW, u64::from(aw - 1))
            .with(Cap::FRO, (FRCD_REG_OFFSET / 16) as u64)
            .with(Cap::SLLPS, u64::from(cfg.large_pages & 3))
            .with(Cap::PSI, cfg.psi.into())
            .with(Cap::NFR, (nfr - 1) as u64)
            .with(Cap::MAMV, u64::from(cfg.mamv & 0x3f))
            .with(Cap::DWD, cfg.drain.into())
            .with(Cap::DRD, cfg.drain.into())
            .with(Cap::ESRTPS, cfg.esrtps.into());
        let ecap = Ecap(0)
            .with(Ecap::C, cfg.coherent.into())
            .with(Ecap::QI, cfg.queued_invalidation.into())
            .with(Ecap::PT, cfg.pass_through.into())
            .with(Ecap::IRO, (IOTLB_REG_OFFSET / 16) as u64)
            .with(Ecap::MHMV, 0xf);
        let mut m = Self {
            presence: Presence::new(FRCD_REG_OFFSET + 16 * nfr),
            cap: cap.0,
            ecap: ecap.0,
            gsts: 0,
            rtaddr: 0,
            root: None,
            ccmd: 0,
            fsts: 0,
            fectl: 1 << 31,
            fedata: 0,
            feaddr: 0,
            feuaddr: 0,
            pmen: if cfg.pmr { (1 << 31) | 1 } else { 0 },
            iqa: 0,
            iqh: 0,
            iqt: 0,
            ics: 0,
            iqer: 0,
            irta: 0,
            iva: 0,
            iotlb: 0,
            frcd: vec![[0; 4]; nfr],
            next_frcd: 0,
            context_cache: BTreeMap::new(),
            tlb: BTreeMap::new(),
            hang: false,
            reject: None,
            queue_due: None,
            stats: Stats::default(),
            cfg,
        };
        if let Some(rt) = m.cfg.firmware_translation {
            m.rtaddr = rt;
            m.root = Some(rt);
            m.gsts = (1 << 31) | (1 << 30);
        }
        m
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Counters.
    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }
    /// Is translation on (`GSTS.TES`)?
    #[must_use]
    pub const fn translating(&self) -> bool {
        self.gsts & (1 << 31) != 0
    }
    /// Is queued invalidation on (`GSTS.QIES`)?
    #[must_use]
    pub const fn queue_enabled(&self) -> bool {
        self.gsts & (1 << 26) != 0
    }
    /// The latched root table address.
    #[must_use]
    pub const fn root_table(&self) -> Option<u64> {
        self.root
    }
    /// `FSTS` as the driver would read it.
    #[must_use]
    pub fn fsts(&self) -> u32 {
        self.fsts_value()
    }
    /// Number of IOTLB entries cached (for assertions).
    #[must_use]
    pub fn iotlb_entries(&self) -> usize {
        self.tlb.len()
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Hang => self.hang = true,
            Fault::RejectDescriptor(t) => self.reject = Some(t),
        }
    }
    /// Leave the bus: every register reads all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn fsts_value(&self) -> u32 {
        let pending = self.frcd.iter().any(|r| r[3] & (1 << 31) != 0);
        (self.fsts & !0b10) | if pending { 0b10 } else { 0 }
    }

    // ------------------------------------------------------------------
    // Translation
    // ------------------------------------------------------------------

    fn sagaw(&self) -> u64 {
        Cap(self.cap).get(Cap::SAGAW)
    }

    fn mgaw(&self) -> u32 {
        Cap(self.cap).get(Cap::MGAW) as u32 + 1
    }

    /// Read and decode `sid`'s context, through the context cache.
    fn context(&mut self, cx: &Ctx, sid: SourceId) -> Ctxt {
        if let Some(c) = self.context_cache.get(&sid.0) {
            return *c;
        }
        let Some(root) = self.root else {
            return Ctxt::Bad {
                reason: reason::ROOT_NOT_PRESENT,
            };
        };
        let re = cx.read_u64_le(BusAddr(root + u64::from(sid.bus()) * 16));
        let c = if re & 1 == 0 {
            Ctxt::Bad {
                reason: reason::ROOT_NOT_PRESENT,
            }
        } else {
            let ctp = re & !0xfff;
            let at = BusAddr(ctp + u64::from(sid.devfn()) * 16);
            let lo = cx.read_u64_le(at);
            let hi = cx.read_u64_le(at.offset(8));
            let did = ((hi >> 8) & 0xffff) as u16;
            let aw = (hi & 7) as u8;
            let fpd = bit(lo, 1);
            if lo & 1 == 0 {
                Ctxt::Bad {
                    reason: reason::CONTEXT_NOT_PRESENT,
                }
            } else if self.sagaw() & (1 << aw) == 0 || aw == 0 {
                Ctxt::Bad {
                    reason: reason::INVALID_CONTEXT,
                }
            } else {
                match (lo >> 2) & 3 {
                    0 | 1 => Ctxt::Walk {
                        did,
                        aw,
                        table: lo & !0xfff,
                        fpd,
                    },
                    2 if bit(self.ecap, 6) => Ctxt::PassThrough { did, fpd },
                    _ => Ctxt::Bad {
                        reason: reason::INVALID_CONTEXT,
                    },
                }
            }
        };
        // Valid entries are always cacheable; not-present and erroneous
        // ones only under caching mode (VT-d §6.1).
        if !matches!(c, Ctxt::Bad { .. }) || self.cfg.caching_mode {
            self.context_cache.insert(sid.0, c);
        }
        c
    }

    /// Walk `table` (depth `aw`) for `iova`: the 4 KiB frame and the
    /// rights, or `None` for a not-present entry; `Err` for a malformed one.
    fn walk(
        &self,
        cx: &Ctx,
        table: u64,
        aw: u8,
        iova: u64,
    ) -> Result<Option<(u64, bool, bool)>, u8> {
        let levels = u32::from(aw) + 2;
        let mut t = table;
        let (mut r, mut w) = (true, true);
        for level in (1..=levels).rev() {
            let shift = 12 + 9 * (level - 1);
            let idx = (iova >> shift) & 511;
            let pte = cx.read_u64_le(BusAddr(t + idx * 8));
            if pte.trailing_zeros() >= 2 {
                return Ok(None);
            }
            r &= bit(pte, 0);
            w &= bit(pte, 1);
            let addr = pte & 0x000f_ffff_ffff_f000;
            let large = level > 1 && bit(pte, 7);
            if large {
                let ok = match level {
                    2 => self.cfg.large_pages & 1 != 0,
                    3 => self.cfg.large_pages & 2 != 0,
                    _ => false,
                };
                if !ok || addr & ((1 << shift) - 1) != 0 {
                    return Err(reason::RESERVED_PTE);
                }
            }
            if level == 1 || large {
                let off = iova & ((1 << shift) - 1) & !0xfff;
                return Ok(Some((addr + off, r, w)));
            }
            t = addr;
        }
        unreachable!("the loop returns at level 1")
    }

    /// Translate a request from `sid` at `iova`: the physical address, or
    /// the fault (which is also recorded, unless the context disables
    /// fault processing).
    pub fn translate(
        &mut self,
        cx: &mut Ctx,
        sid: SourceId,
        iova: u64,
        access: Access,
    ) -> Result<u64, FaultRecord> {
        if !self.translating() {
            return Ok(iova);
        }
        let fault = |reason| FaultRecord {
            reason,
            source: sid,
            addr: iova & !0xfff,
            access,
            pasid: None,
        };
        let (did, aw, table, fpd) = match self.context(cx, sid) {
            Ctxt::Bad { reason } => {
                let f = fault(reason);
                self.record(cx, f, false);
                return Err(f);
            }
            Ctxt::PassThrough { .. } => return Ok(iova),
            Ctxt::Walk {
                did,
                aw,
                table,
                fpd,
            } => (did, aw, table, fpd),
        };
        let width = (30 + 9 * u32::from(aw)).min(self.mgaw());
        if width < 64 && iova >> width != 0 {
            let f = fault(reason::BEYOND_MGAW);
            self.record(cx, f, fpd);
            return Err(f);
        }
        let key = (did, iova >> 12);
        let entry = if let Some(e) = self.tlb.get(&key).copied() {
            self.stats.iotlb_hits += 1;
            e
        } else {
            self.stats.walks += 1;
            match self.walk(cx, table, aw, iova) {
                Err(reason) => {
                    let f = fault(reason);
                    self.record(cx, f, fpd);
                    return Err(f);
                }
                Ok(Some((frame, read, write))) => {
                    let e = Tlb::Page { frame, read, write };
                    self.tlb.insert(key, e);
                    e
                }
                Ok(None) => {
                    if self.cfg.caching_mode {
                        self.tlb.insert(key, Tlb::NotPresent);
                    }
                    Tlb::NotPresent
                }
            }
        };
        let deny = match access {
            Access::Read => reason::NO_READ,
            Access::Write => reason::NO_WRITE,
        };
        match entry {
            Tlb::Page { frame, read, write } => {
                let allowed = match access {
                    Access::Read => read,
                    Access::Write => write,
                };
                if allowed {
                    Ok(frame | (iova & 0xfff))
                } else {
                    let f = fault(deny);
                    self.record(cx, f, fpd);
                    Err(f)
                }
            }
            Tlb::NotPresent => {
                let f = fault(deny);
                self.record(cx, f, fpd);
                Err(f)
            }
        }
    }

    /// A device's DMA write of `data` at `iova`, page by page through the
    /// translation. Stops at the first fault.
    pub fn dma_write(
        &mut self,
        cx: &mut Ctx,
        sid: SourceId,
        iova: u64,
        data: &[u8],
    ) -> Result<(), FaultRecord> {
        let mut done = 0;
        while done < data.len() {
            let a = iova + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(data.len() - done);
            let pa = self.translate(cx, sid, a, Access::Write)?;
            cx.write(BusAddr(pa), &data[done..done + n]);
            done += n;
        }
        Ok(())
    }

    /// A device's DMA read into `buf` from `iova`.
    pub fn dma_read(
        &mut self,
        cx: &mut Ctx,
        sid: SourceId,
        iova: u64,
        buf: &mut [u8],
    ) -> Result<(), FaultRecord> {
        let mut done = 0;
        while done < buf.len() {
            let a = iova + done as u64;
            let n = ((0x1000 - (a & 0xfff)) as usize).min(buf.len() - done);
            let pa = self.translate(cx, sid, a, Access::Read)?;
            cx.read(BusAddr(pa), &mut buf[done..done + n]);
            done += n;
        }
        Ok(())
    }

    /// Record a primary fault (QEMU `vtd_report_frcd_fault()`): into the
    /// next record if it is free, else overflow.
    fn record(&mut self, _cx: &Ctx, f: FaultRecord, fpd: bool) {
        if fpd || self.fsts & 1 != 0 {
            self.stats.faults_dropped += 1;
            return;
        }
        let i = self.next_frcd;
        if self.frcd[i][3] & (1 << 31) != 0 {
            self.fsts |= 1; // PFO
            self.stats.faults_dropped += 1;
            return;
        }
        let was_pending = self.fsts_value() & 0b10 != 0;
        self.frcd[i] = f.encode();
        if !was_pending {
            self.fsts = (self.fsts & !(0xff << 8)) | ((i as u32) << 8);
        }
        self.next_frcd = (i + 1) % self.frcd.len();
        self.stats.faults += 1;
        // The fault event: pending, delivered unless masked.
        self.fectl |= 1 << 30;
    }

    // ------------------------------------------------------------------
    // Invalidation
    // ------------------------------------------------------------------

    fn invalidate_context(&mut self, gran: u64, did: u16, sid: u16, fm: u8) -> u64 {
        self.stats.context_invalidations += 1;
        match gran {
            1 => self.context_cache.clear(),
            2 => self.context_cache.retain(|_, c| match c {
                Ctxt::Walk { did: d, .. } | Ctxt::PassThrough { did: d, .. } => *d != did,
                // Cached not-present entries are tagged domain 0.
                Ctxt::Bad { .. } => did != 0,
            }),
            3 => {
                let fm_mask: u16 = match fm & 3 {
                    0 => 0xffff,
                    1 => 0xfffe,
                    2 => 0xfffc,
                    _ => 0xfff8,
                };
                self.context_cache.retain(|s, c| {
                    let tag = match c {
                        Ctxt::Walk { did: d, .. } | Ctxt::PassThrough { did: d, .. } => *d,
                        Ctxt::Bad { .. } => 0,
                    };
                    !(s & fm_mask == sid & fm_mask && tag == did)
                });
            }
            _ => return 0,
        }
        gran
    }

    fn invalidate_iotlb(&mut self, gran: u64, did: u16, addr: u64, am: u8) -> u64 {
        self.stats.iotlb_invalidations += 1;
        match gran {
            1 => self.tlb.clear(),
            2 => self.tlb.retain(|(d, _), _| *d != did),
            3 => {
                let first = (addr >> 12) & !((1u64 << am.min(52)) - 1);
                let last = first + ((1u64 << am.min(52)) - 1);
                self.tlb
                    .retain(|(d, p), _| !(*d == did && *p >= first && *p <= last));
            }
            _ => return 0,
        }
        gran
    }

    /// Run the queue from `IQH` to `IQT` (QEMU `vtd_fetch_inv_desc()`).
    fn process_queue(&mut self, cx: &mut Ctx) {
        if self.hang || !self.queue_enabled() || self.fsts & (1 << 4) != 0 {
            return;
        }
        let base = self.iqa & !0xfff;
        let size = 256u32 << (self.iqa & 7);
        while self.iqh != self.iqt {
            let idx = self.iqh >> 4;
            let mut b = [0u8; 16];
            cx.read(BusAddr(base + u64::from(idx) * 16), &mut b);
            let d = Desc::from_bytes(b);
            let kind = d.kind();
            let ok = if self.reject == Some(kind) {
                self.reject = None;
                false
            } else {
                match kind {
                    1 => {
                        let gran = (d.qw0 >> 4) & 3;
                        self.invalidate_context(
                            gran,
                            ((d.qw0 >> 16) & 0xffff) as u16,
                            ((d.qw0 >> 32) & 0xffff) as u16,
                            ((d.qw0 >> 48) & 3) as u8,
                        ) != 0
                    }
                    2 => {
                        let gran = (d.qw0 >> 4) & 3;
                        self.invalidate_iotlb(
                            gran,
                            ((d.qw0 >> 16) & 0xffff) as u16,
                            d.qw1 & !0xfff,
                            (d.qw1 & 0x3f) as u8,
                        ) != 0
                    }
                    3 | 4 => true,
                    5 => {
                        if let Some((addr, data)) = d.wait_status() {
                            cx.write_u32_le(BusAddr(addr), data);
                            self.stats.waits += 1;
                        }
                        if bit(d.qw0, 4) {
                            self.ics |= 1;
                        }
                        true
                    }
                    _ => false,
                }
            };
            if !ok {
                // IQE: stop at this descriptor until software clears it.
                self.fsts |= 1 << 4;
                self.iqer = (self.iqer & !0xf) | 1;
                return;
            }
            self.stats.descriptors += 1;
            self.iqh = ((idx + 1) % size) << 4;
        }
    }

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------

    fn handle_gcmd(&mut self, cx: &mut Ctx, val: u32) {
        if self.hang {
            return;
        }
        let te = val & (1 << 31) != 0;
        if te != self.translating() {
            self.gsts ^= 1 << 31;
        }
        if val & (1 << 30) != 0 {
            self.root = Some(self.rtaddr & !0xfff);
            self.gsts |= 1 << 30;
            if self.cfg.esrtps {
                self.context_cache.clear();
                self.tlb.clear();
            }
        }
        if val & (1 << 27) != 0 {
            self.stats.write_buffer_flushes += 1;
        }
        let qie = val & (1 << 26) != 0;
        if qie != self.queue_enabled() && self.cfg.queued_invalidation {
            self.gsts ^= 1 << 26;
            self.iqh = 0;
            if qie {
                self.process_queue(cx);
            }
        }
    }

    fn run_queue_or_schedule(&mut self, cx: &mut Ctx) {
        match self.cfg.queue_latency {
            None => self.process_queue(cx),
            Some(d) => {
                let due = cx.now() + d;
                self.queue_due = Some(due);
                cx.wake_at(due);
            }
        }
    }
}

impl DwordRegs for IommuModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        let lo = |v: u64| v as u32;
        let hi = |v: u64| (v >> 32) as u32;
        match offset {
            o if o == DMAR_VER_REG.offset => 0x10,
            o if o == DMAR_CAP_REG.offset => lo(self.cap),
            o if o == DMAR_CAP_REG.offset + 4 => hi(self.cap),
            o if o == DMAR_ECAP_REG.offset => lo(self.ecap),
            o if o == DMAR_ECAP_REG.offset + 4 => hi(self.ecap),
            o if o == DMAR_GSTS_REG.offset => self.gsts,
            o if o == DMAR_RTADDR_REG.offset => lo(self.rtaddr),
            o if o == DMAR_RTADDR_REG.offset + 4 => hi(self.rtaddr),
            o if o == DMAR_CCMD_REG.offset => lo(self.ccmd),
            o if o == DMAR_CCMD_REG.offset + 4 => hi(self.ccmd),
            o if o == DMAR_FSTS_REG.offset => self.fsts_value(),
            o if o == DMAR_FECTL_REG.offset => self.fectl,
            o if o == DMAR_FEDATA_REG.offset => self.fedata,
            o if o == DMAR_FEADDR_REG.offset => self.feaddr,
            o if o == DMAR_FEUADDR_REG.offset => self.feuaddr,
            o if o == DMAR_PMEN_REG.offset => self.pmen,
            o if o == DMAR_IQH_REG.offset => self.iqh,
            o if o == DMAR_IQT_REG.offset => self.iqt,
            o if o == DMAR_IQA_REG.offset => lo(self.iqa),
            o if o == DMAR_IQA_REG.offset + 4 => hi(self.iqa),
            o if o == DMAR_ICS_REG.offset => self.ics,
            o if o == DMAR_IQER_REG.offset => lo(self.iqer),
            o if o == DMAR_IQER_REG.offset + 4 => hi(self.iqer),
            o if o == DMAR_IRTA_REG.offset => lo(self.irta),
            o if o == DMAR_IRTA_REG.offset + 4 => hi(self.irta),
            IOTLB_REG_OFFSET => lo(self.iva),
            o if o == IOTLB_REG_OFFSET + 4 => hi(self.iva),
            o if o == IOTLB_REG_OFFSET + 8 => lo(self.iotlb),
            o if o == IOTLB_REG_OFFSET + 12 => hi(self.iotlb),
            o if o >= FRCD_REG_OFFSET => {
                let r = (o - FRCD_REG_OFFSET) / 16;
                self.frcd[r][(o - FRCD_REG_OFFSET) % 16 / 4]
            }
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let set_lo = |r: &mut u64, v: u32| *r = (*r & !0xffff_ffff) | u64::from(v);
        let set_hi = |r: &mut u64, v: u32| *r = (*r & 0xffff_ffff) | (u64::from(v) << 32);
        match offset {
            o if o == DMAR_GCMD_REG.offset => self.handle_gcmd(cx, v),
            o if o == DMAR_RTADDR_REG.offset => set_lo(&mut self.rtaddr, v),
            o if o == DMAR_RTADDR_REG.offset + 4 => set_hi(&mut self.rtaddr, v),
            o if o == DMAR_CCMD_REG.offset => set_lo(&mut self.ccmd, v),
            o if o == DMAR_CCMD_REG.offset + 4 => {
                set_hi(&mut self.ccmd, v);
                if v & (1 << 31) != 0 && !self.hang {
                    let c = self.ccmd;
                    let gran = (c >> 61) & 3;
                    let done = self.invalidate_context(
                        gran,
                        (c & 0xffff) as u16,
                        ((c >> 16) & 0xffff) as u16,
                        ((c >> 32) & 3) as u8,
                    );
                    self.ccmd = (c & !(1 << 63) & !(3 << 59)) | (done << 59);
                }
            }
            o if o == DMAR_FSTS_REG.offset => {
                // PFO, AFO, APF, IQE, ICE, ITE, PRO are write-1-to-clear.
                let resumed = self.fsts & (1 << 4) != 0 && v & (1 << 4) != 0;
                self.fsts &= !(v & 0xfd);
                if resumed {
                    self.process_queue(cx);
                }
            }
            o if o == DMAR_FECTL_REG.offset => {
                self.fectl = (self.fectl & (1 << 30)) | (v & (1 << 31));
            }
            o if o == DMAR_FEDATA_REG.offset => self.fedata = v,
            o if o == DMAR_FEADDR_REG.offset => self.feaddr = v,
            o if o == DMAR_FEUADDR_REG.offset => self.feuaddr = v,
            o if o == DMAR_PMEN_REG.offset => {
                if self.cfg.pmr && !self.hang {
                    let epm = v & (1 << 31);
                    self.pmen = epm | u32::from(epm != 0);
                }
            }
            o if o == DMAR_IQT_REG.offset => {
                self.iqt = v & 0x7fff0;
                self.run_queue_or_schedule(cx);
            }
            o if o == DMAR_IQA_REG.offset => set_lo(&mut self.iqa, v),
            o if o == DMAR_IQA_REG.offset + 4 => set_hi(&mut self.iqa, v),
            o if o == DMAR_ICS_REG.offset => self.ics &= !(v & 1),
            o if o == DMAR_IRTA_REG.offset => set_lo(&mut self.irta, v),
            o if o == DMAR_IRTA_REG.offset + 4 => set_hi(&mut self.irta, v),
            IOTLB_REG_OFFSET => set_lo(&mut self.iva, v),
            o if o == IOTLB_REG_OFFSET + 4 => set_hi(&mut self.iva, v),
            o if o == IOTLB_REG_OFFSET + 8 => set_lo(&mut self.iotlb, v),
            o if o == IOTLB_REG_OFFSET + 12 => {
                set_hi(&mut self.iotlb, v);
                if v & (1 << 31) != 0 && !self.hang {
                    let r = self.iotlb;
                    let gran = (r >> 60) & 3;
                    let done = self.invalidate_iotlb(
                        gran,
                        ((r >> 32) & 0xffff) as u16,
                        self.iva & !0xfff,
                        (self.iva & 0x3f) as u8,
                    );
                    self.iotlb = (r & !(1 << 63) & !(3 << 57)) | (done << 57);
                }
            }
            o if o >= FRCD_REG_OFFSET => {
                let r = (o - FRCD_REG_OFFSET) / 16;
                if (o - FRCD_REG_OFFSET) % 16 == 12 && v & (1 << 31) != 0 {
                    self.frcd[r][3] &= !(1 << 31);
                }
            }
            _ => {}
        }
    }
}

impl Device for IommuModel {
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
        if let Some(due) = self.queue_due {
            if cx.now() >= due {
                self.queue_due = None;
                self.process_queue(cx);
            } else {
                return Some(due);
            }
        }
        None
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.fectl & (1 << 30) != 0 && self.fectl & (1 << 31) == 0
    }
}
