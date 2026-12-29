//! # halos-amd-iommu-model
//!
//! A software AMD IOMMU implementing [`sim::Device`], written from the AMD
//! IOMMU specification and checked against QEMU's `hw/i386/amd_iommu.c`
//! (whose feature register, capability block and status masks the defaults
//! copy), for exercising `halos-amd-iommu` against something that behaves
//! like the hardware:
//!
//! * the register file: `CONTROL`, the device table, command buffer and
//!   event log bases, head and tail pointers, `STATUS` with its run bits
//!   following `CONTROL` and its write-1-to-clear interrupt bits, `EFR`
//!   from a [`ModelConfig`];
//! * DMA translation for the requests tests make on behalf of devices
//!   ([`AmdIommuModel::dma_read`], [`dma_write`](AmdIommuModel::dma_write),
//!   [`translate`](AmdIommuModel::translate)): the device table entry (`V`,
//!   `TV`, mode, `IR`/`IW`, reserved bits), the v1 walk from the DTE's mode
//!   down (permissions ANDed, level-skipping directory entries, next-level-7
//!   large pages of any size), pass-through for mode 0 and for `V` clear;
//! * caches that make a missing invalidation visible: a device table entry
//!   cache and an IOTLB keyed by domain that keep serving stale entries
//!   until `INVALIDATE_DEVTAB_ENTRY`, `INVALIDATE_IOMMU_PAGES` or
//!   `INVALIDATE_IOMMU_ALL`, and with `NpCache` also not-present results;
//! * the command buffer: `COMPLETION_WAIT` stores (and its interrupt
//!   flag), the invalidations, an illegal command logged and the buffer
//!   stopped (`CmdBufRun` clear) until `CmdBufEn` is toggled, optionally a
//!   processing latency;
//! * the event log: `IO_PAGE_FAULT`, `ILLEGAL_DEV_TABLE_ENTRY` and
//!   `ILLEGAL_COMMAND_ERROR` records written to memory, `EVT_INT`, overflow
//!   stopping the log, the interrupt line;
//! * the IOMMU function's configuration space with its capability block;
//! * fault injection: a hung IOMMU, a refused opcode, completion waits
//!   that never store, an IOMMU that vanishes.
//!
//! The model decodes with `amd_iommu::regs` offsets and the `wire` entry
//! layouts, but every behaviour (walk, caches, command semantics, the
//! invalidation range) is written here independently.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::BTreeMap;
use std::time::Duration;

use amd_iommu::regs::{
    Control, MMIO_CMD_BUF_OFFSET, MMIO_CMD_HEAD_OFFSET, MMIO_CMD_TAIL_OFFSET, MMIO_CONTROL_OFFSET,
    MMIO_DEV_TABLE_OFFSET, MMIO_EVT_BUF_OFFSET, MMIO_EVT_HEAD_OFFSET, MMIO_EVT_TAIL_OFFSET,
    MMIO_EXCL_BASE_OFFSET, MMIO_EXCL_LIMIT_OFFSET, MMIO_EXT_FEATURES, MMIO_EXT_FEATURES2,
    MMIO_STATUS_OFFSET, MMIO_WINDOW, Status,
};
use amd_iommu::wire::cmd::{
    CMD_COMPL_WAIT, CMD_INV_ALL, CMD_INV_DEV_ENTRY, CMD_INV_IOMMU_PAGES, CMD_INV_IOTLB_PAGES,
    CMD_INV_IRT, Cmd,
};
use amd_iommu::wire::event::{EVENT_FLAG_PR, EVENT_FLAG_RW, Event, EventKind};
use hw::{BusAddr, Instant, PciId};
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// QEMU's `AMDVI_DEFAULT_EXT_FEATURES`: prefetch, PPR, invalidate-all,
/// guest translation, hardware errors, `GATS` = `HATS` = 2 (six levels),
/// guest APIC.
pub const QEMU_EFR: u64 =
    1 | (1 << 1) | (1 << 4) | (1 << 6) | (1 << 7) | (1 << 8) | (2 << 10) | (2 << 12);
/// QEMU's `AMDVI_CAPAB_FEATURES` without `NpCache`.
pub const QEMU_CAP_HEADER: u32 = 0x0f | (3 << 16) | (1 << 24) | (1 << 25) | (1 << 27) | (1 << 28);
/// `IOMMU_CAP_NPCACHE`.
pub const CAP_NPCACHE: u32 = 1 << 26;
/// Where the model's configuration space puts the capability block.
pub const CAP_OFFSET: u8 = 0x40;

/// Static IOMMU properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The extended feature register.
    pub efr: u64,
    /// `NpCache`: not-present translations are cached too (QEMU sets it).
    pub np_cache: bool,
    /// Firmware left translation and the command buffer on.
    pub firmware_enabled: bool,
    /// Commands are processed this long after the tail write (`None`:
    /// during the write, as QEMU).
    pub cmd_latency: Option<Duration>,
}

impl Default for ModelConfig {
    /// QEMU's `-device amd-iommu` without `NpCache` (so a missing map flush
    /// is not hidden by one).
    fn default() -> Self {
        Self {
            efr: QEMU_EFR,
            np_cache: false,
            firmware_enabled: false,
            cmd_latency: None,
        }
    }
}

impl ModelConfig {
    /// QEMU's IOMMU as it reports itself (with `NpCache`).
    #[must_use]
    pub fn qemu() -> Self {
        Self {
            np_cache: true,
            ..Self::default()
        }
    }
    /// Without `INVALIDATE_IOMMU_ALL` (`FEATURE_IA` clear).
    #[must_use]
    pub fn without_invalidate_all() -> Self {
        Self {
            efr: QEMU_EFR & !(1 << 6),
            ..Self::default()
        }
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Commands are never processed and the run bits never clear.
    Hang,
    /// The next command with this opcode is illegal.
    RejectCommand(u8),
    /// Completion waits complete but never store.
    DropStore,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Commands processed.
    pub commands: u64,
    /// Completion waits that stored.
    pub stores: u64,
    /// `INVALIDATE_DEVTAB_ENTRY` commands.
    pub dte_invalidations: u64,
    /// `INVALIDATE_IOMMU_PAGES` commands.
    pub page_invalidations: u64,
    /// `INVALIDATE_IOTLB_PAGES` commands.
    pub iotlb_invalidations: u64,
    /// `INVALIDATE_INTERRUPT_TABLE` commands.
    pub irt_invalidations: u64,
    /// `INVALIDATE_IOMMU_ALL` commands.
    pub invalidate_all: u64,
    /// Translations answered from the IOTLB.
    pub iotlb_hits: u64,
    /// Translations that walked the tables.
    pub walks: u64,
    /// Events written to the log.
    pub events: u64,
    /// Events dropped (log off or full).
    pub events_dropped: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tlb {
    /// A page: its frame, size, and the access the walk allowed.
    Page {
        base: u64,
        size: u64,
        read: bool,
        write: bool,
    },
    /// A cached not-present result (`NpCache` only).
    NotPresent,
}

/// Why a translation failed: the event to log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Refused {
    kind: EventKind,
    flags: u16,
    address: u64,
}

/// The IOMMU.
#[derive(Debug, Clone)]
pub struct AmdIommuModel {
    cfg: ModelConfig,
    presence: Presence,
    control: u64,
    devtab: u64,
    cmd_base: u64,
    evt_base: u64,
    excl_base: u64,
    excl_limit: u64,
    cmd_head: u32,
    cmd_tail: u32,
    evt_head: u32,
    evt_tail: u32,
    /// The write-1-to-clear bits of `STATUS`.
    status: u32,
    cmd_stopped: bool,
    /// The event log stopped on an overflow; only toggling `EventLogEn`
    /// restarts it (clearing `EVT_OVERFLOW` does not).
    evt_halted: bool,
    dte_cache: BTreeMap<u16, [u64; 4]>,
    tlb: BTreeMap<(u16, u64), Tlb>,
    hang: bool,
    reject: Option<u8>,
    drop_store: bool,
    cmd_due: Option<Instant>,
    stats: Stats,
}

const fn bit(v: u64, b: u32) -> bool {
    (v >> b) & 1 != 0
}

const fn ctl(field: hw::Field<u64>) -> u64 {
    1 << field.shift
}

impl AmdIommuModel {
    /// An IOMMU in its reset state (or as firmware left it).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let control = if cfg.firmware_enabled {
            ctl(Control::IOMMU_EN) | ctl(Control::CMDBUF_EN)
        } else {
            0
        };
        Self {
            presence: Presence::new(MMIO_WINDOW),
            control,
            devtab: 0,
            cmd_base: 0,
            evt_base: 0,
            excl_base: 0,
            excl_limit: 0,
            cmd_head: 0,
            cmd_tail: 0,
            evt_head: 0,
            evt_tail: 0,
            status: 0,
            cmd_stopped: false,
            evt_halted: false,
            dte_cache: BTreeMap::new(),
            tlb: BTreeMap::new(),
            hang: false,
            reject: None,
            drop_store: false,
            cmd_due: None,
            stats: Stats::default(),
            cfg,
        }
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
    /// Is translation on (`CONTROL.IOMMU_EN`)?
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.control & ctl(Control::IOMMU_EN) != 0
    }
    /// The raw `CONTROL`.
    #[must_use]
    pub const fn control(&self) -> u64 {
        self.control
    }
    /// `STATUS` as the driver reads it.
    #[must_use]
    pub fn status(&self) -> u32 {
        let mut s = self.status;
        if self.cmd_running() || self.hang {
            s |= 1 << Status::CMDBUF_RUN.shift;
        }
        if self.evt_running() || self.hang {
            s |= 1 << Status::EVT_RUN.shift;
        }
        s
    }
    /// Device table entries cached.
    #[must_use]
    pub fn cached_dtes(&self) -> usize {
        self.dte_cache.len()
    }
    /// IOTLB entries.
    #[must_use]
    pub fn iotlb_entries(&self) -> usize {
        self.tlb.len()
    }
    /// The IOMMU function's configuration space: AMD's id, class 0806h,
    /// the IOMMU capability at [`CAP_OFFSET`] as QEMU builds it (header,
    /// base `0xfed80000`, range, misc: 40-bit physical, 48-bit virtual).
    #[must_use]
    pub fn config_space(cfg: &ModelConfig) -> ConfigBytes {
        let mut c = ConfigBytes::new()
            .with_id(PciId::new(hw::pci::vendor::AMD, 0x1419))
            .with_class(0x08_0600);
        let header = QEMU_CAP_HEADER | if cfg.np_cache { CAP_NPCACHE } else { 0 };
        let mut body = [0u8; 22];
        // The capability's own first dword is id/next (added by
        // add_capability); the header's upper half is the rest.
        body[0..2].copy_from_slice(&((header >> 16) as u16).to_le_bytes());
        body[2..6].copy_from_slice(&0xfed8_0000u32.to_le_bytes());
        body[10..14].copy_from_slice(&0xff00_0000u32.to_le_bytes());
        body[14..18].copy_from_slice(&((40u32 << 8) | (2 << 5) | (48 << 15)).to_le_bytes());
        let at = c.add_capability(0x0f, 24, &body);
        debug_assert_eq!(at, CAP_OFFSET);
        c
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Hang => self.hang = true,
            Fault::RejectCommand(op) => self.reject = Some(op),
            Fault::DropStore => self.drop_store = true,
        }
    }
    /// The IOMMU leaves the bus: every register reads all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn cmd_running(&self) -> bool {
        self.enabled() && self.control & ctl(Control::CMDBUF_EN) != 0 && !self.cmd_stopped
    }
    fn evt_running(&self) -> bool {
        self.enabled() && self.control & ctl(Control::EVT_LOG_EN) != 0 && !self.evt_halted
    }
    fn entries(base: u64) -> u32 {
        1 << ((base >> 56) & 0xf).clamp(8, 15)
    }

    // ------------------------------------------------------------------
    // Event log
    // ------------------------------------------------------------------

    fn log_event(&mut self, cx: &mut Ctx, d: [u32; 4]) {
        if !self.evt_running() {
            self.stats.events_dropped += 1;
            return;
        }
        let n = Self::entries(self.evt_base);
        let next = (self.evt_tail + 1) % n;
        if next == self.evt_head {
            // Full: the log stops until software restarts it.
            self.status |= 1 << Status::EVT_OVERFLOW.shift;
            self.evt_halted = true;
            self.stats.events_dropped += 1;
            return;
        }
        let addr = (self.evt_base & 0x000f_ffff_ffff_f000) + u64::from(self.evt_tail) * 16;
        let mut b = [0u8; 16];
        for (i, w) in d.iter().enumerate() {
            b[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        cx.write(BusAddr(addr), &b);
        self.evt_tail = next;
        self.status |= 1 << Status::EVT_INT.shift;
        self.stats.events += 1;
    }

    // ------------------------------------------------------------------
    // Translation
    // ------------------------------------------------------------------

    fn dte(&mut self, cx: &Ctx, devid: u16) -> [u64; 4] {
        if let Some(d) = self.dte_cache.get(&devid) {
            return *d;
        }
        let size = ((self.devtab & 0x1ff) + 1) * 4096;
        let off = u64::from(devid) * 32;
        let mut d = [0u64; 4];
        if off < size {
            let base = self.devtab & 0x000f_ffff_ffff_f000;
            for (i, q) in d.iter_mut().enumerate() {
                *q = cx.read_u64_le(BusAddr(base + off + i as u64 * 8));
            }
        }
        if d[0] & 1 != 0 {
            self.dte_cache.insert(devid, d);
        }
        d
    }

    /// Translate a request by `devid` for `iova` as the IOMMU would; the
    /// event it logs on failure is returned (and written to the log).
    pub fn translate(
        &mut self,
        cx: &mut Ctx,
        devid: u16,
        iova: u64,
        write: bool,
    ) -> Result<u64, Event> {
        match self.translate_inner(cx, devid, iova, write) {
            Ok(pa) => Ok(pa),
            Err(r) => {
                let d = Event::encode(r.kind, devid, 0, r.flags, r.address);
                let dte = self.dte_cache.get(&devid).copied().unwrap_or_default();
                let d = if r.kind == EventKind::IoPageFault {
                    Event::encode(r.kind, devid, (dte[1] & 0xffff) as u32, r.flags, r.address)
                } else {
                    d
                };
                self.log_event(cx, d);
                Err(Event::decode(d).expect("typed event"))
            }
        }
    }

    fn translate_inner(
        &mut self,
        cx: &mut Ctx,
        devid: u16,
        iova: u64,
        write: bool,
    ) -> Result<u64, Refused> {
        if !self.enabled() {
            return Ok(iova);
        }
        let rw = if write { EVENT_FLAG_RW } else { 0 };
        let fault = |present: bool| Refused {
            kind: EventKind::IoPageFault,
            flags: rw | if present { EVENT_FLAG_PR } else { 0 },
            address: iova,
        };
        let d = self.dte(cx, devid);
        if d[0] & 1 == 0 {
            return Ok(iova);
        }
        // Reserved bits of quadword 0 (QEMU AMDVI_DTE_QUAD0_RESERVED).
        if d[0] & (0x7c | (1 << 63)) != 0 {
            return Err(Refused {
                kind: EventKind::IllegalDevTableEntry,
                flags: rw,
                address: (self.devtab & !0xfff) + u64::from(devid) * 32,
            });
        }
        if d[0] & 2 == 0 {
            return Err(fault(false));
        }
        let (dr, dw) = (bit(d[0], 61), bit(d[0], 62));
        let mode = ((d[0] >> 9) & 7) as u8;
        if mode == 0 {
            return if (write && dw) || (!write && dr) {
                Ok(iova)
            } else {
                Err(fault(true))
            };
        }
        if mode == 7 {
            return Err(Refused {
                kind: EventKind::IllegalDevTableEntry,
                flags: rw,
                address: (self.devtab & !0xfff) + u64::from(devid) * 32,
            });
        }
        let domid = (d[1] & 0xffff) as u16;
        let page = iova >> 12;
        if let Some(t) = self.tlb.get(&(domid, page)).copied() {
            self.stats.iotlb_hits += 1;
            return match t {
                Tlb::Page {
                    base,
                    size,
                    read,
                    write: w,
                } => {
                    if (write && w) || (!write && read) {
                        Ok(base + (iova & (size - 1)))
                    } else {
                        Err(fault(true))
                    }
                }
                Tlb::NotPresent => Err(fault(false)),
            };
        }
        self.stats.walks += 1;
        let bits = (12 + 9 * u32::from(mode)).min(64);
        if bits < 64 && iova >> bits != 0 {
            return Err(fault(false));
        }
        let shift = |l: u8| 12 + 9 * (u32::from(l) - 1);
        let mut level = mode;
        let mut table = d[0] & 0x000f_ffff_ffff_f000;
        let (mut r, mut w) = (dr, dw);
        loop {
            let idx = (iova >> shift(level)) & 0x1ff;
            let pte = cx.read_u64_le(BusAddr(table + idx * 8));
            if pte & 1 == 0 {
                if self.cfg.np_cache {
                    self.tlb.insert((domid, page), Tlb::NotPresent);
                }
                return Err(fault(false));
            }
            r &= bit(pte, 61);
            w &= bit(pte, 62);
            let nl = ((pte >> 9) & 7) as u8;
            if level == 1 || nl == 0 || nl == 7 {
                let size: u64 = if nl == 7 {
                    1 << ((pte | 0xfff).trailing_ones() + 1)
                } else {
                    1 << shift(level)
                };
                let base = pte & 0x000f_ffff_ffff_f000 & !(size - 1);
                self.tlb.insert(
                    (domid, page),
                    Tlb::Page {
                        base: base + (iova & (size - 1) & !0xfff),
                        size: 4096,
                        read: r,
                        write: w,
                    },
                );
                return if (write && w) || (!write && r) {
                    Ok(base + (iova & (size - 1)))
                } else {
                    Err(fault(true))
                };
            }
            if nl >= level {
                return Err(Refused {
                    kind: EventKind::PageTabHardwareError,
                    flags: rw,
                    address: table + idx * 8,
                });
            }
            level = nl;
            table = pte & 0x000f_ffff_ffff_f000;
        }
    }

    /// A device write of `data` at `iova`, page by page.
    pub fn dma_write(
        &mut self,
        cx: &mut Ctx,
        devid: u16,
        iova: u64,
        data: &[u8],
    ) -> Result<(), Event> {
        let mut off = 0usize;
        while off < data.len() {
            let a = iova + off as u64;
            let n = (4096 - (a & 0xfff) as usize).min(data.len() - off);
            let pa = self.translate(cx, devid, a, true)?;
            cx.write(BusAddr(pa), &data[off..off + n]);
            off += n;
        }
        Ok(())
    }

    /// A device read of `buf.len()` bytes at `iova`, page by page.
    pub fn dma_read(
        &mut self,
        cx: &mut Ctx,
        devid: u16,
        iova: u64,
        buf: &mut [u8],
    ) -> Result<(), Event> {
        let mut off = 0usize;
        while off < buf.len() {
            let a = iova + off as u64;
            let n = (4096 - (a & 0xfff) as usize).min(buf.len() - off);
            let pa = self.translate(cx, devid, a, false)?;
            cx.read(BusAddr(pa), &mut buf[off..off + n]);
            off += n;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Commands
    // ------------------------------------------------------------------

    /// The range an `INVALIDATE_IOMMU_PAGES` address field names (the
    /// specification's Table 14: `S` clear is one page; with `S`, the
    /// trailing ones above bit 12 give the size; from 2^52 it is every
    /// page).
    fn inv_range(field: u64) -> Option<(u64, u64)> {
        let addr = field & !0xfff;
        if field & 1 == 0 {
            return Some((addr, addr + 0xfff));
        }
        let ones = (addr >> 12).trailing_ones() + 12;
        if ones >= 51 {
            return None;
        }
        let size = 1u64 << (ones + 1);
        let first = addr & !(size - 1);
        Some((first, first + (size - 1)))
    }

    fn run_commands(&mut self, cx: &mut Ctx) {
        if self.hang || !self.cmd_running() {
            return;
        }
        let n = Self::entries(self.cmd_base);
        let base = self.cmd_base & 0x000f_ffff_ffff_f000;
        while self.cmd_head != self.cmd_tail {
            let at = base + u64::from(self.cmd_head) * 16;
            let mut b = [0u8; 16];
            cx.read(BusAddr(at), &mut b);
            let c = Cmd::from_bytes(&b);
            let op = c.opcode();
            let legal = self.reject != Some(op)
                && match op {
                    CMD_COMPL_WAIT => {
                        if c.stores() && !self.drop_store {
                            cx.write_u64_le(BusAddr(c.store_address()), c.store_data());
                            self.stats.stores += 1;
                        }
                        if c.0[0] & 2 != 0 {
                            self.status |= 1 << Status::COM_WAIT_INT.shift;
                        }
                        true
                    }
                    CMD_INV_DEV_ENTRY => {
                        self.dte_cache.remove(&c.devid());
                        self.stats.dte_invalidations += 1;
                        true
                    }
                    CMD_INV_IOMMU_PAGES => {
                        let domid = c.domid();
                        match Self::inv_range(c.address_field()) {
                            None => self.tlb.retain(|(d, _), _| *d != domid),
                            Some((first, last)) => self.tlb.retain(|(d, p), _| {
                                *d != domid || *p < first >> 12 || *p > last >> 12
                            }),
                        }
                        self.stats.page_invalidations += 1;
                        true
                    }
                    CMD_INV_IOTLB_PAGES => {
                        self.stats.iotlb_invalidations += 1;
                        true
                    }
                    CMD_INV_IRT => {
                        self.stats.irt_invalidations += 1;
                        true
                    }
                    CMD_INV_ALL if self.cfg.efr & (1 << 6) != 0 => {
                        self.dte_cache.clear();
                        self.tlb.clear();
                        self.stats.invalidate_all += 1;
                        true
                    }
                    _ => false,
                };
            if !legal {
                if self.reject == Some(op) {
                    self.reject = None;
                }
                // ILLEGAL_COMMAND_ERROR, and the buffer stops here.
                let d = Event::encode(EventKind::IllegalCommand, 0, 0, 0, at);
                self.log_event(cx, d);
                self.cmd_stopped = true;
                return;
            }
            self.stats.commands += 1;
            self.cmd_head = (self.cmd_head + 1) % n;
        }
    }

    fn kick(&mut self, cx: &mut Ctx) {
        match self.cfg.cmd_latency {
            None => self.run_commands(cx),
            Some(d) => {
                let due = cx.now() + d;
                self.cmd_due = Some(due);
                cx.wake_at(due);
            }
        }
    }

    fn write_control(&mut self, cx: &mut Ctx, v: u64) {
        let was_cmd = self.control & ctl(Control::CMDBUF_EN) != 0;
        let was_log = self.control & ctl(Control::EVT_LOG_EN) != 0;
        self.control = v;
        if !was_log && v & ctl(Control::EVT_LOG_EN) != 0 {
            self.evt_halted = false;
        }
        if !was_cmd && v & ctl(Control::CMDBUF_EN) != 0 {
            self.cmd_stopped = false;
        }
        self.kick(cx);
    }
}

impl DwordRegs for AmdIommuModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        let q = |v: u64, o: usize, at: usize| if o == at { v as u32 } else { (v >> 32) as u32 };
        let o8 = offset & !7;
        match o8 {
            o if o == MMIO_DEV_TABLE_OFFSET.offset => q(self.devtab, offset, o),
            o if o == MMIO_CMD_BUF_OFFSET.offset => q(self.cmd_base, offset, o),
            o if o == MMIO_EVT_BUF_OFFSET.offset => q(self.evt_base, offset, o),
            o if o == MMIO_CONTROL_OFFSET.offset => q(self.control, offset, o),
            o if o == MMIO_EXCL_BASE_OFFSET.offset => q(self.excl_base, offset, o),
            o if o == MMIO_EXCL_LIMIT_OFFSET.offset => q(self.excl_limit, offset, o),
            o if o == MMIO_EXT_FEATURES.offset => q(self.cfg.efr, offset, o),
            o if o == MMIO_EXT_FEATURES2.offset => 0,
            o if o == MMIO_CMD_HEAD_OFFSET.offset => q(u64::from(self.cmd_head << 4), offset, o),
            o if o == MMIO_CMD_TAIL_OFFSET.offset => q(u64::from(self.cmd_tail << 4), offset, o),
            o if o == MMIO_EVT_HEAD_OFFSET.offset => q(u64::from(self.evt_head << 4), offset, o),
            o if o == MMIO_EVT_TAIL_OFFSET.offset => q(u64::from(self.evt_tail << 4), offset, o),
            o if o == MMIO_STATUS_OFFSET.offset => q(u64::from(self.status()), offset, o),
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let set = |r: &mut u64, offset: usize, at: usize, v: u32| {
            if offset == at {
                *r = (*r & !0xffff_ffff) | u64::from(v);
            } else {
                *r = (*r & 0xffff_ffff) | (u64::from(v) << 32);
            }
        };
        let ptr = |v: u32, entries: u32| ((v & 0x7fff0) >> 4) % entries;
        let o8 = offset & !7;
        let high = offset != o8;
        match o8 {
            o if o == MMIO_DEV_TABLE_OFFSET.offset => set(&mut self.devtab, offset, o, v),
            o if o == MMIO_CMD_BUF_OFFSET.offset => {
                set(&mut self.cmd_base, offset, o, v);
                self.cmd_head = 0;
                self.cmd_tail = 0;
            }
            o if o == MMIO_EVT_BUF_OFFSET.offset => {
                set(&mut self.evt_base, offset, o, v);
                self.evt_head = 0;
                self.evt_tail = 0;
            }
            o if o == MMIO_CONTROL_OFFSET.offset => {
                let mut c = self.control;
                set(&mut c, offset, o, v);
                self.write_control(cx, c);
            }
            o if o == MMIO_EXCL_BASE_OFFSET.offset => set(&mut self.excl_base, offset, o, v),
            o if o == MMIO_EXCL_LIMIT_OFFSET.offset => set(&mut self.excl_limit, offset, o, v),
            o if o == MMIO_CMD_HEAD_OFFSET.offset && !high => {
                self.cmd_head = ptr(v, Self::entries(self.cmd_base));
            }
            o if o == MMIO_CMD_TAIL_OFFSET.offset && !high => {
                self.cmd_tail = ptr(v, Self::entries(self.cmd_base));
                self.kick(cx);
            }
            o if o == MMIO_EVT_HEAD_OFFSET.offset && !high => {
                self.evt_head = ptr(v, Self::entries(self.evt_base));
            }
            o if o == MMIO_EVT_TAIL_OFFSET.offset && !high => {
                self.evt_tail = ptr(v, Self::entries(self.evt_base));
            }
            o if o == MMIO_STATUS_OFFSET.offset && !high => {
                // QEMU's w1cmask 0x67 plus the GA log bits.
                self.status &= !(v & Status::ACK);
            }
            _ => {}
        }
    }
}

impl Device for AmdIommuModel {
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
        if let Some(due) = self.cmd_due {
            if cx.now() >= due {
                self.cmd_due = None;
                self.run_commands(cx);
            } else {
                return Some(due);
            }
        }
        None
    }

    fn irq_asserted(&self) -> bool {
        let pending =
            self.status & ((1 << Status::EVT_INT.shift) | (1 << Status::EVT_OVERFLOW.shift)) != 0;
        self.presence.is_present() && self.control & ctl(Control::EVT_INT_EN) != 0 && pending
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inv_ranges_match_the_driver() {
        use amd_iommu::wire::cmd::{decode_inv_address, inv_address};
        for (a, l) in [
            (0u64, 0xfffu64),
            (0x2000, 0x3fff),
            (0x4000_0000, 0x401f_ffff),
            (0x1f_f000, 0x20_0fff),
        ] {
            let f = inv_address(a, l);
            let (first, size) = decode_inv_address(f).unwrap();
            assert_eq!(AmdIommuModel::inv_range(f), Some((first, first + size - 1)));
        }
        assert_eq!(AmdIommuModel::inv_range(inv_address(0, u64::MAX)), None);
    }

    #[test]
    fn config_space_has_the_capability() {
        use hw::PciConfig;
        let c = AmdIommuModel::config_space(&ModelConfig::qemu());
        let h = c.read32(u16::from(CAP_OFFSET));
        assert_eq!(h & 0xff, 0x0f);
        assert_ne!(h & CAP_NPCACHE, 0);
        assert_eq!(c.read32(u16::from(CAP_OFFSET) + 4), 0xfed8_0000);
        assert_eq!(c.read32(u16::from(CAP_OFFSET) + 0x10) >> 15 & 0x7f, 48);
    }
}
