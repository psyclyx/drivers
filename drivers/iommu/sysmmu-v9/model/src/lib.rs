//! SysMMU v9 with banked PMMU configuration, VIDs, a leaf cache,
//! two-level table walks, access faults and injected register failures.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
mod capture;
pub mod protected;
pub use capture::{WalkError, dma_pages};
use hw::BusAddr;
use iommu::Access;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
use sysmmu_v9::{
    Direction, Match, Prefetch, Stream, Tlb,
    regs::vm,
    regs::{
        ALL_INV_VM, ATTRIBUTE_VM, CTRL_VM, FAULT_CLEAR_VM, FAULT_INFO0_VM, FAULT_INFO1_VM,
        FAULT_INFO2_VM, FAULT_STATUS_VM, FAULT_VA_VM, FLPT_BASE_VM, INV_END_VM, INV_START_VM,
        NUM_CONTEXT, NUM_CONTEXT_PER_VM, PMMU_INDICATOR, PMMU_INFO, STREAM_CFG, SWALKER_INFO,
        VERSION,
    },
};
/// Programmable unit geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Hardware ID.
    pub version: u16,
    /// VM count.
    pub vms: u8,
    /// Contexts per VM.
    pub contexts: u8,
    /// Private walkers.
    pub private: u8,
    /// 36-bit VA.
    pub wide: bool,
    /// Stream table entries.
    pub entries: u8,
    /// Number of shared TLBs reported by SWALKER_INFO.
    pub shared_tlbs: u16,
    /// Number of private TLBs per PMMU (15-bit field).
    pub private_tlbs: u16,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x9102,
            vms: 4,
            contexts: 1,
            private: 2,
            wide: true,
            entries: 16,
            shared_tlbs: 4,
            private_tlbs: 2,
        }
    }
}
/// Example banked stream selection.
pub const STREAMS: [Stream; 2] = [
    Stream {
        pmmu: 0,
        index: 0,
        tlb: Tlb::DEFAULT,
        filter: None,
    },
    Stream {
        pmmu: 1,
        index: 4,
        tlb: Tlb {
            shared: 1,
            private: 1,
            burst: 16,
            prefetch_private: true,
            direction: Prefetch::Ascending,
            ..Tlb::DEFAULT
        },
        filter: Some(Match {
            id: 45,
            mask: 255,
            direction: Direction::Read,
        }),
    },
];
/// Next register failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Disconnect.
    Gone,
    /// Ignore the next write to a byte offset.
    Ignore(usize),
    /// Reset programmable registers and caches.
    PowerLoss,
}

/// Hardware fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Abort {
    /// No such VID.
    Context,
    /// Unmapped address.
    Page,
    /// Direction not allowed.
    Permission,
}

/// Bus master access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// VM index.
    pub vid: u8,
    /// Private MMU.
    pub pmmu: u8,
    /// Source stream ID.
    pub sid: u32,
    /// AXI transaction ID.
    pub axi: u32,
    /// Virtual address.
    pub address: u64,
    /// Direction.
    pub access: Access,
}

/// A synthetic request crossing bit 32.
pub const REQUEST: Request = Request {
    vid: 1,
    pmmu: 1,
    sid: 45,
    axi: 0xabc,
    address: 0xa_0010_0031,
    access: Access::Read,
};
#[derive(Debug, Clone, Copy)]
struct Entry {
    vid: u8,
    first: u64,
    last: u64,
    pa: u64,
    rights: u32,
}
/// One private/system complex with independently powered registers.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    ignored: Option<usize>,
    regs: BTreeMap<usize, u32>,
    banks: BTreeMap<(u32, usize), u32>,
    tlb: Vec<Entry>,
    /// Inclusive page invalidations by VM, with 4 KiB page numbers.
    pub ranges: Vec<(u8, u32, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct a device with the specified geometry.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(65536),
            ignored: None,
            regs: BTreeMap::new(),
            banks: BTreeMap::new(),
            tlb: Vec::new(),
            ranges: Vec::new(),
        }
    }
    /// Current hardware geometry.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Fail a write, lose power or disappear.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Gone => self.vanish(),
            Injection::Ignore(off) => self.ignored = Some(off),
            Injection::PowerLoss => {
                self.regs.clear();
                self.banks.clear();
                self.tlb.clear();
            }
        }
    }
    /// Stream selection, direction, comparison value and mask.
    #[must_use]
    pub fn stream(&self, pmmu: u8, index: u8) -> [u32; 4] {
        core::array::from_fn(|i| {
            self.banks
                .get(&(
                    u32::from(pmmu),
                    STREAM_CFG.offset + usize::from(index) * 16 + i * 4,
                ))
                .copied()
                .unwrap_or(0)
        })
    }
    /// Register read.
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        if off == VERSION.offset {
            return u32::from(self.cfg.version) << 16;
        }
        if off == NUM_CONTEXT.offset {
            return u32::from(self.cfg.vms);
        }
        if (NUM_CONTEXT_PER_VM.offset..NUM_CONTEXT_PER_VM.offset + 32).contains(&off) {
            return u32::from(self.cfg.contexts);
        }
        if off == SWALKER_INFO.offset {
            return u32::from(self.cfg.shared_tlbs) << 16 | u32::from(self.cfg.private);
        }
        if off == PMMU_INFO.offset {
            return u32::from(self.cfg.entries) << 16
                | u32::from(self.cfg.private_tlbs & 0x7fff) << 1
                | u32::from(self.cfg.wide);
        }
        if (STREAM_CFG.offset..PMMU_INDICATOR.offset).contains(&off) {
            return self
                .banks
                .get(&(self.reg(PMMU_INDICATOR.offset), off))
                .copied()
                .unwrap_or(0);
        }
        self.regs.get(&off).copied().unwrap_or(0)
    }
    /// Direct register injection.
    pub fn set(&mut self, off: usize, value: u32) {
        self.regs.insert(off, value);
    }
    /// Latch a transaction fault, without overwriting a pending address.
    pub fn fault(&mut self, q: Request, status: u32) {
        let vid = q.vid;
        let sr = vm(FAULT_STATUS_VM, vid).offset;
        let prev = self.reg(sr);
        self.set(sr, prev | status);
        if prev != 0 {
            return;
        }
        self.set(vm(FAULT_VA_VM, vid).offset, q.address as u32);
        let mut info = (5 << 16) | 0x303;
        if q.access == Access::Write {
            info |= 1 << 20;
        }
        if self.cfg.wide {
            info |= 1 << 21 | ((q.address >> 32) as u32 & 15) << 22;
        }
        self.set(vm(FAULT_INFO0_VM, vid).offset, info);
        self.set(vm(FAULT_INFO1_VM, vid).offset, q.axi);
        self.set(
            vm(FAULT_INFO2_VM, vid).offset,
            u32::from(q.pmmu) << 24 | (q.sid & 0x00ff_ffff),
        );
    }

    fn walk(&mut self, cx: &Ctx, vid: u8, va: u64) -> Result<Entry, Abort> {
        if va >> (if self.cfg.wide { 36 } else { 32 }) != 0 {
            return Err(Abort::Page);
        }
        if let Some(e) = self
            .tlb
            .iter()
            .find(|e| e.vid == vid && e.first <= va && va <= e.last)
        {
            return Ok(*e);
        }
        let ppn = self.reg(vm(FLPT_BASE_VM, vid).offset) & 0x00ff_ffff;
        let root = u64::from(ppn) << 12;
        let first = cx.read_u32_le(BusAddr(root + (va >> 20) * 4));
        let (pte, mask, rights) = match first & 7 {
            2 => (first, 0x000f_ffff, first >> 4),
            1 => {
                let table = u64::from(first & !63) << 4;
                let pte = cx.read_u32_le(BusAddr(table + ((va >> 12) & 255) * 4));
                let mask = match pte & 3 {
                    1 => 65535,
                    2 => 4095,
                    _ => return Err(Abort::Page),
                };
                (pte, mask, pte >> 2)
            }
            _ => return Err(Abort::Page),
        };
        let e = Entry {
            vid,
            first: va & !mask,
            last: va | mask,
            pa: (u64::from(pte) << 4) & !mask,
            rights: rights & 3,
        };
        self.tlb.push(e);
        Ok(e)
    }
    /// Translate independently of the driver's page table code.
    pub fn translate(&mut self, cx: &Ctx, q: Request) -> Result<u64, Abort> {
        if q.vid >= self.cfg.vms || q.vid >= 8 {
            return Err(Abort::Context);
        }
        if self.reg(vm(CTRL_VM, q.vid).offset) & 1 == 0 {
            return Ok(q.address);
        }
        let Ok(entry) = self.walk(cx, q.vid, q.address) else {
            self.fault(q, 2);
            return Err(Abort::Page);
        };
        let request = if q.access == Access::Read { 1 } else { 2 };
        if self.reg(vm(ATTRIBUTE_VM, q.vid).offset) & 4 != 0 && entry.rights & request == 0 {
            self.fault(q, 4);
            return Err(Abort::Permission);
        }
        Ok(entry.pa + (q.address - entry.first))
    }
    /// Perform a transaction, checking the cache and permissions at each page.
    pub fn dma(&mut self, cx: &mut Ctx, mut q: Request, mut bytes: &mut [u8]) -> Result<(), Abort> {
        while !bytes.is_empty() {
            let pa = self.translate(cx, q)?;
            let size = bytes.len().min(4096 - (q.address as usize & 4095));
            match q.access {
                Access::Read => cx.read(BusAddr(pa), &mut bytes[..size]),
                Access::Write => cx.write(BusAddr(pa), &bytes[..size]),
            }
            bytes = &mut bytes[size..];
            q.address += size as u64;
        }
        Ok(())
    }
    fn irq(&self) -> bool {
        (0..self.cfg.vms.min(8)).any(|v| self.reg(vm(FAULT_STATUS_VM, v).offset) != 0)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _cx: &mut Ctx, off: usize) -> u32 {
        self.reg(off)
    }
    fn write_dword(&mut self, _cx: &mut Ctx, off: usize, value: u32) {
        if self.ignored == Some(off) {
            self.ignored = None;
            return;
        }
        if (STREAM_CFG.offset..PMMU_INDICATOR.offset).contains(&off) {
            self.banks
                .insert((self.reg(PMMU_INDICATOR.offset), off), value);
            return;
        }
        self.set(off, value);
        if off < CTRL_VM.offset {
            return;
        }
        let vid = ((off - CTRL_VM.offset) / 4096) as u8;
        if off == vm(FAULT_CLEAR_VM, vid).offset {
            let status = vm(FAULT_STATUS_VM, vid).offset;
            self.set(status, self.reg(status) & !value);
        }
        if off == vm(ALL_INV_VM, vid).offset && value & 1 != 0 {
            self.tlb.retain(|l| l.vid != vid);
        }
        if off == vm(INV_END_VM, vid).offset && value & 1 != 0 {
            let first = self.reg(vm(INV_START_VM, vid).offset) >> 8;
            let last = value >> 8;
            self.ranges.push((vid, first, last));
            self.tlb.retain(|l| {
                l.vid != vid || l.first >> 12 > u64::from(last) || l.last >> 12 < u64::from(first)
            });
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.irq())
    }
}
