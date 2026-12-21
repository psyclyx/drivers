//! Trace Memory Controller with an ATB input and independent DMA table walker.
#![forbid(unsafe_code)]
use coresight_model::{Management, ModelConfig as ManagementConfig};
use coresight_tmc::{
    Kind,
    regs::{
        FIFO, FLUSHMAN, FULL, MEMERR, READY, SCT_GAT_MODE, STOP_ON_FLUSH, TMC_AXICTL, TMC_CTL,
        TMC_DBAHI, TMC_DBALO, TMC_FFCR, TMC_MODE, TMC_RRD, TMC_RRP, TMC_RRPHI, TMC_RSZ, TMC_RWP,
        TMC_RWPHI, TMC_STS, TRIGGERED,
    },
};
use hw::{AmbaId, BusAddr, Reg};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// TMC reset values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Shared identity and authorization.
    pub management: ManagementConfig,
    /// SRAM capacity, ignored for an ETR.
    pub words: u32,
    /// Polls before completing a manual flush.
    pub flush_reads: u8,
    /// Initial AXI attributes.
    pub axi: u32,
}

impl ModelConfig {
    /// Generic CoreSight-400 TMC on a 128-bit bus.
    pub fn new(kind: Kind) -> Self {
        let (devtype, cfg) = match kind {
            Kind::Etb => (0x21, 0),
            Kind::Etr => (0x21, 1),
            Kind::Etf => (0x32, 2),
        };
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x000b_b961),
                devid: [(cfg << 6) | (4 << 8), 0, 0],
                kind: devtype,
                ..ManagementConfig::default()
            },
            words: 1024,
            flush_reads: 2,
            axi: 0,
        }
    }
    /// Select an ETR with programmable initial pointers.
    pub fn etr600() -> Self {
        let mut cfg = Self::new(Kind::Etr);
        cfg.management.pid = AmbaId(0x000b_b9e8);
        cfg.management.devid[0] |= (1 << 16) | (48 << 17);
        cfg
    }
}

/// Hardware event or loss of progress.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Affect the software lock or claim.
    Management(coresight_model::Fault),
    /// Discard the next write to a particular register.
    Ignore(usize),
    /// Set capture enable before the driver takes over.
    Busy,
    /// Hold manual flush.
    StuckFlush(bool),
    /// Hold ready low.
    StuckReady(bool),
    /// Report AXI failure.
    Memory,
    /// Corrupt the write pointer.
    Pointer(u64),
    /// Cross to this write address just after sampling RWP.
    Advance(u64),
    /// Trigger received.
    Triggered,
    /// Complete pending writes after an external stop.
    Stopped,
}

/// Independently driven ATB input and TMC memory master.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Shared lock and claim state.
    pub block: Management,
    regs: [u32; 196],
    sram: Vec<u32>,
    pages: Vec<u64>,
    head: usize,
    used: usize,
    ignore: Option<usize>,
    advance: Option<u64>,
    held: bool,
    waiting: bool,
    delay: u8,
    forwarded: Vec<u32>,
}
impl Model {
    /// Initialize a quiescent TMC.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0u32; 196];
        regs[TMC_STS.offset / 4] = READY;
        regs[TMC_AXICTL.offset / 4] = cfg.axi;
        let words = if cfg.management.devid[0] >> 6 & 3 == 1 {
            0
        } else {
            cfg.words
        };
        regs[TMC_RSZ.offset / 4] = words;
        Self {
            presence: Presence::new(4096),
            cfg,
            block: Management::new(cfg.management),
            regs,
            sram: vec![0; words as usize],
            pages: Vec::new(),
            head: 0,
            used: 0,
            ignore: None,
            advance: None,
            held: false,
            waiting: false,
            delay: 0,
            forwarded: Vec::new(),
        }
    }
    /// Wiring supplied at construction.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate a hardware event.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Management(f) => self.block.inject(f),
            Fault::Ignore(o) => self.ignore = Some(o),
            Fault::Busy => {
                self.set(TMC_CTL, 1);
                self.set(TMC_STS, 0);
            }
            Fault::StuckFlush(on) => self.held = on,
            Fault::StuckReady(on) => self.waiting = on,
            Fault::Memory => self.set(TMC_STS, self.word(TMC_STS) | MEMERR),
            Fault::Advance(p) => self.advance = Some(p),
            Fault::Pointer(p) => self.ptr(TMC_RWP, TMC_RWPHI, p),
            Fault::Triggered => self.set(TMC_STS, self.word(TMC_STS) | TRIGGERED),
            Fault::Stopped => self.set(TMC_STS, self.word(TMC_STS) | READY),
        }
    }
    /// Hot-unplug the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Side-effect-free register snapshot.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(0)
    }
    /// Words transmitted on the ETF output.
    pub fn forwarded(&self) -> &[u32] {
        &self.forwarded
    }
    /// Bases obtained by the ETR descriptor walker in logical order.
    pub fn pages(&self) -> &[u64] {
        &self.pages
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn ptr(&mut self, lo: Reg<u32>, hi: Reg<u32>, a: u64) {
        self.set(lo, a as u32);
        self.set(hi, (a >> 32) as u32);
    }
    fn base(&self) -> u64 {
        u64::from(self.word(TMC_DBALO)) | (u64::from(self.word(TMC_DBAHI)) << 32)
    }
    fn addr(&self, word: usize) -> u64 {
        if self.pages.is_empty() {
            self.base() + 4 * (word as u64)
        } else {
            self.pages[word / 1024] + 4 * ((word % 1024) as u64)
        }
    }
    fn etr(&self) -> bool {
        self.cfg.management.devid[0] >> 6 & 3 == 1
    }
    fn load_pages(&mut self, cx: &mut Ctx) -> bool {
        let mut addr = self.base();
        let pages = self.word(TMC_RSZ) as usize / 1024;
        for _ in 0..=pages.saturating_mul(2) {
            let entry = cx.bus().read_u32_le(BusAddr(addr));
            let base = u64::from(entry >> 4) << 12;
            if entry & 0xc != 0 {
                return false;
            }
            match entry & 3 {
                3 if addr & 4095 == 4092 => addr = base,
                1 | 2 => {
                    self.pages.push(base);
                    if entry & 3 == 1 {
                        return self.pages.len() == pages;
                    }
                    if addr & 4095 == 4092 || self.pages.len() >= pages {
                        return false;
                    }
                    addr += 4;
                }
                _ => return false,
            }
        }
        false
    }
    fn start(&mut self, cx: &mut Ctx) {
        self.set(TMC_STS, 0);
        self.pages.clear();
        self.forwarded.clear();
        self.head = 0;
        self.used = 0;
        if self.etr() {
            if self.word(TMC_AXICTL) & SCT_GAT_MODE != 0 && !self.load_pages(cx) {
                self.set(TMC_STS, MEMERR | READY);
                return;
            }
            let start = self.addr(0);
            self.ptr(TMC_RRP, TMC_RRPHI, start);
            self.ptr(TMC_RWP, TMC_RWPHI, start);
        }
    }
    /// Pulse the TMC FLUSHIN pin after accepting any queued ATB words.
    /// Return whether a running formatter accepted the external flush.
    pub fn flush_in(&mut self) -> bool {
        let ff = self.word(TMC_FFCR);
        if !self.presence.is_present()
            || self.word(TMC_CTL) & 1 == 0
            || self.word(TMC_STS) & READY != 0
            || ff & (1 << 4) == 0
        {
            return false;
        }
        if ff & STOP_ON_FLUSH != 0 {
            self.set(TMC_STS, self.word(TMC_STS) | READY);
        }
        true
    }
    /// Pass complete words along the simulated ATB link. Returns accepted words.
    pub fn offer(&mut self, cx: &mut Ctx, words: &[u32]) -> usize {
        if !self.presence.is_present()
            || self.word(TMC_CTL) & 1 == 0
            || self.word(TMC_STS) & READY != 0
        {
            return 0;
        }
        if self.word(TMC_MODE) == FIFO {
            self.forwarded.extend_from_slice(words);
            return words.len();
        }
        let size = self.word(TMC_RSZ) as usize;
        if size == 0 {
            return 0;
        }
        for &word in words {
            let pos = (self.head + self.used) % size;
            if self.etr() {
                cx.bus().write_u32_le(BusAddr(self.addr(pos)), word);
            } else {
                self.sram[pos] = word;
            }
            if self.used == size {
                self.head = (self.head + 1) % size;
            } else {
                self.used += 1;
            }
        }
        if self.used == size {
            self.set(TMC_STS, self.word(TMC_STS) | FULL);
        }
        if self.etr() {
            self.ptr(TMC_RRP, TMC_RRPHI, self.addr(self.head));
            self.ptr(
                TMC_RWP,
                TMC_RWPHI,
                self.addr((self.head + self.used) % size),
            );
        }
        words.len()
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if let Some(v) = self.block.read(o) {
            return v;
        }
        if o == TMC_RWP.offset
            && let Some(p) = self.advance.take()
        {
            let old = self.word(TMC_RWP);
            self.ptr(TMC_RWP, TMC_RWPHI, p);
            return old;
        }
        if o == TMC_FFCR.offset && self.word(TMC_FFCR) & FLUSHMAN != 0 && !self.held {
            if self.delay == 0 {
                self.set(TMC_FFCR, self.word(TMC_FFCR) & !FLUSHMAN);
                if self.word(TMC_FFCR) & STOP_ON_FLUSH != 0 {
                    self.set(TMC_STS, self.word(TMC_STS) | READY);
                }
            } else {
                self.delay -= 1;
            }
        }
        if o == TMC_STS.offset && self.waiting {
            return self.word(TMC_STS) & !READY;
        }
        if o == TMC_RRD.offset {
            if self.etr() || self.used == 0 || self.word(TMC_STS) & READY == 0 {
                return u32::MAX;
            }
            let v = self.sram[self.head];
            self.head = (self.head + 1) % self.sram.len();
            self.used -= 1;
            return v;
        }
        self.regs.get(o / 4).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) {
            return;
        }
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        if o == TMC_CTL.offset {
            if self.word(TMC_STS) & READY == 0 {
                return;
            }
            self.set(TMC_CTL, v & 1);
            if v & 1 != 0 {
                self.start(cx);
            }
        } else if o == TMC_FFCR.offset {
            self.set(TMC_FFCR, v);
            if v & FLUSHMAN != 0 {
                self.delay = self.cfg.flush_reads;
            }
        } else if self.word(TMC_CTL) == 0
            && (o != TMC_RSZ.offset || self.etr())
            && let Some(word) = self.regs.get_mut(o / 4)
        {
            *word = v;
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
        false
    }
}
