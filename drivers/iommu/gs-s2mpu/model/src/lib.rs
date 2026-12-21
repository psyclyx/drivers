//! Stage-2 permission checks, descriptor caching, synchronization and
//! latched per-VID faults for the Google S2MPU.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
use gs_s2mpu::regs::{
    ALL_INVALIDATION, CONTEXT_CFG_VALID_VID, CTRL_ERR_RESP_T_PER_VID_SET, CTRL_PROT_EN_PER_VID_SET,
    FAULT_INFO, FAULT_INFO1, FAULT_INFO2, FAULT_PA_HIGH, FAULT_PA_LOW, FAULT_STATUS,
    INTERRUPT_CLEAR, INTERRUPT_ENABLE_PER_VID_SET, INVALIDATION_BARRIER_CMD, L1ENTRY_L2TABLE_ADDR,
    NUM_CONTEXT, RANGE_INVALIDATION, RANGE_INVALIDATION_END_PPN, RANGE_INVALIDATION_START_PPN,
    STATUS, VERSION,
};
use hw::BusAddr;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// First external synchronization window.
pub const SYNC0: usize = 0x10000;
/// Second external synchronization window.
pub const SYNC1: usize = 0x18000;
/// Device configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Revision.
    pub version: u32,
    /// Available protection contexts.
    pub contexts: u8,
    /// Incomplete reads after a sync request.
    pub sync_delay: u16,
    /// Incomplete status reads after invalidation.
    pub busy: u16,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x9000_0001,
            contexts: 2,
            sync_delay: 0,
            busy: 0,
        }
    }
}
/// Injected hardware behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Lose the next N barrier requests.
    Lose(u16),
    /// Stay busy until reset.
    Busy,
    /// Refuse one register write.
    Reject(usize),
    /// Recover a stalled controller.
    Clear,
}
/// Access request presented by an upstream client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Virtual ID.
    pub vid: u8,
    /// Physical byte address.
    pub pa: u64,
    /// PMMU and stream.
    pub stream: u32,
    /// Transaction ID.
    pub axi: u32,
    /// Write access.
    pub write: bool,
}
/// Fault types.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Abort {
    /// Invalid protection descriptor.
    Fetch = 1,
    /// Permission denied.
    Permission = 2,
    /// Unassigned context.
    Context = 4,
}
/// Default test client.
pub const REQUEST: Request = Request {
    vid: 0,
    pa: 0x1000_0000,
    stream: 0x0300_002a,
    axi: 19,
    write: false,
};
/// S2MPU with two optional external barrier windows.
#[derive(Debug)]
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    words: BTreeMap<usize, u32>,
    cache: BTreeMap<(u8, u64), u8>,
    barrier: BTreeMap<usize, u16>,
    idle: u16,
    stall: bool,
    lose: u16,
    reject: Option<usize>,
    commands: usize,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create an idle controller.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0x20000),
            words: BTreeMap::from([
                (VERSION.offset, cfg.version),
                (NUM_CONTEXT.offset, u32::from(cfg.contexts)),
            ]),
            cache: BTreeMap::new(),
            barrier: BTreeMap::new(),
            idle: 0,
            stall: false,
            lose: 0,
            reject: None,
            commands: 0,
        }
    }
    /// Current model parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disconnect this device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject a failure.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Lose(n) => self.lose = n,
            Injection::Busy => self.stall = true,
            Injection::Reject(off) => self.reject = Some(off),
            Injection::Clear => {
                self.stall = false;
                self.lose = 0;
                self.reject = None;
            }
        }
    }
    /// Whether this VID is subject to protection, including a deny-all
    /// binding. A disconnected or bypassed unit cannot certify a route.
    #[must_use]
    pub fn enabled(&self, vid: u8) -> bool {
        self.presence.is_present()
            && vid < 8
            && self.reg(CTRL_PROT_EN_PER_VID_SET.offset) & (1 << vid) != 0
    }
    /// Read a register without side effects.
    pub fn reg(&self, off: usize) -> u32 {
        self.words.get(&off).copied().unwrap_or(0)
    }
    /// Override a raw register for tests.
    pub fn set(&mut self, off: usize, v: u32) {
        self.words.insert(off, v);
    }
    /// Total barrier commands received, including retries.
    pub const fn commands(&self) -> usize {
        self.commands
    }
    /// Latch the first failing transaction for this VID.
    pub fn fault(&mut self, q: Request, abort: Abort) {
        if q.vid >= 8 {
            return;
        }
        let mask = 1 << q.vid;
        let old = self.reg(FAULT_STATUS.offset);
        if old & mask != 0 {
            return;
        }
        let bank = usize::from(q.vid) * 32;
        self.set(FAULT_PA_LOW.offset + bank, q.pa as u32);
        self.set(FAULT_PA_HIGH.offset + bank, (q.pa >> 32) as u32);
        self.set(
            FAULT_INFO.offset + bank,
            (u32::from(q.vid) << 24) | ((abort as u32) << 21) | (u32::from(q.write) << 20),
        );
        self.set(FAULT_INFO1.offset + bank, q.axi);
        self.set(FAULT_INFO2.offset + bank, q.stream);
        self.set(FAULT_STATUS.offset, old | mask);
    }
    fn walk(&self, cx: &Ctx, q: Request) -> Result<u8, Abort> {
        if q.pa >> 36 != 0 {
            return Err(Abort::Fetch);
        }
        let gb = (q.pa >> 30) as usize;
        if (4..34).contains(&gb) {
            return Ok(0);
        }
        let base = L1ENTRY_L2TABLE_ADDR.offset + usize::from(q.vid) * 512 + gb * 8;
        let attr = self.reg(base + 4);
        if attr & 1 == 0 {
            return Ok(((attr >> 1) & 3) as u8);
        }
        let granule = (attr >> 3) & 1;
        let table = u64::from(self.reg(base)) << 4;
        let index = (q.pa & 0x3fff_ffff) >> (12 + 4 * granule);
        let word = cx.read_u32_le(BusAddr(table + (index >> 3) * 4));
        let desc = (word >> (4 * (index & 7))) & 15;
        if desc & 3 != granule {
            return Err(Abort::Fetch);
        }
        Ok((desc >> 2) as u8)
    }
    fn probe(&mut self, cx: &Ctx, q: Request) -> Result<(), Abort> {
        if q.vid >= 8 {
            return Err(Abort::Context);
        }
        if self.reg(CTRL_PROT_EN_PER_VID_SET.offset) & (1 << q.vid) == 0 {
            return Ok(());
        }
        let config = self.reg(CONTEXT_CFG_VALID_VID.offset);
        if !(0..self.cfg.contexts.min(8)).any(|i| (config >> (i * 4)) & 15 == 8 | u32::from(q.vid))
        {
            return Err(Abort::Context);
        }
        let key = (q.vid, q.pa >> 12);
        let ap = if let Some(p) = self.cache.get(&key) {
            *p
        } else {
            let p = self.walk(cx, q)?;
            self.cache.insert(key, p);
            p
        };
        if ap & (1 << u8::from(q.write)) == 0 {
            return Err(Abort::Permission);
        }
        Ok(())
    }
    /// Check a byte and report its fault on failure.
    pub fn check(&mut self, cx: &Ctx, q: Request) -> Result<(), Abort> {
        if let Err(e) = self.probe(cx, q) {
            self.fault(q, e);
            return Err(e);
        }
        Ok(())
    }
    /// Issue a device transfer, checking every 4 KiB boundary.
    pub fn dma(&mut self, cx: &mut Ctx, mut q: Request, mut bytes: &mut [u8]) -> Result<(), Abort> {
        while !bytes.is_empty() {
            self.check(cx, q)?;
            let n = bytes.len().min(4096 - (q.pa as usize & 4095));
            if q.write {
                cx.write(BusAddr(q.pa), &bytes[..n]);
            } else {
                cx.read(BusAddr(q.pa), &mut bytes[..n]);
            }
            q.pa = q.pa.checked_add(n as u64).ok_or(Abort::Fetch)?;
            bytes = &mut bytes[n..];
        }
        Ok(())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _cx: &mut Ctx, off: usize) -> u32 {
        if off == STATUS.offset {
            if self.stall || self.idle != 0 {
                self.idle = self.idle.saturating_sub(1);
                return 3;
            }
            return 0;
        }
        if let Some(delay) = self.barrier.get_mut(&off) {
            if *delay == 0 {
                return 1;
            }
            *delay -= 1;
            return 0;
        }
        self.reg(off)
    }
    fn write_dword(&mut self, _cx: &mut Ctx, off: usize, v: u32) {
        if self.reject == Some(off) {
            self.reject = None;
            return;
        }
        if off == INTERRUPT_CLEAR.offset {
            self.set(FAULT_STATUS.offset, self.reg(FAULT_STATUS.offset) & !v);
        } else if [INVALIDATION_BARRIER_CMD.offset, SYNC0, SYNC1].contains(&off) && v & 1 != 0 {
            self.commands += 1;
            self.barrier.remove(&(off + 4));
            if self.lose > 0 {
                self.lose -= 1;
            } else {
                self.barrier.insert(off + 4, self.cfg.sync_delay);
            }
        } else if [ALL_INVALIDATION.offset, RANGE_INVALIDATION.offset].contains(&off) && v & 1 != 0
        {
            self.idle = self.cfg.busy;
            if off == ALL_INVALIDATION.offset {
                self.cache.clear();
            } else {
                let a = u64::from(self.reg(RANGE_INVALIDATION_START_PPN.offset));
                let b = u64::from(self.reg(RANGE_INVALIDATION_END_PPN.offset));
                self.cache.retain(|&(_, p), _| p < a || p > b);
            }
        } else if (0x4000..0x5000).contains(&off) {
            let gb = ((off - 0x4000) >> 3) & 63;
            if !(4..34).contains(&gb) {
                self.set(off, v);
            }
        } else if [
            INTERRUPT_ENABLE_PER_VID_SET.offset,
            CTRL_PROT_EN_PER_VID_SET.offset,
            CTRL_ERR_RESP_T_PER_VID_SET.offset,
        ]
        .contains(&off)
        {
            self.set(off, self.reg(off) | v);
        } else {
            self.set(off, v);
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
        self.presence.is_present()
            && (self.reg(FAULT_STATUS.offset) & self.reg(INTERRUPT_ENABLE_PER_VID_SET.offset) != 0)
    }
}
