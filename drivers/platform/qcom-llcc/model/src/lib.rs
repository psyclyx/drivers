//! Four banks with slice commands that finish at different times, their
//! two broadcast windows, ECC counters and the read counters.
#![forbid(unsafe_code)]
use hw::{Instant, Reg, time::us};
use qcom_llcc::regs::{
    self,
    lagg::{MON_CFG, MON_CNT},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Size of each window of the cache.
pub const WINDOW: usize = 0x20_0000;
/// Offset of the OR broadcast window. The banks come before it.
pub const ANY: usize = 4 * WINDOW;
/// Offset of the AND broadcast window.
pub const ALL: usize = 5 * WINDOW;
/// Offset of the read counters.
pub const LAGG: usize = 6 * WINDOW;

/// The hardware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// `COMMON_HW_INFO`.
    pub version: u32,
    /// Time of a slice command in bank 0. Each next bank needs as much
    /// more.
    pub command_us: u64,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0600_0000,
            command_us: 5,
        }
    }
}
/// An event from outside.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// A bit error: bank, tag RAM or data RAM, two bits or one, way.
    Ecc {
        /// Bank with the error.
        bank: usize,
        /// Tag RAM, else data RAM.
        tag: bool,
        /// Two bits, else one.
        double: bool,
        /// Way with the error.
        way: u8,
    },
    /// This bank does not finish commands any more.
    Stuck(usize),
    /// Every bank works again.
    Unstick,
    /// The registers are as after reset.
    PowerLoss,
}
#[derive(Clone, Copy, Default)]
struct SliceState {
    active: bool,
    complete: bool,
    pending: Option<(Instant, bool)>,
}
struct Bank {
    words: BTreeMap<usize, u32>,
    slices: [SliceState; 64],
}
impl Bank {
    fn new() -> Self {
        Self {
            words: BTreeMap::new(),
            slices: [SliceState::default(); 64],
        }
    }
}
/// The cache.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    banks: [Bank; 4],
    stuck: Option<usize>,
    lagg: [u32; 0x100],
    /// Frames counted by the staling trigger of each slice.
    pub frames: [u32; 64],
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
fn slice_reg(o: usize) -> Option<(usize, usize)> {
    (o < 0x4_0000).then_some((o >> 12, o & 0xfff))
}
impl Model {
    /// Registers as after reset, all slices off.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(LAGG + 0x400),
            banks: core::array::from_fn(|_| Bank::new()),
            stuck: None,
            lagg: [0; 0x100],
            frames: [0; 64],
        }
    }
    /// The hardware.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Apply an event.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Ecc {
                bank,
                tag,
                double,
                way,
            } => self.ecc(bank, tag, double, way),
            Injection::Stuck(bank) => self.stuck = Some(bank),
            Injection::Unstick => self.stuck = None,
            Injection::PowerLoss => self.banks = core::array::from_fn(|_| Bank::new()),
        }
    }
    fn ecc(&mut self, bank: usize, tag: bool, double: bool, way: u8) {
        let (status, ways, count, single, twin) = if tag {
            (
                regs::TRP_INTERRUPT_0_STATUS,
                regs::TRP_ECC_ERROR_STATUS0,
                regs::TRP_ECC_ERROR_STATUS1,
                regs::TRP_ECC_SB_ERR_SYN0,
                regs::TRP_ECC_DB_ERR_SYN0,
            )
        } else {
            (
                regs::DRP_INTERRUPT_STATUS,
                regs::DRP_ECC_ERROR_STATUS0,
                regs::DRP_ECC_ERROR_STATUS1,
                regs::DRP_ECC_SB_ERR_SYN0,
                regs::DRP_ECC_DB_ERR_SYN0,
            )
        };
        let w = &mut self.banks[bank].words;
        *w.entry(status.offset).or_default() |= if double { 2 } else { 1 };
        *w.entry(ways.offset).or_default() |= 1 << (u32::from(way) + if double { 16 } else { 0 });
        *w.entry(count.offset).or_default() += if double { 1 } else { 1 << 16 };
        let syndrome = if double { twin } else { single };
        w.insert(syndrome.offset, 0x5a00 + u32::from(way));
    }
    /// Reads of the memory network for one counter, in its own units.
    pub fn reads(&mut self, counter: usize, n: u32) {
        if self.lagg[MON_CFG.at(counter, 4).offset / 4] & 1 != 0 {
            let c = &mut self.lagg[MON_CNT.at(counter, 4).offset / 4];
            *c = c.wrapping_add(n) & 0xff_ffff;
        }
    }
    /// If all banks have the slice on.
    pub fn is_active(&mut self, now: Instant, id: u8) -> bool {
        self.settle(now);
        self.banks.iter().all(|b| b.slices[usize::from(id)].active)
    }
    /// A register of one bank.
    pub fn reg(&self, bank: usize, r: Reg<u32>) -> u32 {
        self.banks[bank].words.get(&r.offset).copied().unwrap_or(0)
    }
    fn settle(&mut self, now: Instant) {
        for (i, b) in self.banks.iter_mut().enumerate() {
            if self.stuck == Some(i) {
                continue;
            }
            for s in &mut b.slices {
                if let Some((_, on)) = s.pending.filter(|(t, _)| *t <= now) {
                    s.active = on;
                    s.complete = true;
                    s.pending = None;
                }
            }
        }
    }
    fn bank_read(&self, bank: usize, o: usize) -> u32 {
        if let Some((n, 4)) = slice_reg(o) {
            let s = self.banks[bank].slices[n];
            return if s.active { 1 } else { 2 } | u32::from(s.complete) << 4;
        }
        match o {
            _ if o == regs::COMMON_HW_INFO.offset => self.cfg.version,
            _ if o == regs::COMMON_STATUS0.offset => 4 << 28,
            _ => self.banks[bank].words.get(&o).copied().unwrap_or(0),
        }
    }
    fn bank_write(&mut self, now: Instant, bank: usize, o: usize, v: u32) {
        let command = us(self.cfg.command_us * (bank as u64 + 1));
        let b = &mut self.banks[bank];
        let clear = |w: &mut BTreeMap<usize, u32>, regs: &[Reg<u32>]| {
            for r in regs {
                w.remove(&r.offset);
            }
        };
        if let Some((n, r)) = slice_reg(o) {
            match r {
                0 => {
                    let old = b.words.insert(o, v).unwrap_or(0);
                    if old & 1 != 0 && v & 1 == 0 {
                        b.slices[n].pending = Some((now + command, v & 2 != 0));
                    }
                }
                8 if v & 1 != 0 => b.slices[n].complete = false,
                0xc if v & 1 != 0 => self.frames[n] += u32::from(bank == 0),
                _ => {
                    b.words.insert(o, v);
                }
            }
        } else if o == regs::DRP_INTERRUPT_CLEAR.offset {
            clear(&mut b.words, &[regs::DRP_INTERRUPT_STATUS]);
        } else if o == regs::TRP_INTERRUPT_0_CLEAR.offset {
            clear(&mut b.words, &[regs::TRP_INTERRUPT_0_STATUS]);
        } else if o == regs::DRP_ECC_ERROR_CNTR_CLEAR.offset {
            let r = [regs::DRP_ECC_ERROR_STATUS0, regs::DRP_ECC_ERROR_STATUS1];
            clear(&mut b.words, &r);
        } else if o == regs::TRP_ECC_ERROR_CNTR_CLEAR.offset {
            let r = [regs::TRP_ECC_ERROR_STATUS0, regs::TRP_ECC_ERROR_STATUS1];
            clear(&mut b.words, &r);
        } else {
            b.words.insert(o, v);
        }
    }
    fn interrupts(&self, bank: usize) -> bool {
        let r = |r: Reg<u32>| self.reg(bank, r);
        let routes = r(regs::CMN_INTERRUPT_0_ENABLE);
        let tag = r(regs::TRP_INTERRUPT_0_STATUS) & r(regs::TRP_INTERRUPT_0_ENABLE);
        let data = r(regs::DRP_INTERRUPT_STATUS) & r(regs::DRP_INTERRUPT_ENABLE);
        (routes & 1 != 0 && tag != 0) || (routes & 1 << 6 != 0 && data != 0)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.settle(cx.now());
        let r = o % WINDOW;
        match o / WINDOW {
            4 => (0..4).fold(0, |v, b| v | self.bank_read(b, r)),
            5 => (0..4).fold(u32::MAX, |v, b| v & self.bank_read(b, r)),
            6 => self.lagg[r / 4],
            bank => self.bank_read(bank, r),
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.settle(cx.now());
        let (now, r) = (cx.now(), o % WINDOW);
        match o / WINDOW {
            4 => (0..4).for_each(|b| self.bank_write(now, b, r, v)),
            5 => (),
            6 => {
                self.lagg[r / 4] = v;
                if r >= MON_CFG.offset && v & 1 << 4 != 0 {
                    self.lagg[(r - MON_CFG.offset + MON_CNT.offset) / 4] = 0;
                }
            }
            bank => self.bank_write(now, bank, r, v),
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
        self.presence.is_present() && (0..4).any(|b| self.interrupts(b))
    }
}
