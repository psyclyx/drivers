//! Banked PPC model with independent clocks and wrapping payloads.
#![forbid(unsafe_code)]
use gs_ppc::{
    Counts,
    regs::{
        BIT_CHVALUE, BIT_GLBCNTEN, BIT_REGVALUE, CCNT, CNTENC, CNTENS, CNTRESET, PMCNT0, PMCNT1,
        PMNC,
    },
};
use hw::{Instant, time::NSEC_PER_SEC};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Spacing in the model. The driver binds independent windows.
pub const STRIDE: usize = 0x1000;
/// One simulated clock per channel, in hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig<const N: usize> {
    /// Zero disables time-driven counting on a bank.
    pub hz: [u32; N],
}
impl<const N: usize> Default for ModelConfig<N> {
    fn default() -> Self {
        Self { hz: [1_000_000; N] }
    }
}
/// Asynchronous events.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore control writes until released.
    Lock(bool),
    /// Lose control and counter state.
    Reset,
    /// Replace counters to exercise overflow and boundary values.
    Load(Counts),
}
#[derive(Default, Clone, Copy)]
struct Bank {
    enabled: u32,
    control: u32,
    counts: Counts,
    lock: bool,
}
impl Bank {
    fn running(self) -> bool {
        self.control & BIT_GLBCNTEN != 0
    }
    fn reset(&mut self, mask: u32) {
        if mask & 1 != 0 {
            self.counts.pmcnt0 = 0;
        }
        if mask & 2 != 0 {
            self.counts.pmcnt1 = 0;
        }
        if mask & (1 << 31) != 0 {
            self.counts.ccnt = 0;
        }
    }
    fn increment(&mut self, c: Counts) {
        if self.running() {
            if self.enabled & 1 != 0 {
                self.counts.pmcnt0 = self.counts.pmcnt0.wrapping_add(c.pmcnt0);
            }
            if self.enabled & 2 != 0 {
                self.counts.pmcnt1 = self.counts.pmcnt1.wrapping_add(c.pmcnt1);
            }
            if self.enabled & (1 << 31) != 0 {
                self.counts.ccnt = self.counts.ccnt.wrapping_add(c.ccnt);
            }
        }
    }
}
/// A group of independently mapped banks.
pub struct Model<const N: usize> {
    cfg: ModelConfig<N>,
    banks: [Bank; N],
    presence: Presence,
    time: Instant,
    /// Payload reads while any counter was running.
    pub unfrozen: usize,
    /// Unsupported register accesses.
    pub invalid: usize,
}
impl<const N: usize> Default for Model<N> {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl<const N: usize> Model<N> {
    /// All counters start disabled.
    #[must_use]
    pub fn new(cfg: ModelConfig<N>) -> Self {
        Self {
            cfg,
            banks: [Bank::default(); N],
            presence: Presence::new(N.saturating_mul(STRIDE)),
            time: Instant::from_nanos(0),
            unfrozen: 0,
            invalid: 0,
        }
    }
    /// Model clock setup.
    #[must_use]
    pub const fn config(&self) -> ModelConfig<N> {
        self.cfg
    }
    /// Remove all banks.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Change one bank.
    pub fn inject(&mut self, cx: &Ctx, i: usize, event: Injection) {
        self.advance(cx.now());
        let b = &mut self.banks[i];
        match event {
            Injection::Lock(v) => b.lock = v,
            Injection::Reset => *b = Bank::default(),
            Injection::Load(c) => b.counts = c,
        }
    }
    /// Supply work on one channel, independent of its cycle count.
    pub fn traffic(&mut self, cx: &Ctx, i: usize, first: u32, busy: u32) {
        self.advance(cx.now());
        self.banks[i].increment(Counts {
            ccnt: 0,
            pmcnt0: first,
            pmcnt1: busy,
        });
    }
    /// Current global enable.
    pub fn running(&self, i: usize) -> bool {
        self.banks[i].running()
    }
    fn advance(&mut self, now: Instant) {
        if now <= self.time {
            return;
        }
        for (bank, hz) in self.banks.iter_mut().zip(self.cfg.hz) {
            let cycles =
                |t: Instant| u128::from(hz) * u128::from(t.as_nanos()) / u128::from(NSEC_PER_SEC);
            let delta = (cycles(now) - cycles(self.time)) as u32;
            bank.increment(Counts {
                ccnt: delta,
                ..Counts::default()
            });
        }
        self.time = now;
    }
}
impl<const N: usize> DwordRegs for Model<N> {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.advance(cx.now());
        let reg = o % STRIDE;
        let b = self.banks[o / STRIDE];
        if [CCNT.offset, PMCNT0.offset, PMCNT1.offset].contains(&reg)
            && self.banks.iter().any(|b| b.running())
        {
            self.unfrozen += 1;
        }
        if reg == PMNC.offset {
            b.control
        } else if reg == CNTENS.offset || reg == CNTENC.offset {
            b.enabled
        } else if reg == CCNT.offset {
            b.counts.ccnt
        } else if reg == PMCNT0.offset {
            b.counts.pmcnt0
        } else if reg == PMCNT1.offset {
            b.counts.pmcnt1
        } else {
            self.invalid += 1;
            u32::MAX
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        self.advance(cx.now());
        let reg = o % STRIDE;
        let b = &mut self.banks[o / STRIDE];
        if b.lock {
            return;
        }
        if reg == PMNC.offset {
            if value & 2 != 0 {
                b.reset(3);
            }
            if value & 4 != 0 {
                b.reset(1 << 31);
            }
            b.control = value & (BIT_REGVALUE | BIT_GLBCNTEN);
        } else if reg == CNTENS.offset {
            b.enabled |= value & BIT_CHVALUE;
        } else if reg == CNTENC.offset {
            b.enabled &= !value;
        } else if reg == CNTRESET.offset {
            b.reset(value);
        } else {
            self.invalid += 1;
        }
    }
}
impl<const N: usize> Device for Model<N> {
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
