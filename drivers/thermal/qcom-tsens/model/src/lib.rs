//! TSENS sensor, threshold, watchdog and group-reset model.
#![forbid(unsafe_code)]
use hw::{Hal, Instant, mmio::Reg};
use qcom_tsens::{
    regs::{
        TSENS_CTRL, TSENS_HW_VER, TSENS_TM_0C_INT_STATUS, TSENS_TM_0C_THRESHOLDS,
        TSENS_TM_CRITICAL_CYCLE_MONITOR, TSENS_TM_CRITICAL_INT_CLEAR, TSENS_TM_CRITICAL_INT_MASK,
        TSENS_TM_CRITICAL_INT_STATUS, TSENS_TM_CRITICAL_WD_BARK, TSENS_TM_INT_EN,
        TSENS_TM_PERSIST_MAX, TSENS_TM_PERSIST_MIN, TSENS_TM_SN_CRITICAL_THRESHOLD,
        TSENS_TM_SN_STATUS, TSENS_TM_SN_STATUS_CRITICAL_STATUS, TSENS_TM_SN_STATUS_LOWER_STATUS,
        TSENS_TM_SN_STATUS_UPPER_STATUS, TSENS_TM_SN_STATUS_VALID_BIT,
        TSENS_TM_SN_UPPER_LOWER_THRESHOLD, TSENS_TM_TRDY, TSENS_TM_TRDY_FIRST_ROUND_COMPLETE,
        TSENS_TM_UPPER_LOWER_INT_CLEAR, TSENS_TM_UPPER_LOWER_INT_MASK,
        TSENS_TM_UPPER_LOWER_INT_STATUS, TSENS_TM_WATCHDOG_LOG,
    },
    wire::{decode, encode},
};
use scm::{Reply, Request, Scm};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::VecDeque;
/// Simulator offset of the SROT window. TM starts at zero.
pub const ROOT: usize = 0x200;
/// Firmware configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Enabled sensors.
    pub sensors: u16,
    /// Critical limit in millidegrees.
    pub critical: i32,
    /// Completion time of the first sample round.
    pub ready: Option<Instant>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            sensors: 0x8005,
            critical: 115_000,
            ready: Some(Instant::ZERO),
        }
    }
}
/// Hardware fault and event injection.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Ignore one ordinary TM write after the specified number of matching writes.
    Ignore {
        /// TM offset in bytes.
        offset: usize,
        /// Successful writes first.
        skip: usize,
    },
    /// Override conversion availability.
    Ready(Option<Instant>),
    /// Stop accepting control writes, forcing interrupt enable low.
    Locked(bool),
    /// Force a different set of enabled sensors.
    Sensors(u16),
    /// Temporarily power down the controller.
    Disabled(bool),
    /// Latch one watchdog interrupt with the given trigger count.
    Bark(u32),
    /// Latch one cycle interrupt.
    Cycle,
    /// Force the zero-crossing comparator.
    Freezing(bool),
    /// Keep the sensor stalled across the next resets.
    Stall(u32),
}
/// One controller. The model has its own latched trip status.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    ctrl: u32,
    tm: [u32; 88],
    ready: Option<Instant>,
    locked: bool,
    ignore: Option<(usize, usize)>,
    stall: u32,
    reads: [VecDeque<u32>; 16],
    /// Number of firmware reinitializations.
    pub resets: u32,
    /// `TSENS_HW_VER`.
    pub version: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initial firmware image.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(ROOT + 32),
            ctrl: 0,
            tm: [0; 88],
            ready: cfg.ready,
            locked: false,
            ignore: None,
            stall: 0,
            reads: core::array::from_fn(|_| VecDeque::new()),
            resets: 0,
            version: 0x2006_0000,
        };
        m.initialize();
        m
    }
    fn initialize(&mut self) {
        self.ctrl = 1 | (u32::from(self.cfg.sensors) << 3);
        self.tm.fill(0);
        self.set(TSENS_TM_UPPER_LOWER_INT_MASK, u32::MAX);
        self.set(TSENS_TM_CRITICAL_INT_MASK, TSENS_TM_CRITICAL_WD_BARK);
        for i in 0..16 {
            self.set(
                TSENS_TM_SN_CRITICAL_THRESHOLD.at(i, 4),
                encode(self.cfg.critical).unwrap(),
            );
            self.set(
                TSENS_TM_SN_STATUS.at(i, 4),
                0xfa | TSENS_TM_SN_STATUS_VALID_BIT,
            );
        }
    }
    fn get(&self, r: Reg<u32>) -> u32 {
        self.tm[r.offset / 4]
    }
    fn set(&mut self, r: Reg<u32>, val: u32) {
        self.tm[r.offset / 4] = val;
    }
    /// Simulator register state.
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.get(r)
    }
    /// Reset profile.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Apply an event.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Ignore { offset, skip } => self.ignore = Some((offset, skip)),
            Injection::Ready(t) => self.ready = t,
            Injection::Locked(lock) => {
                self.locked = lock;
                if lock {
                    self.set(TSENS_TM_INT_EN, 0);
                }
            }
            Injection::Sensors(bits) => self.ctrl = 1 | (u32::from(bits) << 3),
            Injection::Disabled(off) => self.ctrl = (self.ctrl & !1) | u32::from(!off),
            Injection::Bark(n) => {
                self.set(TSENS_TM_WATCHDOG_LOG, n);
                self.tm[TSENS_TM_CRITICAL_INT_STATUS.offset / 4] |= TSENS_TM_CRITICAL_WD_BARK;
            }
            Injection::Cycle => {
                self.tm[TSENS_TM_CRITICAL_INT_STATUS.offset / 4] |= TSENS_TM_CRITICAL_CYCLE_MONITOR;
            }
            Injection::Freezing(active) => self.set(TSENS_TM_0C_INT_STATUS, u32::from(active)),
            Injection::Stall(n) => self.stall = n,
        }
    }
    /// Set a measurement and evaluate threshold comparators.
    pub fn temperature(&mut self, id: u8, milli: i32) {
        let i = usize::from(id);
        assert!(i < 16);
        let limit = self.get(TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(i, 4));
        let mut v = encode(milli).unwrap() | TSENS_TM_SN_STATUS_VALID_BIT;
        let mut trips = 0;
        if milli <= decode(limit) {
            trips |= 1 << i;
            v |= TSENS_TM_SN_STATUS_LOWER_STATUS;
        }
        if milli >= decode(limit >> 12) {
            trips |= 1 << (16 + i);
            v |= TSENS_TM_SN_STATUS_UPPER_STATUS;
        }
        if milli >= decode(self.get(TSENS_TM_SN_CRITICAL_THRESHOLD.at(i, 4))) {
            v |= TSENS_TM_SN_STATUS_CRITICAL_STATUS;
            self.tm[TSENS_TM_CRITICAL_INT_STATUS.offset / 4] |= 1 << i;
        }
        self.tm[TSENS_TM_UPPER_LOWER_INT_STATUS.offset / 4] |= trips;
        let deci = (milli / 100) as i16;
        let peak = 1 << 20 | u32::from(id) << 16 | u32::from(deci.cast_unsigned());
        for (r, sign) in [(TSENS_TM_PERSIST_MIN, -1), (TSENS_TM_PERSIST_MAX, 1)] {
            let old = self.get(r);
            let value = i32::from((old as u16).cast_signed());
            if old == 0 || (i32::from(deci) - value) * sign > 0 {
                self.set(r, peak);
            }
        }
        self.set(TSENS_TM_SN_STATUS.at(i, 4), v);
    }
    /// Script raw status words for transient conversion errors.
    pub fn readings(&mut self, id: u8, words: &[u32]) {
        self.reads[usize::from(id)].extend(words);
    }
    /// Emulate a successful firmware call. Clear all AP registers.
    pub fn reset(&mut self) {
        self.resets += 1;
        self.initialize();
        if self.stall != 0 {
            self.stall -= 1;
            self.ctrl &= !1;
            self.ready = None;
        } else {
            self.ready = Some(Instant::ZERO);
        }
    }
    /// Remove the entire register block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn irq(&self) -> bool {
        let en = self.get(TSENS_TM_INT_EN);
        let trips =
            self.get(TSENS_TM_UPPER_LOWER_INT_STATUS) & !self.get(TSENS_TM_UPPER_LOWER_INT_MASK);
        let critical =
            self.get(TSENS_TM_CRITICAL_INT_STATUS) & !self.get(TSENS_TM_CRITICAL_INT_MASK);
        (en & 1 != 0 && trips & 0xffff != 0)
            || (en & 2 != 0 && trips >> 16 != 0)
            || (en & 4 != 0 && critical != 0)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if o == ROOT + TSENS_CTRL.offset {
            return self.ctrl;
        }
        if o == ROOT + TSENS_HW_VER.offset {
            return self.version;
        }
        if o == ROOT + TSENS_TM_0C_THRESHOLDS.offset {
            return encode(2000).unwrap() | (encode(-1000).unwrap() << 12);
        }
        if o == TSENS_TM_TRDY.offset {
            return if self.ready.is_some_and(|t| cx.now() >= t) {
                TSENS_TM_TRDY_FIRST_ROUND_COMPLETE
            } else {
                0
            };
        }
        let i = o.wrapping_sub(TSENS_TM_SN_STATUS.offset) / 4;
        if let Some(raw) = self.reads.get_mut(i).and_then(VecDeque::pop_front) {
            return raw;
        }
        self.tm.get(o / 4).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if let Some((reg, count)) = &mut self.ignore
            && o == *reg
        {
            if *count == 0 {
                self.ignore = None;
                return;
            }
            *count -= 1;
        }
        match o {
            x if x == TSENS_TM_INT_EN.offset && self.locked => (),
            x if x == TSENS_TM_UPPER_LOWER_INT_CLEAR.offset => {
                self.tm[TSENS_TM_UPPER_LOWER_INT_STATUS.offset / 4] &= !v;
            }
            x if x == TSENS_TM_CRITICAL_INT_CLEAR.offset => {
                self.tm[TSENS_TM_CRITICAL_INT_STATUS.offset / 4] &= !v;
            }
            x if x < 0x160 => self.tm[o / 4] = v,
            _ => (),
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
/// Connect a service transport to a group of affected simulators.
pub struct Reset<'a, S> {
    /// Secure transport.
    pub bus: S,
    /// All controllers wired to this reset.
    pub group: &'a [&'a Sim<Model>],
}
impl<S: Scm> Scm for Reset<'_, S> {
    type Error = S::Error;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Self::Error> {
        let v = self.bus.call(h, r).await?;
        if v.0[0] == 0 && r.command == scm::service::TSENS_REINIT {
            for s in self.group {
                s.with_device(|d, _| d.reset());
            }
        }
        Ok(v)
    }
}
