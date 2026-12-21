//! Zuma Pro PMU with distinct firmware and read-only MMIO paths.
#![forbid(unsafe_code)]
use exynos_pmu::{Call, Monitor, regs, wire};
use hw::Reg;
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
/// Firmware reset causes.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// Initial RST_STAT.
    pub reset: u32,
}
/// PMU register state.
pub struct PmuModel {
    presence: Presence,
    cfg: ModelConfig,
    words: Box<[u32; 4096]>,
    reply: Option<(usize, i32)>,
    /// Monitor request log.
    pub calls: Vec<Call>,
}
impl Default for PmuModel {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl PmuModel {
    /// Initialize firmware state.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            cfg,
            presence: Presence::new(65536),
            words: Box::new([0; 4096]),
            reply: None,
            calls: Vec::new(),
        };
        model.set(regs::RST_STAT, cfg.reset);
        model
    }
    /// Initial conditions.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
}
impl PmuModel {
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Override the next monitor reply without performing the write.
    pub fn inject(&mut self, status: i32) {
        self.inject_after(0, status);
    }
    /// Skip `calls` monitor operations, then override a single reply.
    /// Zero simulates acceptance without latching the requested change.
    pub fn inject_after(&mut self, calls: usize, status: i32) {
        self.reply = Some((calls, status));
    }
    /// Set hardware state.
    pub fn set(&mut self, r: Reg<u32>, v: u32) {
        self.words[r.offset / 4] = v;
    }
    /// Inspect a register.
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Latch a wake event enabled by the current wake policy.
    pub fn wake(&mut self, sources: [u32; 2]) {
        for (index, events) in sources.into_iter().enumerate() {
            let r = regs::WAKEUP_STAT.at(index, 32);
            self.set(
                r,
                self.reg(r) | (events & self.reg(regs::WAKEUP_INT_EN.at(index, 32))),
            );
        }
    }
}
/// Simulated EL3 monitor, separate from the kernel mapping.
pub struct Firmware<'a>(pub &'a Sim<PmuModel>);
impl Monitor for Firmware<'_> {
    type Error = hw::Kind;
    fn invoke(&mut self, frame: smccc::Registers) -> Result<smccc::Registers, hw::Kind> {
        let call = Call::decode(frame).ok_or(hw::Kind::Invalid)?;
        if !self.0.with_device(|d, _| d.presence.is_present()) {
            return Err(hw::Kind::Gone);
        }
        let status = self.0.with_device(|d, _| {
            d.calls.push(call);
            if let Some((skip, status)) = d.reply {
                d.reply = skip.checked_sub(1).map(|remaining| (remaining, status));
                if skip == 0 {
                    return status;
                }
            }
            let [fnid, addr, action, a, b] = call.args();
            if !d.presence.is_present()
                || fnid != wire::SMC_CMD_PRIV_REG
                || addr & 0xffff_0003 != wire::BASE
            {
                return -1;
            }
            let word = &mut d.words[((addr & 0x3fff) / 4) as usize];
            match (action, addr & 0xc000) {
                (1, 0) => *word = a,
                (1, 0x8000) if a < 32 => *word &= !(1 << a),
                (1, 0xc000) if a < 32 => *word |= 1 << a,
                (2, 0) => *word = (*word & !a) | (b & a),
                _ => return -2,
            }
            0
        });
        Ok([u64::from(status.cast_unsigned()), 0, 0, 0, 0, 0, 0, 0])
    }
}
impl DwordRegs for PmuModel {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.words.get(o / 4).copied().unwrap_or(u32::MAX)
    }
    fn write_dword(&mut self, _: &mut Ctx, _: usize, _: u32) {
        panic!("PMU writes require monitor");
    }
}
impl Device for PmuModel {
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

/// Sample platform resources for eight CPUs and two wake banks.
pub const CONFIG: exynos_pmu::Config = exynos_pmu::Config {
    cpus: [0, 0x80, 0x100, 0x180, 0x300, 0x380, 0x400, 0x600],
    enables: [0x1_d0bf, 0x1f0],
};

/// Caller-owned protected write routing and first-fault recorder.
pub mod protected {
    use core::cell::Cell;
    use exynos_pmu::{
        Error, Monitor,
        protected::{Mode, Route},
    };
    /// Shared across the register windows participating in one display commit.
    pub struct Routing<F> {
        create: F,
        mode: Cell<Mode>,
        error: Cell<Option<Error>>,
    }
    impl<F> Routing<F> {
        /// Supply a fresh monitor handle on demand.
        pub const fn new(create: F) -> Self {
            Self {
                create,
                mode: Cell::new(Mode::Direct),
                error: Cell::new(None),
            }
        }
        /// Apply a protection mask change without clearing earlier errors.
        pub fn select(&self, on: bool) {
            if self.error.get().is_none() {
                self.mode
                    .set(if on { Mode::Protected } else { Mode::Direct });
            }
        }
        /// Inspect a latched error.
        pub fn error(&self) -> Option<Error> {
            self.error.get()
        }
    }
    impl<F: Fn() -> C, C: Monitor> Route for Routing<F> {
        type Service = C;
        fn mode(&self) -> Mode {
            self.mode.get()
        }
        fn fail(&self, error: Error) {
            if self.mode.get() != Mode::Failed {
                self.error.set(Some(error));
                self.mode.set(Mode::Failed);
            }
        }
        fn service(&self) -> C {
            (self.create)()
        }
    }
}
