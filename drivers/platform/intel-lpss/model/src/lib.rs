//! # halos-intel-lpss-model
//!
//! An Intel LPSS function's BAR 0, implementing [`sim::Device`]:
//!
//! * `0x000..0x200`: the host controller, any [`sim::Device`] (a
//!   DesignWare I2C model, a 16550 model, or [`sim::FlatRegs`]), which
//!   reads zero and ignores writes while the private block holds it in
//!   reset (`LPSS_PRIV_RESETS.FUNC` not both set);
//! * `0x200..0x300`: the private block, decoded with
//!   `intel_lpss::regs`: the clock divider (`CLK_UPDATE` latches M and N
//!   and reads back clear), the reset lines, the two LTR registers, the
//!   SSP DMA glue, the remap address, the read-only capabilities; every
//!   other dword plain storage, as suspend/resume saves and restores all
//!   64;
//! * `0x800..0x1000`: the iDMA 64 engine when present (registers read
//!   zero: no DMA engine is modelled).
//!
//! Faults: [`Fault::StuckInReset`] (the reset lines ignore writes) and
//! [`LpssModel::vanish`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use hw::Instant;
use intel_lpss::Function;
use intel_lpss::regs::{
    LPSS_DEV_SIZE, LPSS_IDMA64_OFFSET, LPSS_PRIV_ACTIVELTR, LPSS_PRIV_CAPS, LPSS_PRIV_CLOCK_PARAMS,
    LPSS_PRIV_IDLELTR, LPSS_PRIV_OFFSET, LPSS_PRIV_REG_COUNT, LPSS_PRIV_REMAP_ADDR,
    LPSS_PRIV_REMAP_ADDR_HI, LPSS_PRIV_RESETS, LPSS_PRIV_SIZE, LPSS_PRIV_SSP_REG,
};
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, FlatRegs, Presence, Width};

/// BAR 0's size.
pub const BAR_LEN: usize = 0x1000;

/// What the function is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// The host controller behind the block (`LPSS_PRIV_CAPS.TYPE`).
    pub function: Function,
    /// A raw type field instead (to exercise an unknown type).
    pub raw_type: Option<u32>,
    /// No iDMA engine (`LPSS_PRIV_CAPS_NO_IDMA`).
    pub no_idma: bool,
    /// The function's input clock in Hz (what M and N divide).
    pub clk_rate: u64,
    /// `LPSS_PRIV_CLOCK_PARAMS` at reset (firmware's divider).
    pub clock_params: u32,
    /// LTR registers at reset.
    pub ltr: u32,
}

impl ModelConfig {
    /// A Broxton-class I2C function with iDMA, 133 MHz.
    #[must_use]
    pub const fn i2c() -> Self {
        Self {
            function: Function::I2c,
            raw_type: None,
            no_idma: false,
            clk_rate: 133_000_000,
            clock_params: 0,
            ltr: 0,
        }
    }
    /// A 100 MHz UART function.
    #[must_use]
    pub const fn uart() -> Self {
        Self {
            function: Function::Uart,
            clk_rate: 100_000_000,
            ..Self::i2c()
        }
    }
    /// A 100 MHz SPI function.
    #[must_use]
    pub const fn spi() -> Self {
        Self {
            function: Function::Spi,
            clk_rate: 100_000_000,
            ..Self::i2c()
        }
    }
    /// `LPSS_PRIV_CAPS`.
    #[must_use]
    pub const fn caps(&self) -> u32 {
        let t = match self.raw_type {
            Some(t) => t,
            None => match self.function {
                Function::I2c => 0,
                Function::Uart => 1,
                Function::Spi => 2,
            },
        };
        (t << 4) | if self.no_idma { 1 << 8 } else { 0 }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::i2c()
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The reset lines ignore writes: the function stays in reset.
    StuckInReset,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Accesses to the host controller dropped while it was in reset.
    pub in_reset_accesses: u64,
    /// `CLK_UPDATE` writes (M and N latched).
    pub clock_updates: u64,
    /// Writes to `LPSS_PRIV_RESETS` that put the function in reset.
    pub resets: u64,
}

/// An LPSS function: the private block wrapped around `F`.
#[derive(Debug)]
pub struct LpssModel<F = FlatRegs> {
    cfg: ModelConfig,
    function: F,
    presence: Presence,
    regs: [u32; LPSS_PRIV_REG_COUNT],
    /// M and N as last latched by `CLK_UPDATE`.
    latched: u32,
    stuck: bool,
    stats: Stats,
}

impl LpssModel<FlatRegs> {
    /// A function with plain registers behind the block.
    #[must_use]
    pub fn plain(cfg: ModelConfig) -> Self {
        Self::new(cfg, FlatRegs::new(LPSS_DEV_SIZE))
    }
}

impl<F: Device> LpssModel<F> {
    /// `function` behind the block, in reset as at power-on.
    #[must_use]
    pub fn new(cfg: ModelConfig, function: F) -> Self {
        let mut regs = [0u32; LPSS_PRIV_REG_COUNT];
        regs[LPSS_PRIV_CLOCK_PARAMS.offset / 4] = cfg.clock_params;
        regs[LPSS_PRIV_ACTIVELTR.offset / 4] = cfg.ltr;
        regs[LPSS_PRIV_IDLELTR.offset / 4] = cfg.ltr;
        Self {
            latched: cfg.clock_params & 0x7fff_fffe,
            cfg,
            function,
            presence: Presence::new(BAR_LEN),
            regs,
            stuck: false,
            stats: Stats::default(),
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The host controller model.
    pub fn function(&mut self) -> &mut F {
        &mut self.function
    }
    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }
    /// A private register by its offset in the block.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        self.regs[offset / 4]
    }
    /// Is the host controller out of reset?
    #[must_use]
    pub fn function_running(&self) -> bool {
        self.regs[LPSS_PRIV_RESETS.offset / 4] & 0x3 == 0x3
    }
    /// The remap address programmed.
    #[must_use]
    pub fn remap_addr(&self) -> u64 {
        u64::from(self.reg(LPSS_PRIV_REMAP_ADDR.offset))
            | u64::from(self.reg(LPSS_PRIV_REMAP_ADDR_HI.offset)) << 32
    }
    /// The function's clock: the input through the latched M/N while
    /// enabled, 0 while gated.
    #[must_use]
    pub fn clock_hz(&self) -> u64 {
        let v = self.reg(LPSS_PRIV_CLOCK_PARAMS.offset);
        if v & 1 == 0 {
            return 0;
        }
        let m = u64::from((self.latched >> 1) & 0x7fff);
        let n = u64::from((self.latched >> 16) & 0x7fff);
        if m == 0 || n == 0 {
            self.cfg.clk_rate
        } else {
            self.cfg.clk_rate * m / n
        }
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::StuckInReset => self.stuck = true,
        }
    }
    /// Leave the bus: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}

impl<F: Device> DwordRegs for LpssModel<F> {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == LPSS_PRIV_CAPS.offset {
            return self.cfg.caps();
        }
        self.regs[off / 4]
    }

    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        match off {
            o if o == LPSS_PRIV_CAPS.offset => {}
            o if o == LPSS_PRIV_RESETS.offset => {
                if self.stuck {
                    return;
                }
                if v & 0x3 != 0x3 {
                    self.stats.resets += 1;
                }
                self.regs[o / 4] = v & 0x7;
            }
            o if o == LPSS_PRIV_CLOCK_PARAMS.offset => {
                if v & (1 << 31) != 0 {
                    self.latched = v & 0x7fff_fffe;
                    self.stats.clock_updates += 1;
                }
                // CLK_UPDATE reads back clear.
                self.regs[o / 4] = v & !(1 << 31);
            }
            o if o == LPSS_PRIV_ACTIVELTR.offset || o == LPSS_PRIV_IDLELTR.offset => {
                self.regs[o / 4] = v & 0x8fff;
            }
            o if o == LPSS_PRIV_SSP_REG.offset => self.regs[o / 4] = v & 1,
            o => self.regs[o / 4] = v,
        }
    }
}

impl<F: Device> Device for LpssModel<F> {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if offset < LPSS_DEV_SIZE {
            if !self.function_running() {
                self.stats.in_reset_accesses += 1;
                return 0;
            }
            return self.function.mmio_read(cx, offset, width);
        }
        if (LPSS_PRIV_OFFSET..LPSS_PRIV_OFFSET + LPSS_PRIV_SIZE).contains(&offset) {
            return self.read_dwords(cx, offset - LPSS_PRIV_OFFSET, width);
        }
        if offset >= LPSS_IDMA64_OFFSET && !self.cfg.no_idma {
            return 0;
        }
        width.mask()
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        if offset < LPSS_DEV_SIZE {
            if self.function_running() {
                self.function.mmio_write(cx, offset, width, value);
            } else {
                self.stats.in_reset_accesses += 1;
            }
            return;
        }
        if (LPSS_PRIV_OFFSET..LPSS_PRIV_OFFSET + LPSS_PRIV_SIZE).contains(&offset) {
            self.write_dwords(cx, offset - LPSS_PRIV_OFFSET, width, value);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.function.tick(cx)
    }

    fn irq_asserted(&self) -> bool {
        self.function_running() && self.function.irq_asserted()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    #[test]
    fn the_function_answers_only_out_of_reset() {
        let mut m = LpssModel::plain(ModelConfig::uart());
        let mut cx = Ctx::new(BusAddr(0));
        m.mmio_write(&mut cx, 0x10, Width::W32, 0xab);
        assert_eq!(m.mmio_read(&mut cx, 0x10, Width::W32), 0);
        m.mmio_write(&mut cx, 0x204, Width::W32, 0x7);
        m.mmio_write(&mut cx, 0x10, Width::W32, 0xab);
        assert_eq!(m.mmio_read(&mut cx, 0x10, Width::W32), 0xab);
        assert_eq!(m.mmio_read(&mut cx, 0x2fc, Width::W32), 0x10);
        m.mmio_write(&mut cx, 0x200, Width::W32, 1 | 2 << 1 | 4 << 16 | 1 << 31);
        assert_eq!(
            m.mmio_read(&mut cx, 0x200, Width::W32),
            1 | 2 << 1 | 4 << 16
        );
        assert_eq!(m.clock_hz(), 50_000_000);
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, 0x2fc, Width::W32), 0xffff_ffff);
    }
}
