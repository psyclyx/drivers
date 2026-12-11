//! The control path: configuration, attach, the probe-time sequence
//! (`intel_lpss_init_dev`, `intel_lpss_pci_probe`'s configuration space
//! writes), the clock, latency tolerance, and suspend/resume.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_pci`], [`Config::for_acpi`] | `intel_lpss_pci_ids[]` + `quirk_ids[]`, `intel_lpss_acpi_ids[]` |
//! | [`Controller::new`] | `intel_lpss_probe` up to `intel_lpss_assign_devs` (reads `LPSS_PRIV_CAPS`) |
//! | [`Controller::init_pci`] | `intel_lpss_pci_probe`: `pci_set_master`, `pci_try_set_mwi` |
//! | [`Controller::init`] | `intel_lpss_init_dev` (+ `intel_lpss_cache_ltr`, and the divider set 1:1 under `QUIRK_CLOCK_DIVIDER_UNITY`) |
//! | [`Controller::cells`] | `mfd_add_devices` for the iDMA and host controller cells |
//! | [`Controller::set_clock_rate`], [`enable_clock`](Controller::enable_clock), [`disable_clock`](Controller::disable_clock), [`clock_rate`](Controller::clock_rate) | the `<dev>-enable`/`-div`/`-update` clock chain of `intel_lpss_register_clock_divider` |
//! | [`Controller::set_latency_tolerance`] | `intel_lpss_ltr_set` |
//! | [`Controller::suspend`], [`Controller::resume`] | `intel_lpss_suspend`, `intel_lpss_resume` |

use core::ops::Range;

use hw::{Diag, Mmio, PciConfig, PciKey, lifecycle};

use crate::error::{Error, Invalid, Result, Unsupported};
use crate::quirks::{self, Info, Quirks};
use crate::regs::{
    Caps, ClockParams, LPSS_DEV_OFFSET, LPSS_DEV_SIZE, LPSS_IDMA64_OFFSET, LPSS_IDMA64_SIZE,
    LPSS_PRIV_ACTIVELTR, LPSS_PRIV_CAPS, LPSS_PRIV_CLOCK_PARAMS, LPSS_PRIV_IDLELTR,
    LPSS_PRIV_REG_COUNT, LPSS_PRIV_REMAP_ADDR, LPSS_PRIV_REMAP_ADDR_HI, LPSS_PRIV_RESETS,
    LPSS_PRIV_RESETS_FUNC, LPSS_PRIV_RESETS_IDMA, LPSS_PRIV_SSP_REG, Ltr, Resets, SspReg,
};
use crate::wire::{Divider, Function, ltr_value, set_rate};

/// `PCI_COMMAND_MASTER` (`pci_set_master`).
pub const PCI_COMMAND_MASTER: u16 = 0x0004;
/// `PCI_COMMAND_INVALIDATE` (`pci_try_set_mwi`).
pub const PCI_COMMAND_INVALIDATE: u16 = 0x0010;

/// Caller-supplied configuration: the row, the quirks, and the BAR's bus
/// address (what `info->mem->start` gives Linux).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The row.
    pub info: Info,
    /// The quirks, resolved once.
    pub quirks: Quirks,
    /// The bus address of BAR 0 (the whole 4 KiB LPSS window), programmed
    /// into `LPSS_PRIV_REMAP_ADDR`.
    pub bar_addr: u64,
}

impl Config {
    /// Linux's configuration for the PCI function `key` whose BAR 0 sits
    /// at `bar_addr`; `None` if `intel-lpss-pci` does not bind it.
    #[must_use]
    pub fn for_pci(key: PciKey, bar_addr: u64) -> Option<Self> {
        let board = quirks::board_for(key)?;
        Some(Self {
            info: board.info(),
            quirks: quirks::quirks_for(key),
            bar_addr,
        })
    }

    /// Linux's configuration for the ACPI device `hid` whose memory
    /// resource starts at `mem_addr`.
    #[must_use]
    pub fn for_acpi(hid: &str, mem_addr: u64) -> Option<Self> {
        Some(Self {
            info: quirks::acpi_info(hid)?,
            quirks: Quirks::NONE,
            bar_addr: mem_addr,
        })
    }
}

/// Where the function is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached: `LPSS_PRIV_CAPS` read, nothing written.
    New,
    /// Out of reset, remapped: the host controller may be attached.
    Up,
    /// Context saved and (unless a UART) held in reset.
    Suspended,
}

hw::staged! {
    State {
        New => Attached,
        Up => Running,
        Suspended => Stopped,
    }
}

/// The register windows of the cells Linux adds (`mfd_add_devices`), as
/// byte ranges of BAR 0, and what to bind to each.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cells {
    /// The host controller behind the block.
    pub function: Function,
    /// Its registers (`lpss_dev`: BAR 0 `0x000..0x200`). The host
    /// controller driver takes `Window::new(bar0, dev.start)`.
    pub dev: Range<usize>,
    /// The iDMA 64 engine's registers, if it has one (`0x800..0x1000`).
    pub idma: Option<Range<usize>>,
}

/// `intel_lpss_suspend`'s saved context: the whole private block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Saved(pub [u32; LPSS_PRIV_REG_COUNT]);

/// One LPSS function's private block: the register handle (`lpss->priv`,
/// 256 bytes at BAR 0 + `LPSS_PRIV_OFFSET`), the configuration, what
/// `LPSS_PRIV_CAPS` said, and the cached LTR values.
#[derive(Debug)]
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    caps: Caps,
    function: Function,
    active_ltr: Ltr,
    idle_ltr: Ltr,
    state: State,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `LPSS_PRIV_CAPS` and identify the function
    /// (`intel_lpss_assign_devs`). Writes nothing; all ones is `Gone`.
    // linux: intel_lpss_probe(), intel_lpss_assign_devs()
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let caps: Caps = regs.read(LPSS_PRIV_CAPS);
        if caps.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let t = caps.get(Caps::TYPE);
        let function = Function::from_type(t).ok_or(Error::Unsupported(Unsupported::Type(t)))?;
        Ok(Self {
            regs,
            cfg,
            caps,
            function,
            active_ltr: Ltr(0),
            idle_ltr: Ltr(0),
            state: State::New,
        })
    }

    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The host controller behind the block.
    #[inline]
    pub const fn function(&self) -> Function {
        self.function
    }
    /// `LPSS_PRIV_CAPS` as attach read it.
    #[inline]
    pub const fn caps(&self) -> Caps {
        self.caps
    }
    /// `intel_lpss_has_idma`.
    #[must_use]
    pub fn has_idma(&self) -> bool {
        !self.caps.is_set(Caps::NO_IDMA)
    }
    /// The lifecycle state.
    #[inline]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The register handle.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// Give the register handle back.
    pub fn into_mmio(self) -> M {
        self.regs
    }

    /// What `intel_lpss_probe` adds: the iDMA cell first (when present),
    /// then the host controller's.
    #[must_use]
    pub fn cells(&self) -> Cells {
        Cells {
            function: self.function,
            dev: LPSS_DEV_OFFSET..LPSS_DEV_OFFSET + LPSS_DEV_SIZE,
            idma: self
                .has_idma()
                .then_some(LPSS_IDMA64_OFFSET..LPSS_IDMA64_OFFSET + LPSS_IDMA64_SIZE),
        }
    }

    /// `intel_lpss_pci_probe`'s configuration space writes: bus mastering
    /// for the iDMA engine and memory-write-and-invalidate. Returns the
    /// command register written.
    // linux: intel_lpss_pci_probe() -> pci_set_master(), pci_try_set_mwi()
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) -> u16 {
        let cmd = pci.read16(hw::pci::PCI_COMMAND) | PCI_COMMAND_MASTER | PCI_COMMAND_INVALIDATE;
        pci.write16(hw::pci::PCI_COMMAND, cmd);
        cmd
    }

    /// `intel_lpss_init_dev`: hold the function in reset, release it and
    /// the iDMA engine, program `LPSS_PRIV_REMAP_ADDR` with the BAR's bus
    /// address (`lo_hi_writeq`: low half first) and, on an SPI function
    /// with iDMA, re-enable multiblock DMA. Then cache the LTR values and,
    /// under `QUIRK_CLOCK_DIVIDER_UNITY`, set the divider 1:1.
    // linux: intel_lpss_init_dev(), intel_lpss_deassert_reset(), intel_lpss_set_remap_addr()
    pub fn init<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.regs.write(LPSS_PRIV_RESETS, Resets(0));
        self.deassert_reset();
        self.regs
            .write(LPSS_PRIV_REMAP_ADDR, self.cfg.bar_addr as u32);
        self.regs
            .write(LPSS_PRIV_REMAP_ADDR_HI, (self.cfg.bar_addr >> 32) as u32);
        if self.has_idma() && self.function == Function::Spi {
            self.regs
                .write(LPSS_PRIV_SSP_REG, SspReg(0).with(SspReg::DIS_DMA_FIN, 1));
        }
        self.cache_ltr()?;
        if self.function.has_divider()
            && self.cfg.quirks.contains(Quirks::CLOCK_DIVIDER_UNITY)
            && self.cfg.info.clk_rate != 0
        {
            self.set_clock_rate(self.cfg.info.clk_rate)?;
        }
        lifecycle::enter(hal, &mut self.state, State::Up);
        Ok(())
    }

    /// `intel_lpss_deassert_reset`.
    fn deassert_reset(&self) {
        self.regs.write(
            LPSS_PRIV_RESETS,
            Resets(LPSS_PRIV_RESETS_FUNC | LPSS_PRIV_RESETS_IDMA),
        );
    }

    /// `intel_lpss_cache_ltr`.
    fn cache_ltr(&mut self) -> Result<()> {
        self.active_ltr = self.regs.read(LPSS_PRIV_ACTIVELTR);
        self.idle_ltr = self.regs.read(LPSS_PRIV_IDLELTR);
        if self.active_ltr.0 == u32::MAX || self.idle_ltr.0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// The cached (active, idle) LTR values.
    #[must_use]
    pub const fn ltr(&self) -> (Ltr, Ltr) {
        (self.active_ltr, self.idle_ltr)
    }

    /// `intel_lpss_ltr_set`: report a latency tolerance of `us`
    /// microseconds (`None`: none), in both LTR registers, unless the
    /// active one already says it. Returns whether it wrote.
    // linux: intel_lpss_ltr_set()
    pub fn set_latency_tolerance(&mut self, us: Option<u32>) -> Result<bool> {
        let cur: Ltr = self.regs.read(LPSS_PRIV_ACTIVELTR);
        if cur.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let v = Ltr(ltr_value(cur.0, us));
        if v == self.active_ltr {
            return Ok(false);
        }
        self.regs.write(LPSS_PRIV_ACTIVELTR, v);
        self.regs.write(LPSS_PRIV_IDLELTR, v);
        self.cache_ltr()?;
        Ok(true)
    }

    fn clock_params(&self) -> Result<ClockParams> {
        if !self.function.has_divider() {
            return Err(Unsupported::NoDivider.into());
        }
        let v: ClockParams = self.regs.read(LPSS_PRIV_CLOCK_PARAMS);
        if v.0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(v)
    }

    /// `clk_set_rate` on the function's clock: the divider for `rate` Hz
    /// from the row's input clock (`clk_fd_determine_rate` +
    /// `clk_fd_set_rate`, M and N replaced in place). Returns the rate the
    /// clock runs at, which may be a power of two above `rate` when the
    /// consumer's own prescaler is meant to divide the rest
    /// (`CLK_FRAC_DIVIDER_POWER_OF_TWO_PS`). On a running clock the new
    /// values are latched (`CLK_UPDATE`).
    // linux: intel_lpss_register_clock_divider(), clk_fd_set_rate()
    pub fn set_clock_rate(&mut self, rate: u64) -> Result<u64> {
        if rate == 0 {
            return Err(Invalid::ClockRate.into());
        }
        let parent = self.cfg.info.clk_rate;
        if parent == 0 {
            return Err(Unsupported::NoClock.into());
        }
        let cur = self.clock_params()?;
        let (div, actual) = set_rate(rate, parent);
        let v = div.apply(cur);
        self.regs.write(LPSS_PRIV_CLOCK_PARAMS, v);
        if v.is_set(ClockParams::CLK_EN) {
            self.regs
                .write(LPSS_PRIV_CLOCK_PARAMS, v.with(ClockParams::CLK_UPDATE, 1));
        }
        Ok(actual)
    }

    /// `clk_prepare_enable` on the function's clock: the `-enable` gate,
    /// then the `-update` gate that latches M and N.
    pub fn enable_clock(&mut self) -> Result<()> {
        let v = self.clock_params()?.with(ClockParams::CLK_EN, 1);
        self.regs.write(LPSS_PRIV_CLOCK_PARAMS, v);
        self.regs
            .write(LPSS_PRIV_CLOCK_PARAMS, v.with(ClockParams::CLK_UPDATE, 1));
        Ok(())
    }

    /// `clk_disable_unprepare`: the gates in the reverse order.
    pub fn disable_clock(&mut self) -> Result<()> {
        let v = self.clock_params()?.without(ClockParams::CLK_UPDATE);
        self.regs.write(LPSS_PRIV_CLOCK_PARAMS, v);
        self.regs
            .write(LPSS_PRIV_CLOCK_PARAMS, v.without(ClockParams::CLK_EN));
        Ok(())
    }

    /// `clk_get_rate`: the input clock through the divider
    /// (`clk_fd_recalc_rate`); 0 while gated. The I2C function's clock is
    /// the input clock itself.
    pub fn clock_rate(&self) -> Result<u64> {
        let parent = self.cfg.info.clk_rate;
        if !self.function.has_divider() {
            return Ok(parent);
        }
        let v = self.clock_params()?;
        if !v.is_set(ClockParams::CLK_EN) {
            return Ok(0);
        }
        Ok(Divider::decode(v).rate(parent))
    }

    /// `intel_lpss_suspend`: save the private block and, unless the
    /// function is a UART (S3/S0ix fail with `no_console_suspend`
    /// otherwise), put it in reset. The caller keeps the context.
    // linux: intel_lpss_suspend()
    pub fn suspend<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<Saved> {
        let mut s = [0u32; LPSS_PRIV_REG_COUNT];
        for (i, w) in s.iter_mut().enumerate() {
            *w = self.regs.read32(i * 4);
        }
        if s[LPSS_PRIV_CAPS.offset / 4] == u32::MAX {
            return Err(Error::Gone);
        }
        if self.function != Function::Uart {
            self.regs.write(LPSS_PRIV_RESETS, Resets(0));
        }
        lifecycle::enter(hal, &mut self.state, State::Suspended);
        Ok(Saved(s))
    }

    /// `intel_lpss_resume`: release the reset, then write the saved
    /// context back.
    // linux: intel_lpss_resume()
    pub fn resume<H: Diag + ?Sized>(&mut self, hal: &H, saved: &Saved) {
        self.deassert_reset();
        for (i, &w) in saved.0.iter().enumerate() {
            self.regs.write32(i * 4, w);
        }
        lifecycle::enter(hal, &mut self.state, State::Up);
    }
}
