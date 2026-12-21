//! The host controller: configuration, attach, and the async control path
//! (`sdhci_setup_host`, `sdhci_init`, `sdhci_reset`, `sdhci_set_clock`,
//! `sdhci_set_power_noreg`, `sdhci_set_ios`,
//! `sdhci_start_signal_voltage_switch`, `sdhci_execute_tuning`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `__sdhci_read_caps` (reads only) + the pure half of `sdhci_setup_host` |
//! | [`Controller::init`] | `sdhci_init` (`sdhci_reset_for_all` / `INIT`, v4 mode, `sdhci_set_default_irqs`) |
//! | [`Controller::reset`] | `sdhci_reset` |
//! | [`Controller::set_clock`] | `sdhci_set_clock` + `sdhci_calc_clk` + `sdhci_enable_clk` |
//! | [`Controller::set_power`] | `sdhci_set_power_noreg` |
//! | [`Controller::set_ios`] | `sdhci_set_ios` |
//! | [`Controller::start_signal_voltage_switch`] | `sdhci_start_signal_voltage_switch` |
//! | [`Controller::execute_tuning`] | `sdhci_execute_tuning`, `__sdhci_execute_tuning`, `sdhci_send_tuning` |
//! | [`Controller::enable_card_detection`] | `sdhci_set_card_detection` |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Hal::sleep`, bounded by [`Timeouts`].

use core::time::Duration;
use hw::Hal;

use hw::pci::PciKey;
use hw::time::{ms, s, us};
use hw::{Bound, Diag, DmaBuffer, Mmio, PciConfig, Sleep, lifecycle, log, wait};

use crate::clock::{self, ClockInfo};
use crate::error::{CmdError, Error, Fault, Invalid, Result, Unsupported, Wait, flatten};
use crate::ios::{BusWidth, DriverType, Ios, PowerMode, SignalVoltage, Timing};
use crate::platform::{Host, Platform, Standard};
use crate::quirks::{self, Board, Chip, HostCaps, Quirks, Quirks2};
use crate::regs::{
    self, Capabilities, Capabilities1, ClockControl, HostControl, HostControl2, HostVersion,
    IntStatus, MaxCurrent, PowerControl, PresentState, Preset, SoftwareReset,
};
use crate::wire::adma::{self, AdmaLayout, AdmaRules};
use crate::wire::cmd::{Command, RespType, opcode};
use crate::wire::ocr;

/// Every bounded wait and fixed delay the driver performs, with Linux's
/// values. A [`Bound`] is a limit polled at most every `poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A `SOFTWARE_RESET` bit to clear (`sdhci_reset`: "Wait max 100 ms",
    /// `udelay(10)`).
    pub reset: Bound,
    /// `CLOCK_CONTROL.INT_STABLE` after `INT_EN` or `PLL_EN`
    /// (`sdhci_enable_clk`: "Wait max 150 ms", `udelay(10)`).
    pub clock_stable: Bound,
    /// The inhibit bits to clear before a command
    /// (`sdhci_send_command_retry`: 10 × `usleep_range(1000, 1250)`).
    pub inhibit: Bound,
    /// The software request timeout when nothing else bounds it
    /// (`sdhci_send_command`: `10 * HZ`), and how often
    /// [`Controller::request`] samples `INT_STATUS` (Linux is interrupt
    /// driven; this is the pure driver's rate).
    pub request: Bound,
    /// Buffer Read Ready after a tuning command (`sdhci_send_tuning`:
    /// `wait_event_timeout(.., msecs_to_jiffies(50))`).
    pub tuning_buffer_ready: Bound,
    /// Between tuning commands for CMD19 (`host->tuning_delay`: 1 ms for
    /// `MMC_SEND_TUNING_BLOCK`, none for CMD21).
    pub tuning_delay_cmd19: Duration,
    /// Settle after switching to 3.3 V signalling ("3.3V regulator output
    /// should be stable within 5 ms", `usleep_range(5000, 5500)`).
    pub signal_voltage_settle: Duration,
    /// `SDHCI_QUIRK_DELAY_AFTER_POWER`: "10ms delay between applying power
    /// and clock" (`mdelay(10)`).
    pub delay_after_power: Duration,
    /// `ios.power_delay_ms`: after power up, before and after the clock
    /// starts ("at least 74 clock sizes, or 1 ms"; Linux default 10 ms).
    pub power_delay: Duration,
    /// `mmc_power_cycle`: "Wait at least 1 ms according to SD spec" off.
    pub power_off_delay: Duration,
    /// `mmc_go_idle`: `mmc_delay(1)` around CMD0.
    pub go_idle_delay: Duration,
    /// ACMD41 to report power-up (`SD_APP_OP_COND_TIMEOUT_MS`: 2 s, every
    /// `SD_APP_OP_COND_PERIOD_US`: 10 ms).
    pub app_op_cond: Bound,
    /// CMD1 to report power-up (`MMC_OP_COND_TIMEOUT_MS`: 1 s, every
    /// `MMC_OP_COND_PERIOD_US`: 4 ms).
    pub op_cond: Bound,
    /// `__mmc_poll_for_busy`'s first sleep (32 µs), doubled each round.
    pub busy_poll_start: Duration,
    /// `__mmc_poll_for_busy`'s longest sleep (`udelay_max` 32768 µs).
    pub busy_poll_max: Duration,
    /// `mmc_set_uhs_voltage`: 1 ms after CMD11 before checking DAT0, and
    /// 1 ms after the switch.
    pub uhs_switch_delay: Duration,
    /// `mmc_host_set_uhs_voltage`: the clock stays gated "for at least
    /// 10 ms, though spec only says 5 ms".
    pub uhs_clock_gate: Duration,
    /// `MMC_ERASE_TIMEOUT_MS`: the cap on erase busy timeouts without
    /// `max_busy_timeout` (60 s).
    pub erase: Duration,
    /// `SD_DISCARD_TIMEOUT_MS`: the SD discard busy timeout (250 ms).
    pub sd_discard: Duration,
    /// `MMC_BLK_TIMEOUT_MS`: how long a card may stay in programming
    /// after a write before `card_busy_detect` gives up (10 s).
    pub blk_busy: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(100), us(10)),
        clock_stable: Bound::new(ms(150), us(10)),
        inhibit: Bound::new(ms(10), ms(1)),
        request: Bound::new(s(10), us(10)),
        tuning_buffer_ready: Bound::new(ms(50), us(10)),
        tuning_delay_cmd19: ms(1),
        signal_voltage_settle: ms(5),
        delay_after_power: ms(10),
        power_delay: ms(10),
        power_off_delay: ms(1),
        go_idle_delay: ms(1),
        app_op_cond: Bound::new(s(2), ms(10)),
        op_cond: Bound::new(s(1), ms(4)),
        busy_poll_start: us(32),
        busy_poll_max: us(32768),
        uhs_switch_delay: ms(1),
        uhs_clock_gate: ms(10),
        erase: s(60),
        sd_discard: ms(250),
        blk_busy: s(10),
    };
}

/// Every retry count and loop bound, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `MMC_CMD_RETRIES`: resend a failed command this many times.
    pub cmd: u8,
    /// `host->tuning_loop_count` (`MAX_TUNING_LOOP`): tuning commands
    /// before giving up.
    pub tuning_loop: u32,
    /// `sdhci_irq`'s `max_loops`: `INT_STATUS` rounds one
    /// [`IrqHandle::take_irq`](crate::IrqHandle::take_irq) reads before returning.
    pub irq_rounds: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        cmd: 3,
        tuning_loop: regs::MAX_TUNING_LOOP,
        irq_rounds: 16,
    };
}

/// Caller-supplied configuration: Linux's `sdhci_pci_fixes` row and the
/// knobs `sdhci_setup_host` takes from the host driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI function's identity (the revision selects JMicron's ADMA
    /// check at attach).
    pub pci: PciKey,
    /// The table row: quirks, forced capabilities.
    pub board: Board,
    /// `host->v4_mode`: enable Host Version 4 mode (GLI rows set it).
    pub v4_mode: bool,
    /// Never use DMA even if the controller offers it (`SDHCI_QUIRK_BROKEN_DMA`
    /// as a caller choice); every request then needs the caller's PIO.
    pub force_pio: bool,
    /// `host->sdma_boundary` (`SDHCI_DEFAULT_BOUNDARY_ARG`).
    pub sdma_boundary: u16,
    /// `ops->get_max_clock`: the base clock in Hz when the capabilities
    /// have none or `CAP_CLOCK_BASE_BROKEN`.
    pub base_clock_hz: Option<u32>,
    /// `host->timeout_clk` override in kHz (`ops->get_timeout_clock` /
    /// the board's forced value).
    pub timeout_clk_khz: Option<u32>,
    /// `host->max_timeout_count` (0xE).
    pub max_timeout_count: u8,
    /// `host->ocr_mask`: the available voltages, overriding the capabilities.
    pub ocr_mask: Option<u32>,
    /// Retry counts and loop bounds.
    pub retries: Retries,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a PCI function (`sdhci_pci_probe`): the
    /// `pci_ids[]` row, the subdevice row, the class rows and the
    /// probe-time quirk adjustments ([`quirks::board_for`]). `None` when
    /// `sdhci-pci` would not bind: no row and not the SDHCI class, or the
    /// SDHCI class with a vendor-specific interface ("Vendor specific
    /// interface. Aborting.", `-ENODEV`). Read the key with
    /// `PciKey::read_from(cfg)`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::board_for(key).map(|board| Self::for_board(key, board))
    }
    /// A configuration for an explicit board row.
    #[must_use]
    pub const fn for_board(pci: PciKey, board: Board) -> Self {
        Self {
            pci,
            board,
            v4_mode: board.v4_mode,
            force_pio: false,
            sdma_boundary: regs::DEFAULT_BOUNDARY_ARG,
            base_clock_hz: None,
            timeout_clk_khz: board.timeout_clk_khz,
            max_timeout_count: 0xe,
            ocr_mask: None,
            retries: Retries::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }
    /// `SDHCI_QUIRK_*` of the row.
    #[inline]
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.board.quirks
    }
    /// `SDHCI_QUIRK2_*` of the row.
    #[inline]
    #[must_use]
    pub const fn quirks2(&self) -> Quirks2 {
        self.board.quirks2
    }
    /// `sdhci_pci_probe`: the slot count and first BAR from `PCI_SLOT_INFO`
    /// (`None` when the first BAR is above 5: "Invalid first BAR").
    pub fn slot_info<C: PciConfig + ?Sized>(cfg: &C) -> Option<(u8, u8)> {
        let v = cfg.read8(regs::pci::SLOT_INFO);
        let first = regs::pci::first_bar(v);
        (first <= 5).then_some((regs::pci::slots(v), first))
    }
}

/// Where the slot is in its lifecycle (the crate docs' Lifecycle table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached: capabilities read, nothing written.
    New,
    /// Reset, interrupts programmed, card detection armed (`add_host`,
    /// `init`): requests may run.
    Up,
    /// `remove_host`: reset and every interrupt masked.
    Removed,
    /// A register read all ones (`SDHCI_DEVICE_DEAD`).
    Gone,
}

hw::staged! {
    State {
        New => Attached,
        Up => Running,
        Removed => Stopped,
        Gone => Failed,
    }
}

/// `sdhci_reset_for_reason`: why the CMD/DAT circuits are being reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetReason {
    /// `SDHCI_RESET_FOR_INIT`.
    Init,
    /// `SDHCI_RESET_FOR_REQUEST_ERROR`.
    RequestError,
    /// `SDHCI_RESET_FOR_REQUEST_ERROR_DATA_ONLY`.
    RequestErrorDataOnly,
    /// `SDHCI_RESET_FOR_TUNING_ABORT`.
    TuningAbort,
    /// `SDHCI_RESET_FOR_CARD_REMOVED`.
    CardRemoved,
}

/// What `Controller::new` learned from the capabilities and the row:
/// the pure half of `sdhci_setup_host`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HostInfo {
    /// `host->version` (`SPEC_*`).
    pub version: u8,
    /// `HOST_VERSION.VENDOR_VER`.
    pub vendor_version: u8,
    /// `host->caps`.
    pub caps: Capabilities,
    /// `host->caps1` (zero before v3.00).
    pub caps1: Capabilities1,
    /// `SDHCI_MAX_CURRENT`.
    pub max_current: MaxCurrent,
    /// `SDHCI_USE_SDMA`.
    pub use_sdma: bool,
    /// `SDHCI_USE_ADMA`.
    pub use_adma: bool,
    /// `SDHCI_USE_64_BIT_DMA`.
    pub dma64: bool,
    /// The ADMA descriptor layout in use (`host->desc_sz`).
    pub adma_layout: AdmaLayout,
    /// `SDHCI_AUTO_CMD12`.
    pub auto_cmd12: bool,
    /// `SDHCI_AUTO_CMD23`.
    pub auto_cmd23: bool,
    /// `host->max_clk`, `clk_mul`, `version`: the clock arithmetic inputs.
    pub clock: ClockInfo,
    /// `host->timeout_clk` in kHz (0 with `DATA_TIMEOUT_USES_SDCLK` until a clock is set).
    pub timeout_clk_khz: u32,
    /// `mmc->max_busy_timeout` in ms (0 = unknown).
    pub max_busy_timeout_ms: u32,
    /// `mmc->f_min`.
    pub f_min: u32,
    /// `mmc->f_max`.
    pub f_max: u32,
    /// `mmc->caps` / `caps2` as one flag set.
    pub host_caps: HostCaps,
    /// `mmc->ocr_avail`.
    pub ocr_avail: u32,
    /// `SDHCI_SIGNALING_330`.
    pub signaling_330: bool,
    /// `SDHCI_SIGNALING_180`.
    pub signaling_180: bool,
    /// `SDHCI_SIGNALING_120`.
    pub signaling_120: bool,
    /// `SDHCI_SDR50_NEEDS_TUNING`.
    pub sdr50_needs_tuning: bool,
    /// `host->tuning_count`: the re-tuning period in seconds (0 = none).
    pub tuning_count: u32,
    /// `host->tuning_mode`.
    pub tuning_mode: u32,
    /// `mmc->max_blk_size`.
    pub max_blk_size: u16,
    /// `mmc->max_blk_count`.
    pub max_blk_count: u16,
    /// `mmc->max_segs`.
    pub max_segs: usize,
}

impl HostInfo {
    /// `mmc_host_can_uhs`: any UHS-I mode in `host_caps`.
    #[inline]
    #[must_use]
    pub const fn can_uhs(&self) -> bool {
        self.host_caps.intersects(HostCaps::UHS)
    }
    /// `MMC_CAP_8_BIT_DATA`.
    #[inline]
    #[must_use]
    pub const fn can_8bit(&self) -> bool {
        self.host_caps.contains(HostCaps::BIT_DATA_8)
    }
    /// `MMC_CAP_4_BIT_DATA`.
    #[inline]
    #[must_use]
    pub const fn can_4bit(&self) -> bool {
        self.host_caps.contains(HostCaps::BIT_DATA_4)
    }
    /// Can any DMA engine be used?
    #[inline]
    #[must_use]
    pub const fn use_dma(&self) -> bool {
        self.use_sdma || self.use_adma
    }
    /// `mmc_card_is_removable`.
    #[inline]
    #[must_use]
    pub const fn removable(&self) -> bool {
        !self.host_caps.contains(HostCaps::NONREMOVABLE)
    }
}

/// The host controller: one slot's register block, its ADMA table and the
/// bring-up state. See the [crate docs](crate) for ownership.
pub struct Controller<M: Mmio, D: DmaBuffer, P: Host = Standard> {
    pub(crate) platform: P,
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) info: HostInfo,
    pub(crate) adma: Option<D>,
    /// Cached interrupt enable (`host->ier`).
    pub(crate) ier: u32,
    /// `host->clock`: the requested clock.
    pub(crate) clock: u32,
    /// `mmc->actual_clock`.
    pub(crate) actual_clock: u32,
    /// `host->pwr`.
    pub(crate) pwr: u8,
    /// `host->timing`.
    pub(crate) timing: Timing,
    /// `host->drv_type`.
    pub(crate) drv_type: DriverType,
    /// `host->preset_enabled`.
    pub(crate) preset_enabled: bool,
    /// `host->reinit_uhs`.
    pub(crate) reinit_uhs: bool,
    /// `host->bus_on` (informational; runtime PM is the caller's).
    pub(crate) bus_on: bool,
    /// The lifecycle stage; `Gone` is `host->flags & SDHCI_DEVICE_DEAD`.
    pub(crate) state: State,
    /// `host->ios`: the bus settings last applied.
    pub(crate) ios: Ios,
    /// The request in flight (`host->cmd`, `host->data`, ...).
    pub(crate) inflight: Option<crate::io::InFlight>,
    /// A card insertion/removal interrupt was seen (`host->thread_isr`).
    pub(crate) card_event: bool,
    /// A powered medium left. Notification delivery cannot revalidate it.
    pub(crate) ejected: bool,
    /// `SDHCI_HS400_TUNING`.
    pub(crate) hs400_tuning: bool,
    pub(crate) retune: crate::card::retune::Schedule,
    pub(crate) partition_pending: bool,
    pub(crate) pm: crate::card::pm::Record,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: read `HOST_VERSION`, the capabilities and `MAX_CURRENT`
    /// (`__sdhci_read_caps` without its reset), derive the DMA, clock,
    /// voltage and capability decisions of `sdhci_setup_host`, validate
    /// the ADMA table (`SDHCI_ADMA2_DESC_ALIGN`, at least two descriptors).
    /// Writes nothing. `adma_table` is the caller's descriptor memory
    /// (`host->adma_table`); `None` leaves SDMA (one segment per request)
    /// or, without that, PIO.
    pub fn new(regs: M, adma_table: Option<D>, cfg: Config) -> Result<Self> {
        Self::attach(regs, adma_table, &cfg, Standard)
    }
}

impl<M: Mmio, D: DmaBuffer, P: Host> Controller<M, D, P> {
    pub(crate) async fn reset_card_for_init<H: Hal>(&mut self, hal: &H) -> Result<()>
    where
        P: Platform<H>,
    {
        self.retune = crate::card::retune::Schedule::default();
        if self.info.host_caps.contains(HostCaps::HW_RESET) {
            let r = P::reset_card(self, hal).await;
            self.gone_on(hal, r)?;
        }
        Ok(())
    }

    /// Vendor state, or the zero-sized standard SDHCI implementation.
    #[must_use]
    pub const fn platform(&self) -> &P {
        &self.platform
    }

    /// Return the register handle, table and platform resources after teardown.
    pub fn into_parts(self) -> (M, Option<D>, P) {
        (self.regs, self.adma, self.platform)
    }

    #[allow(clippy::too_many_lines)]
    pub(crate) fn attach(
        regs: M,
        adma_table: Option<D>,
        cfg: &Config,
        platform: P,
    ) -> Result<Self> {
        let q = cfg.quirks();
        let q2 = cfg.quirks2();
        let hv: HostVersion = regs.read(regs::HOST_VERSION);
        if hv.is_all_ones() {
            return Err(Error::Gone);
        }
        let version = hv.get(HostVersion::SPEC_VER) as u8;
        let vendor_version = hv.get(HostVersion::VENDOR_VER) as u8;
        let (caps, caps1) = if let Some((c, c1)) = cfg.board.caps_override {
            (Capabilities(c), Capabilities1(c1))
        } else {
            let c: Capabilities = regs.read(regs::CAPABILITIES);
            let c1 = if version >= regs::SPEC_300 {
                regs.read(regs::CAPABILITIES_1)
            } else {
                Capabilities1(0)
            };
            (c, c1)
        };
        if caps.is_all_ones() {
            return Err(Error::Gone);
        }
        let max_current: MaxCurrent = regs.read(regs::MAX_CURRENT);

        // DMA engines (sdhci_setup_host).
        let mut use_sdma = q.contains(Quirks::FORCE_DMA) || caps.is_set(Capabilities::CAN_DO_SDMA);
        if q.contains(Quirks::BROKEN_DMA) {
            use_sdma = false;
        }
        let mut use_adma = version >= regs::SPEC_200 && caps.is_set(Capabilities::CAN_DO_ADMA2);
        if q.contains(Quirks::BROKEN_ADMA) {
            use_adma = false;
        }
        // jmicron_probe_slot: revision-0 chips below vendor version 0xAC have
        // "lots of nasty glitches in the ADMA engine" (BROKEN_ADMA, resolved
        // here once rather than added to the quirks after attach).
        if cfg.board.chip == Chip::Jmicron
            && quirks::jmicron_adma_broken(cfg.pci.revision, vendor_version)
        {
            use_adma = false;
        }
        let mut dma64 = if version >= regs::SPEC_410 && cfg.v4_mode {
            caps.is_set(Capabilities::CAN_64BIT_V4)
        } else {
            caps.is_set(Capabilities::CAN_64BIT)
        };
        if q2.contains(Quirks2::BROKEN_64_BIT_DMA) {
            dma64 = false;
        }
        if cfg.force_pio {
            use_sdma = false;
            use_adma = false;
        }
        // SDMA does not support 64-bit DMA if v4 mode not set.
        if dma64 && !cfg.v4_mode {
            use_sdma = false;
        }
        let adma_layout = if !dma64 {
            AdmaLayout::Addr32
        } else if cfg.v4_mode {
            AdmaLayout::Addr64V4
        } else {
            AdmaLayout::Addr64
        };
        match &adma_table {
            Some(t) if use_adma => {
                if !t.bus_addr().is_aligned(adma::ADMA2_DESC_ALIGN) {
                    return Err(Invalid::BufferMisaligned {
                        align: adma::ADMA2_DESC_ALIGN,
                    }
                    .into());
                }
                let need = 2 * adma_layout.desc_size();
                if t.len() < need {
                    return Err(Invalid::BufferTooSmall {
                        need,
                        have: t.len(),
                    }
                    .into());
                }
            }
            _ => use_adma = false,
        }

        // Clocks.
        let base_mhz = if version >= regs::SPEC_300 {
            caps.clock_base_v3()
        } else {
            caps.clock_base_v2()
        };
        let mut max_clk = base_mhz * 1_000_000;
        if max_clk == 0 || q.contains(Quirks::CAP_CLOCK_BASE_BROKEN) {
            max_clk = cfg.base_clock_hz.ok_or(Unsupported::NoBaseClock)?;
        }
        let mut clk_mul = caps1.get(Capabilities1::CLOCK_MUL);
        if clk_mul != 0 {
            clk_mul += 1;
        }
        let clock = ClockInfo {
            version,
            max_clk,
            clk_mul,
            div_zero_broken: q2.contains(Quirks2::CLOCK_DIV_ZERO_BROKEN),
        };
        let mut timeout_clk_khz = 0;
        let mut max_busy_timeout_ms = 0;
        if !q.contains(Quirks::DATA_TIMEOUT_USES_SDCLK) {
            let mut t = caps.get(Capabilities::TIMEOUT_CLK);
            if caps.is_set(Capabilities::TIMEOUT_CLK_UNIT) {
                t *= 1000;
            }
            if t == 0 {
                t = cfg.timeout_clk_khz.ok_or(Unsupported::NoTimeoutClock)?;
            }
            if let Some(o) = cfg.timeout_clk_khz {
                t = o;
            }
            timeout_clk_khz = t;
            max_busy_timeout_ms = clock::max_busy_timeout_ms(t, cfg.max_timeout_count);
        }
        if q2.contains(Quirks2::DISABLE_HW_TIMEOUT) {
            max_busy_timeout_ms = 0;
        }

        // Host capabilities.
        let mut hc = cfg.board.caps | HostCaps::CMD23;
        let auto_cmd12 = q.contains(Quirks::MULTIBLOCK_READ_ACMD12);
        let auto_cmd23 = version >= regs::SPEC_300
            && (use_adma || !use_sdma || cfg.v4_mode)
            && !q2.contains(Quirks2::ACMD23_BROKEN);
        let mut caps1_eff = caps1;
        if q.contains(Quirks::FORCE_1_BIT_DATA) {
            caps1_eff = caps1_eff
                .without(Capabilities1::SUPPORT_SDR104)
                .without(Capabilities1::SUPPORT_SDR50)
                .without(Capabilities1::SUPPORT_DDR50);
            if q2.contains(Quirks2::CAPS_BIT63_FOR_HS400) {
                caps1_eff = caps1_eff.without(Capabilities1::SUPPORT_HS400);
            }
            hc = hc.without(HostCaps::HS200 | HostCaps::HS400 | HostCaps::HS400_ES);
            hc = hc.without(HostCaps::DDR | HostCaps::UHS);
            hc = hc.without(HostCaps::BIT_DATA_8);
        } else {
            hc |= HostCaps::BIT_DATA_4;
        }
        if q2.contains(Quirks2::HOST_NO_CMD23) {
            hc = hc.without(HostCaps::CMD23);
        }
        if caps.is_set(Capabilities::CAN_DO_HISPD) {
            hc |= HostCaps::SD_HIGHSPEED | HostCaps::MMC_HIGHSPEED;
        }
        if q.contains(Quirks::BROKEN_CARD_DETECTION) && !hc.contains(HostCaps::NONREMOVABLE) {
            hc |= HostCaps::NEEDS_POLL;
        }
        if q2.contains(Quirks2::NO_1_8_V) {
            caps1_eff = caps1_eff
                .without(Capabilities1::SUPPORT_SDR104)
                .without(Capabilities1::SUPPORT_SDR50)
                .without(Capabilities1::SUPPORT_DDR50);
            hc = hc.without(HostCaps::HSX00_1_8V | HostCaps::HS400_ES);
            hc = hc.without(HostCaps::DDR_1_8V | HostCaps::UHS);
        }
        if caps1_eff.is_set(Capabilities1::SUPPORT_SDR104)
            || caps1_eff.is_set(Capabilities1::SUPPORT_SDR50)
            || caps1_eff.is_set(Capabilities1::SUPPORT_DDR50)
        {
            hc |= HostCaps::UHS_SDR12 | HostCaps::UHS_SDR25;
        }
        if caps1_eff.is_set(Capabilities1::SUPPORT_SDR104) {
            hc |= HostCaps::UHS_SDR104 | HostCaps::UHS_SDR50;
            if !q2.contains(Quirks2::BROKEN_HS200) {
                hc |= HostCaps::HS200;
            }
        } else if caps1_eff.is_set(Capabilities1::SUPPORT_SDR50) {
            hc |= HostCaps::UHS_SDR50;
        }
        if q2.contains(Quirks2::CAPS_BIT63_FOR_HS400)
            && caps1_eff.is_set(Capabilities1::SUPPORT_HS400)
        {
            hc |= HostCaps::HS400;
        }
        // No vqmmc regulator here: 1.2 V modes need one (`MMC_CAP2_HSX00_1_2V` dropped).
        hc = hc.without(HostCaps::HSX00_1_2V);
        if caps1_eff.is_set(Capabilities1::SUPPORT_DDR50) && !q2.contains(Quirks2::BROKEN_DDR50) {
            hc |= HostCaps::UHS_DDR50;
        }
        let sdr50_needs_tuning = caps1_eff.is_set(Capabilities1::USE_SDR50_TUNING);
        if caps1_eff.is_set(Capabilities1::DRIVER_TYPE_A) {
            hc |= HostCaps::DRIVER_TYPE_A;
        }
        if caps1_eff.is_set(Capabilities1::DRIVER_TYPE_C) {
            hc |= HostCaps::DRIVER_TYPE_C;
        }
        if caps1_eff.is_set(Capabilities1::DRIVER_TYPE_D) {
            hc |= HostCaps::DRIVER_TYPE_D;
        }
        let mut tuning_count = caps1_eff.get(Capabilities1::RETUNING_TIMER_COUNT);
        if tuning_count != 0 {
            tuning_count = 1 << (tuning_count - 1);
        }
        let tuning_mode = caps1_eff.get(Capabilities1::RETUNING_MODE);

        // Voltages.
        let mut ocr_avail = ocr::ocr_avail(
            caps.is_set(Capabilities::CAN_VDD_330),
            caps.is_set(Capabilities::CAN_VDD_300),
            caps.is_set(Capabilities::CAN_VDD_180),
        );
        if let Some(m) = cfg.ocr_mask {
            ocr_avail = m;
        }
        if ocr_avail == 0 {
            return Err(Unsupported::NoVoltages.into());
        }
        let signaling_180 = hc.intersects(HostCaps::UHS | HostCaps::DDR_1_8V)
            || hc.intersects(HostCaps::HS200_1_8V_SDR | HostCaps::HS400_1_8V);
        let signaling_120 = hc.intersects(HostCaps::HSX00_1_2V);

        // Request geometry.
        let max_blk_size = if q.contains(Quirks::FORCE_BLK_SZ_2048) {
            2048
        } else {
            let m = caps.get(Capabilities::MAX_BLOCK);
            if m >= 3 { 512 } else { 512 << m }
        };
        let max_blk_count = if q.contains(Quirks::NO_MULTIBLOCK) {
            1
        } else {
            regs::MAX_BLK_COUNT
        };
        let max_segs = if use_adma {
            regs::MAX_SEGS
        } else if use_sdma {
            1
        } else {
            regs::MAX_SEGS
        };
        let f_min = clock.f_min();
        let f_max = clock.f_max();

        let info = HostInfo {
            version,
            vendor_version,
            caps,
            caps1: caps1_eff,
            max_current,
            use_sdma,
            use_adma,
            dma64,
            adma_layout,
            auto_cmd12,
            auto_cmd23,
            clock,
            timeout_clk_khz,
            max_busy_timeout_ms,
            f_min,
            f_max,
            host_caps: hc,
            ocr_avail,
            signaling_330: true,
            signaling_180,
            signaling_120,
            sdr50_needs_tuning,
            tuning_count,
            tuning_mode,
            max_blk_size,
            max_blk_count,
            max_segs,
        };
        Ok(Self {
            platform,
            regs,
            cfg: *cfg,
            info,
            adma: adma_table,
            ier: 0,
            clock: 0,
            actual_clock: 0,
            pwr: 0,
            timing: Timing::Legacy,
            drv_type: DriverType::B,
            preset_enabled: false,
            reinit_uhs: false,
            bus_on: false,
            state: State::New,
            ios: Ios::default(),
            inflight: None,
            card_event: false,
            ejected: false,
            hs400_tuning: false,
            retune: crate::card::retune::Schedule::default(),
            partition_pending: false,
            pm: crate::card::pm::Record::default(),
        })
    }

    /// The configuration.
    #[inline]
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The quirks.
    #[inline]
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.board.quirks
    }
    /// The second quirk set.
    #[inline]
    #[must_use]
    pub const fn quirks2(&self) -> Quirks2 {
        self.cfg.board.quirks2
    }
    /// The wait bounds.
    #[inline]
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register handle.
    #[inline]
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// What attach learned.
    #[inline]
    #[must_use]
    pub const fn info(&self) -> &HostInfo {
        &self.info
    }
    /// The bus settings last applied (`host->ios`).
    #[inline]
    #[must_use]
    pub const fn ios(&self) -> &Ios {
        &self.ios
    }
    /// `mmc->actual_clock`: what the card is clocked at.
    #[inline]
    #[must_use]
    pub const fn actual_clock(&self) -> u32 {
        self.actual_clock
    }
    /// `host->ier`.
    #[inline]
    #[must_use]
    pub const fn ier(&self) -> u32 {
        self.ier
    }
    /// `host->preset_enabled`.
    #[inline]
    #[must_use]
    pub const fn preset_enabled(&self) -> bool {
        self.preset_enabled
    }
    /// `SDHCI_DEVICE_DEAD`: a register read as all ones.
    #[inline]
    #[must_use]
    pub const fn is_dead(&self) -> bool {
        matches!(self.state, State::Gone)
    }
    /// The lifecycle stage.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The ADMA table, if ADMA is in use.
    #[inline]
    #[must_use]
    pub fn adma_table(&self) -> Option<&D> {
        self.adma.as_ref().filter(|_| self.info.use_adma)
    }
    /// Take the caller's ADMA table back (teardown), whether or not
    /// ADMA was used.
    #[must_use]
    pub fn into_buffer(self) -> Option<D> {
        self.adma
    }
    /// The chip-specific ADMA rules (`host->max_adma`, the end-attribute
    /// quirk, the 32-bit size quirk).
    #[inline]
    #[must_use]
    pub const fn adma_rules(&self) -> AdmaRules {
        AdmaRules {
            max_adma: if self
                .cfg
                .board
                .quirks
                .contains(Quirks::BROKEN_ADMA_ZEROLEN_DESC)
            {
                adma::MAX_ADMA_NO_ZEROLEN
            } else {
                adma::MAX_ADMA
            },
            no_endattr_in_nopdesc: self
                .cfg
                .board
                .quirks
                .contains(Quirks::NO_ENDATTR_IN_NOPDESC),
            len_multiple_of_4: self.cfg.board.quirks.contains(Quirks::ADMA_SIZE_32BIT),
        }
    }

    // -----------------------------------------------------------------------
    // Interrupt enables and card detection
    // -----------------------------------------------------------------------

    /// Write `host->ier` to both enable registers (Linux writes both every
    /// time: status enable and signal enable track each other).
    pub(crate) fn write_ier(&self) {
        self.regs.write(regs::INT_ENABLE, IntStatus(self.ier));
        self.regs.write(regs::SIGNAL_ENABLE, IntStatus(self.ier));
    }

    /// `sdhci_set_default_irqs`: the interrupts every request wants, plus
    /// `RETUNE` in tuning modes 2 and 3.
    pub fn set_default_irqs(&mut self) {
        self.ier = IntStatus::DEFAULT_IER;
        if self.info.tuning_mode == regs::TUNING_MODE_2
            || self.info.tuning_mode == regs::TUNING_MODE_3
        {
            self.ier |= 1 << 12;
        }
        self.write_ier();
    }

    /// `sdhci_set_card_detection(host, enable)`: arm the insertion or
    /// removal interrupt matching the present state. A no-op with
    /// `BROKEN_CARD_DETECTION` or a non-removable card.
    pub fn set_card_detection(&mut self, enable: bool) {
        if self.quirks().contains(Quirks::BROKEN_CARD_DETECTION) || !self.info.removable() {
            return;
        }
        if enable {
            let present = self.present_state().is_set(PresentState::CARD_PRESENT);
            self.ier &= !IntStatus::CARD_DETECT;
            self.ier |= if present { 1 << 7 } else { 1 << 6 };
        } else {
            self.ier &= !IntStatus::CARD_DETECT;
        }
        self.write_ier();
    }
    /// `sdhci_enable_card_detection`.
    #[inline]
    pub fn enable_card_detection(&mut self) {
        self.set_card_detection(true);
    }
    /// `sdhci_disable_card_detection`.
    #[inline]
    pub fn disable_card_detection(&mut self) {
        self.set_card_detection(false);
    }

    /// `PRESENT_STATE`.
    #[inline]
    #[must_use]
    pub fn present_state(&self) -> PresentState {
        self.regs.read(regs::PRESENT_STATE)
    }
    /// `sdhci_get_cd` without the GPIO: present if non-removable or
    /// `BROKEN_CARD_DETECTION` (polling assumes present), else
    /// `PRESENT_STATE.CARD_PRESENT`.
    #[must_use]
    pub fn card_present(&self) -> bool {
        if self.is_dead() {
            return false;
        }
        if let Some(present) = self.platform.present() {
            return present;
        }
        if !self.info.removable() || self.quirks().contains(Quirks::BROKEN_CARD_DETECTION) {
            return true;
        }
        self.present_state().is_set(PresentState::CARD_PRESENT)
    }
    /// `sdhci_get_ro`: the write-protect switch (inverted with
    /// `INVERTED_WRITE_PROTECT`), `false` when dead.
    #[must_use]
    pub fn read_only(&self) -> bool {
        if self.is_dead() {
            return false;
        }
        if let Some(ro) = self.platform.read_only() {
            return ro;
        }
        let ro = !self.present_state().is_set(PresentState::WRITE_PROTECT);
        ro ^ self.quirks().contains(Quirks::INVERTED_WRITE_PROTECT)
    }
    /// `sdhci_card_busy`: DAT0 low.
    #[inline]
    #[must_use]
    pub fn card_busy(&self) -> bool {
        !self.present_state().dat0_high()
    }
    // Linux mmc_sd_detect removes the previous card and powers the bus
    // down before another identification. A new level alone says nothing
    // about identity, voltage, timing or the previous transfer.
    #[inline]
    pub(crate) fn check_medium(&self) -> Result<()> {
        if !self.ejected {
            return Ok(());
        }
        if self.is_dead() {
            return Err(Error::Gone);
        }
        if self.card_present() {
            Err(Fault::CardChanged.into())
        } else {
            Err(Fault::NoCard.into())
        }
    }

    /// A card insertion or removal interrupt was seen since the last call
    /// (`sdhci_thread_irq`'s `mmc_detect_change`). Reading this flag does
    /// not clear a powered ejection. After draining all requests, call
    /// [`crate::card::ops::power_off`] and re-attach before new transfers.
    pub fn take_card_event(&mut self) -> bool {
        core::mem::take(&mut self.card_event)
    }

    // -----------------------------------------------------------------------
    // Reset and init
    // -----------------------------------------------------------------------

    /// `sdhci_reset(host, mask)`: write the reset bits and wait for the
    /// hardware to clear them (100 ms). `RESET_ALL` invalidates the clock
    /// and bus settings ("Reset-all turns off SD Bus Power").
    pub async fn reset<H: Sleep + Diag>(&mut self, hal: &H, mask: u8) -> Result<()>
    where
        P: Platform<H>,
    {
        if mask & SoftwareReset::RESET_ALL != 0 {
            self.platform.check_power(true)?;
        }
        self.regs.write(regs::SOFTWARE_RESET, SoftwareReset(mask));
        let r = P::resetting(self, hal, mask).await;
        self.gone_on(hal, r)?;
        if mask & SoftwareReset::RESET_ALL != 0 {
            self.clock = 0;
            self.actual_clock = 0;
            self.pwr = 0;
            self.bus_on = false;
            self.ios = Ios::default();
            self.timing = self.ios.timing;
            self.drv_type = self.ios.drv_type;
            self.hs400_tuning = false;
        }
        let r = wait::until(
            hal,
            Wait::ResetClear { mask },
            self.cfg.timeouts.reset,
            || {
                let v: SoftwareReset = self.regs.read(regs::SOFTWARE_RESET);
                if v.is_all_ones() {
                    Some(Err(Error::Gone))
                } else {
                    (v.0 & mask == 0).then_some(Ok(()))
                }
            },
        )
        .await;
        self.gone_on(hal, flatten(r))?;
        if mask & SoftwareReset::RESET_ALL != 0 {
            self.ejected = false;
        }
        Ok(())
    }

    /// A control step that found the controller gone (a register read all
    /// ones) enters [`State::Gone`].
    pub(crate) fn gone_on<H: Diag, T>(&mut self, hal: &H, r: Result<T>) -> Result<T> {
        if matches!(r, Err(Error::Gone)) && self.state != State::Gone {
            lifecycle::enter(hal, &mut self.state, State::Gone);
        }
        r
    }

    /// `sdhci_do_reset`: [`reset`](Self::reset) unless `NO_CARD_NO_RESET`
    /// and no card is present (returns `Ok(false)` then).
    pub async fn do_reset<H: Sleep + Diag>(&mut self, hal: &H, mask: u8) -> Result<bool>
    where
        P: Platform<H>,
    {
        if self.quirks().contains(Quirks::NO_CARD_NO_RESET) && !self.card_present() {
            return Ok(false);
        }
        self.reset(hal, mask).await?;
        Ok(true)
    }

    /// `sdhci_reset_for_all`: `RESET_ALL`; "resetting the controller
    /// clears many" (`preset_enabled`). Bus mastering (`enable_dma`) is the
    /// caller's PCI command register.
    pub async fn reset_for_all<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()>
    where
        P: Platform<H>,
    {
        if self.do_reset(hal, SoftwareReset::RESET_ALL).await? {
            self.preset_enabled = false;
        }
        Ok(())
    }

    /// `sdhci_reset_for_reason`: CMD and DAT together with
    /// `ISSUE_CMD_DAT_RESET_TOGETHER` or for `Init`, one after the other
    /// for errors, DAT only for `RequestErrorDataOnly`.
    pub async fn reset_for<H: Sleep + Diag>(&mut self, hal: &H, reason: ResetReason) -> Result<()>
    where
        P: Platform<H>,
    {
        if self
            .quirks2()
            .contains(Quirks2::ISSUE_CMD_DAT_RESET_TOGETHER)
        {
            self.do_reset(hal, SoftwareReset::RESET_CMD | SoftwareReset::RESET_DATA)
                .await?;
            return Ok(());
        }
        match reason {
            ResetReason::Init => {
                self.do_reset(hal, SoftwareReset::RESET_CMD | SoftwareReset::RESET_DATA)
                    .await?;
            }
            ResetReason::RequestError | ResetReason::TuningAbort | ResetReason::CardRemoved => {
                self.do_reset(hal, SoftwareReset::RESET_CMD).await?;
                self.do_reset(hal, SoftwareReset::RESET_DATA).await?;
            }
            ResetReason::RequestErrorDataOnly => {
                self.do_reset(hal, SoftwareReset::RESET_DATA).await?;
            }
        }
        Ok(())
    }

    /// `sdhci_do_enable_v4_mode`.
    fn enable_v4_mode(&self) {
        let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
        if !c2.is_set(HostControl2::V4_MODE) {
            self.regs
                .write(regs::HOST_CONTROL2, c2.with(HostControl2::V4_MODE, 1));
        }
    }

    /// `sdhci_init(host, soft)`: reset (`Init` for a soft init, all
    /// otherwise), enable v4 mode if configured, program the default
    /// interrupts. A soft init forces the clock and UHS state to be
    /// reprogrammed by the next [`set_ios`](Self::set_ios), which the
    /// caller issues (Linux calls `set_ios` from here).
    pub async fn init<H: Sleep + Diag>(&mut self, hal: &H, soft: bool) -> Result<()>
    where
        P: Platform<H>,
    {
        if soft {
            self.reset_for(hal, ResetReason::Init).await?;
        } else {
            self.reset_for_all(hal).await?;
        }
        if self.cfg.v4_mode {
            self.enable_v4_mode();
        }
        self.set_default_irqs();
        self.inflight = None;
        if self.state != State::Up {
            lifecycle::enter(hal, &mut self.state, State::Up);
        }
        if soft {
            self.clock = 0;
            self.reinit_uhs = true;
        }
        Ok(())
    }

    /// `sdhci_reinit`: a full init plus card detection (`sdhci_set_ios_common`
    /// on power off, `sdhci_resume_host`).
    pub async fn reinit<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()>
    where
        P: Platform<H>,
    {
        self.init(hal, false).await?;
        self.enable_card_detection();
        Ok(())
    }

    /// `__sdhci_add_host`'s hardware part: a full init and card detection.
    /// The caller has already enabled PCI bus mastering (`sdhci_pci_enable_dma`).
    pub async fn add_host<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()>
    where
        P: Platform<H>,
    {
        let r = P::prepare(self, hal).await;
        self.gone_on(hal, r)?;
        self.init(hal, false).await?;
        self.enable_card_detection();
        log!(
            hal,
            Info,
            "SDHCI controller spec {} using {}",
            regs::spec_name(self.info.version),
            if self.info.use_adma {
                if self.info.dma64 {
                    "ADMA 64-bit"
                } else {
                    "ADMA"
                }
            } else if self.info.use_sdma {
                "DMA"
            } else {
                "PIO"
            }
        );
        Ok(())
    }

    /// `sdhci_remove_host`'s register side: reset everything and mask all
    /// interrupts.
    pub async fn remove_host<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()>
    where
        P: Platform<H>,
    {
        if !self.is_dead() {
            self.platform.check_power(true)?;
            self.disable_card_detection();
            self.reset_for_all(hal).await?;
        }
        self.ier = 0;
        if !self.is_dead() {
            self.write_ier();
        }
        let r = P::remove(self, hal).await;
        self.gone_on(hal, r)?;
        if !self.is_dead() {
            lifecycle::enter(hal, &mut self.state, State::Removed);
        }
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Clock
    // -----------------------------------------------------------------------

    /// `sdhci_get_preset_value`: the preset register for the current timing.
    #[must_use]
    pub fn preset_value(&self) -> Preset {
        let reg = match self.timing {
            Timing::MmcHs | Timing::SdHs => regs::PRESET_FOR_HIGH_SPEED,
            // Legacy: "Invalid UHS-I mode selected", SDR12 preset.
            Timing::UhsSdr12 | Timing::Legacy => regs::PRESET_FOR_SDR12,
            Timing::UhsSdr25 => regs::PRESET_FOR_SDR25,
            Timing::UhsSdr50 => regs::PRESET_FOR_SDR50,
            Timing::UhsSdr104 | Timing::MmcHs200 => regs::PRESET_FOR_SDR104,
            Timing::UhsDdr50 | Timing::MmcDdr52 => regs::PRESET_FOR_DDR50,
            Timing::MmcHs400 => regs::PRESET_FOR_HS400,
        };
        self.regs.read(reg)
    }

    /// `sdhci_enable_clk`: write the divider with `INT_EN`, wait for
    /// `INT_STABLE` (150 ms), in v4.10 mode enable the PLL and wait again,
    /// then `CARD_EN`.
    pub async fn enable_clk<H: Sleep + Diag>(&mut self, hal: &H, clk: ClockControl) -> Result<()> {
        let bound = self.cfg.timeouts.clock_stable;
        let clk = clk.with(ClockControl::INT_EN, 1);
        self.regs.write(regs::CLOCK_CONTROL, clk);
        let (cc, stable) = (regs::CLOCK_CONTROL, ClockControl::INT_STABLE);
        let r = wait::bit(
            hal,
            Wait::InternalClockStable,
            &self.regs,
            cc,
            stable,
            true,
            bound,
        )
        .await;
        let mut clk = self.gone_on(hal, r.map_err(Error::from))?;
        if self.info.version >= regs::SPEC_410 && self.cfg.v4_mode {
            clk = clk
                .with(ClockControl::PLL_EN, 1)
                .without(ClockControl::INT_STABLE);
            self.regs.write(regs::CLOCK_CONTROL, clk);
            let r = wait::bit(hal, Wait::PllStable, &self.regs, cc, stable, true, bound).await;
            clk = self.gone_on(hal, r.map_err(Error::from))?;
        }
        self.regs
            .write(regs::CLOCK_CONTROL, clk.with(ClockControl::CARD_EN, 1));
        Ok(())
    }

    /// `sdhci_set_clock(host, clock)`: stop the clock, and for a non-zero
    /// request compute the divider ([`clock::calc_clk`]) and enable it.
    /// On Intel rows the card clock is stopped first to avoid glitches
    /// (`sdhci_intel_set_clock`). Records `actual_clock`.
    pub async fn set_clock<H: Sleep + Diag>(&mut self, hal: &H, hz: u32) -> Result<()>
    where
        P: Platform<H>,
    {
        if hz != 0 {
            self.check_medium()?;
        }
        let r = P::clock(self, hal, hz).await;
        self.gone_on(hal, r)
    }

    pub(crate) async fn standard_clock<H: Sleep + Diag>(&mut self, hal: &H, hz: u32) -> Result<()> {
        if matches!(
            self.cfg.board.chip,
            Chip::IntelBytEmmc
                | Chip::IntelBytSd
                | Chip::IntelBytSdio
                | Chip::IntelGlkEmmc
                | Chip::NiBytSdio
        ) {
            let clk: ClockControl = self.regs.read(regs::CLOCK_CONTROL);
            if clk.is_set(ClockControl::CARD_EN) {
                self.regs
                    .write(regs::CLOCK_CONTROL, clk.without(ClockControl::CARD_EN));
            }
        }
        self.actual_clock = 0;
        self.regs.write(regs::CLOCK_CONTROL, ClockControl(0));
        if hz == 0 {
            return Ok(());
        }
        let preset = if self.preset_enabled {
            Some(self.preset_value())
        } else {
            None
        };
        let cur: ClockControl = self.regs.read(regs::CLOCK_CONTROL);
        let calc = clock::calc_clk(&self.info.clock, hz, preset, cur);
        self.actual_clock = calc.actual;
        self.enable_clk(hal, calc.ctrl).await
    }

    // -----------------------------------------------------------------------
    // Power, bus width, signalling
    // -----------------------------------------------------------------------

    /// `sdhci_set_power_noreg`: program `POWER_CONTROL` for `vdd_bit`
    /// (an OCR bit index) or off, honouring `SINGLE_POWER_WRITE`,
    /// `NO_SIMULT_VDD_AND_POWER` and `DELAY_AFTER_POWER`.
    pub async fn set_power<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        mode: PowerMode,
        vdd_bit: u8,
    ) -> Result<()>
    where
        P: Platform<H>,
    {
        if mode != PowerMode::Off {
            self.check_medium()?;
        }
        let r = P::power(self, hal, mode, vdd_bit).await;
        self.gone_on(hal, r)?;
        if mode == PowerMode::Off {
            self.ejected = false;
        }
        Ok(())
    }

    pub(crate) async fn standard_power<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        mode: PowerMode,
        vdd_bit: u8,
    ) -> Result<()> {
        let mut pwr = 0u8;
        if mode != PowerMode::Off {
            pwr = ocr::power_control_voltage(vdd_bit).unwrap_or_else(|| {
                log!(hal, Warn, "Invalid vdd {vdd_bit:#x}");
                0
            });
        }
        if self.pwr == pwr {
            return Ok(());
        }
        self.pwr = pwr;
        if pwr == 0 {
            self.regs.write(regs::POWER_CONTROL, PowerControl(0));
            if self.quirks2().contains(Quirks2::CARD_ON_NEEDS_BUS_ON) {
                self.bus_on = false;
            }
        } else {
            if !self.quirks().contains(Quirks::SINGLE_POWER_WRITE) {
                self.regs.write(regs::POWER_CONTROL, PowerControl(0));
            }
            if self.quirks().contains(Quirks::NO_SIMULT_VDD_AND_POWER) {
                self.regs.write(regs::POWER_CONTROL, PowerControl(pwr));
            }
            self.regs
                .write(regs::POWER_CONTROL, PowerControl(pwr | PowerControl::ON));
            if self.quirks2().contains(Quirks2::CARD_ON_NEEDS_BUS_ON) {
                self.bus_on = true;
            }
            if self.quirks().contains(Quirks::DELAY_AFTER_POWER) {
                wait::delay(hal, self.cfg.timeouts.delay_after_power).await;
            }
        }
        Ok(())
    }

    /// `sdhci_set_bus_width`.
    pub fn set_bus_width(&self, width: BusWidth) {
        let mut ctrl: HostControl = self.regs.read(regs::HOST_CONTROL);
        if width == BusWidth::W8 {
            ctrl = ctrl
                .without(HostControl::BITBUS_4)
                .with(HostControl::BITBUS_8, 1);
        } else {
            if self.info.can_8bit() {
                ctrl = ctrl.without(HostControl::BITBUS_8);
            }
            ctrl = ctrl.with(HostControl::BITBUS_4, u8::from(width == BusWidth::W4));
        }
        self.regs.write(regs::HOST_CONTROL, ctrl);
    }

    /// `sdhci_set_uhs_signaling` (Intel rows map HS to SDR25,
    /// `sdhci_intel_set_uhs_signaling`).
    pub fn set_uhs_signaling(&self, timing: Timing) {
        let mut timing = timing;
        if matches!(
            self.cfg.board.chip,
            Chip::IntelBytEmmc
                | Chip::IntelBytSd
                | Chip::IntelBytSdio
                | Chip::IntelGlkEmmc
                | Chip::NiBytSdio
        ) && matches!(timing, Timing::MmcHs | Timing::SdHs)
        {
            timing = Timing::UhsSdr25;
        }
        let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
        let c2 = c2.with(
            HostControl2::UHS_MODE,
            self.platform.uhs_mode(timing, self.actual_clock),
        );
        self.regs.write(regs::HOST_CONTROL2, c2);
    }

    /// `sdhci_enable_preset_value`: v3.00 only, only when the state changes.
    pub fn enable_preset_value(&mut self, enable: bool) {
        if self.info.version < regs::SPEC_300 || self.preset_enabled == enable {
            return;
        }
        let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
        self.regs.write(
            regs::HOST_CONTROL2,
            c2.with(HostControl2::PRESET_VAL_ENABLE, u16::from(enable)),
        );
        self.preset_enabled = enable;
    }

    /// `sdhci_preset_needed`.
    fn preset_needed(&self, timing: Timing) -> bool {
        !self.quirks2().contains(Quirks2::PRESET_VALUE_BROKEN) && timing.has_preset()
    }

    /// `sdhci_set_ios`: apply a full set of bus settings in Linux's order.
    /// Power off resets the controller (`sdhci_reinit`); power up on v3
    /// disables presets; the clock, power and bus width are programmed;
    /// then (unless only the clock was turned on) the high-speed bit, the
    /// driver strength, the UHS mode, the preset enable and the clock
    /// again. The caller owns `Ios` and changes one field at a time, as
    /// `mmc_set_clock`/`mmc_set_timing`/... do.
    #[allow(clippy::too_many_lines)]
    pub async fn set_ios<H: Sleep + Diag>(&mut self, hal: &H, ios: Ios) -> Result<()>
    where
        P: Platform<H>,
    {
        if ios.power_mode == PowerMode::Off {
            self.retune = crate::card::retune::Schedule::default();
        } else {
            self.check_medium()?;
        }
        let r = P::ios(self, hal, ios).await;
        self.gone_on(hal, r)
    }

    pub(crate) async fn standard_ios<H: Sleep + Diag>(&mut self, hal: &H, ios: Ios) -> Result<()>
    where
        P: Platform<H>,
    {
        let reinit_uhs = core::mem::take(&mut self.reinit_uhs);
        if self.is_dead() {
            return Err(Error::Gone);
        }
        let turning_on_clk = ios.clock != self.clock && ios.clock != 0 && self.clock == 0;

        // sdhci_set_ios_common
        if ios.power_mode == PowerMode::Off {
            self.regs.write(regs::SIGNAL_ENABLE, IntStatus(0));
            self.reinit(hal).await?;
        }
        if self.info.version >= regs::SPEC_300
            && ios.power_mode == PowerMode::Up
            && !self.quirks2().contains(Quirks2::PRESET_VALUE_BROKEN)
        {
            self.enable_preset_value(false);
        }

        if ios.clock == 0 || ios.clock != self.clock {
            self.set_clock(hal, ios.clock).await?;
            self.clock = ios.clock;
            if self.quirks().contains(Quirks::DATA_TIMEOUT_USES_SDCLK) && self.clock != 0 {
                let khz = if self.actual_clock != 0 {
                    self.actual_clock / 1000
                } else {
                    self.clock / 1000
                };
                self.info.timeout_clk_khz = khz;
                self.info.max_busy_timeout_ms =
                    clock::max_busy_timeout_ms(khz, self.cfg.max_timeout_count);
            }
        }

        self.set_power(hal, ios.power_mode, ios.vdd).await?;
        self.set_bus_width(ios.bus_width);
        self.ios = ios;

        // Special case to avoid multiple clock changes during voltage switching.
        if !reinit_uhs
            && turning_on_clk
            && self.timing == ios.timing
            && self.info.version >= regs::SPEC_300
            && !(!self.preset_enabled
                && (self.preset_needed(ios.timing) || self.drv_type != ios.drv_type))
        {
            return Ok(());
        }

        let mut ctrl: HostControl = self.regs.read(regs::HOST_CONTROL);
        if !self.quirks().contains(Quirks::NO_HISPD_BIT) {
            ctrl = ctrl.with(HostControl::HISPD, u8::from(ios.timing.high_speed()));
        }

        if self.info.version >= regs::SPEC_300 {
            // Reset SD Clock Enable before changing High Speed Enable to
            // avoid generating clock glitches.
            let clk: ClockControl = self.regs.read(regs::CLOCK_CONTROL);
            if clk.is_set(ClockControl::CARD_EN) {
                self.regs
                    .write(regs::CLOCK_CONTROL, clk.without(ClockControl::CARD_EN));
            }
            self.regs.write(regs::HOST_CONTROL, ctrl);

            if !self.preset_enabled {
                let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
                self.regs.write(
                    regs::HOST_CONTROL2,
                    c2.with(HostControl2::DRV_TYPE, ios.drv_type.hc2()),
                );
                self.drv_type = ios.drv_type;
            }

            self.set_uhs_signaling(ios.timing);
            self.timing = ios.timing;

            if self.preset_needed(ios.timing) {
                self.enable_preset_value(true);
                let preset = self.preset_value();
                let drv = DriverType::from_hc2(preset.get(Preset::DRV));
                self.ios.drv_type = drv;
                self.drv_type = drv;
            }

            // Re-enable SD Clock.
            let clk = self.clock;
            self.set_clock(hal, clk).await?;
        } else {
            self.regs.write(regs::HOST_CONTROL, ctrl);
            self.timing = ios.timing;
        }
        Ok(())
    }

    /// `sdhci_start_signal_voltage_switch` without regulators: v3.00 only;
    /// 3.3 V clears `VDD_180` and checks it 5 ms later, 1.8 V sets it and
    /// checks at once, 1.2 V needs a regulator the host does not have
    /// here (`Unsupported::SignalVoltage` unless the row advertises it).
    /// `Err(VoltageSwitchFailed)` is Linux's `-EAGAIN` ("regulator output
    /// did not become stable").
    pub async fn start_signal_voltage_switch<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        v: SignalVoltage,
    ) -> Result<()>
    where
        P: Platform<H>,
    {
        self.check_medium()?;
        let r = P::voltage(self, hal, v).await;
        self.gone_on(hal, r)
    }

    pub(crate) async fn standard_voltage<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        v: SignalVoltage,
    ) -> Result<()> {
        if self.info.version < regs::SPEC_300 {
            return Ok(());
        }
        let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
        if c2.is_all_ones() {
            return self.gone_on(hal, Err(Error::Gone));
        }
        match v {
            SignalVoltage::V330 => {
                if !self.info.signaling_330 {
                    return Err(Unsupported::SignalVoltage.into());
                }
                self.regs
                    .write(regs::HOST_CONTROL2, c2.without(HostControl2::VDD_180));
                wait::delay(hal, self.cfg.timeouts.signal_voltage_settle).await;
                let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
                if !c2.is_set(HostControl2::VDD_180) {
                    self.ios.signal_voltage = v;
                    return Ok(());
                }
                self.switch_failed(hal, c2)
            }
            SignalVoltage::V180 => {
                if !self.info.signaling_180 {
                    return Err(Unsupported::SignalVoltage.into());
                }
                self.regs
                    .write(regs::HOST_CONTROL2, c2.with(HostControl2::VDD_180, 1));
                let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
                if c2.is_set(HostControl2::VDD_180) {
                    self.ios.signal_voltage = v;
                    return Ok(());
                }
                self.switch_failed(hal, c2)
            }
            SignalVoltage::V120 => {
                if !self.info.signaling_120 {
                    return Err(Unsupported::SignalVoltage.into());
                }
                self.ios.signal_voltage = v;
                Ok(())
            }
        }
    }

    /// A voltage switch whose `HOST_CONTROL2` read-back is wrong failed,
    /// unless the read-back is all ones: then the controller is gone.
    fn switch_failed<H: Diag>(&mut self, hal: &H, c2: HostControl2) -> Result<()> {
        if c2.is_all_ones() {
            self.gone_on(hal, Err(Error::Gone))
        } else {
            Err(Error::Device(Fault::VoltageSwitchFailed))
        }
    }

    // -----------------------------------------------------------------------
    // Tuning
    // -----------------------------------------------------------------------

    /// `sdhci_start_tuning`: set `EXEC_TUNING` (and `TUNED_CLK` with
    /// `TUNING_WORK_AROUND`), enable only Buffer Read Ready.
    fn start_tuning(&self) {
        let mut c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
        c2 = c2.with(HostControl2::EXEC_TUNING, 1);
        if self.quirks2().contains(Quirks2::TUNING_WORK_AROUND) {
            c2 = c2.with(HostControl2::TUNED_CLK, 1);
        }
        self.regs.write(regs::HOST_CONTROL2, c2);
        self.regs.write(regs::INT_ENABLE, IntStatus(1 << 5));
        self.regs.write(regs::SIGNAL_ENABLE, IntStatus(1 << 5));
    }
    /// `sdhci_end_tuning`: restore `host->ier`.
    fn end_tuning(&self) {
        self.write_ier();
    }
    /// `sdhci_reset_tuning`: clear `TUNED_CLK` and `EXEC_TUNING`.
    pub fn reset_tuning(&self) {
        let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
        self.regs.write(
            regs::HOST_CONTROL2,
            c2.without(HostControl2::TUNED_CLK)
                .without(HostControl2::EXEC_TUNING),
        );
    }

    /// `sdhci_send_tuning`: one tuning command. Block size 64 (128 for
    /// CMD21 on an 8-bit bus), transfer mode `READ`, the command with
    /// Data Present, then wait for Buffer Read Ready (50 ms:
    /// `host->tuning_done`).
    async fn send_tuning<H: Sleep + Diag>(&mut self, hal: &H, op: u8) -> Result<()> {
        let b = self.cfg.sdma_boundary;
        let blksz = if op == opcode::SEND_TUNING_BLOCK_HS200 && self.ios.bus_width == BusWidth::W8 {
            128
        } else {
            64
        };
        self.regs
            .write(regs::BLOCK_SIZE, regs::BlockSize::make(b, blksz));
        self.regs.write(
            regs::TRANSFER_MODE,
            regs::TransferMode(0).with(regs::TransferMode::READ, 1),
        );
        let cmd = Command::new(op, 0, RespType::R1);
        self.wait_inhibit(hal, &cmd, false).await?;
        self.regs.write(regs::ARGUMENT, cmd.arg);
        self.regs.write(regs::COMMAND, cmd.sdhci_reg(true));
        let bound = self.cfg.timeouts.tuning_buffer_ready;
        let r = wait::until(hal, Wait::TuningBufferReady, bound, || {
            let st: IntStatus = self.regs.read(regs::INT_STATUS);
            if st.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            // sdhci_data_irq: tuning_done = 1 (the status is left for the
            // controller to clear with the next command).
            st.is_set(IntStatus::DATA_AVAIL).then_some(Ok(()))
        })
        .await;
        self.gone_on(hal, flatten(r))
    }

    /// `sdhci_abort_tuning`: reset the tuning bits, reset CMD/DAT, restore
    /// interrupts, and for CMD21 send CMD12 (`mmc_send_abort_tuning`,
    /// whose result Linux ignores).
    async fn abort_tuning<H: Hal>(&mut self, hal: &H, op: u8) -> Result<()>
    where
        P: Platform<H>,
    {
        self.reset_tuning();
        self.reset_for(hal, ResetReason::TuningAbort).await?;
        self.end_tuning();
        if op == opcode::SEND_TUNING_BLOCK_HS200 {
            let stop =
                Command::new(opcode::STOP_TRANSMISSION, 0, RespType::R1).with_busy_timeout(150);
            let r = self.request(hal, &crate::io::Request::simple(stop)).await;
            hw::ignore(hal, Wait::AbortTuning, r);
        }
        Ok(())
    }

    /// `__sdhci_execute_tuning`: send tuning commands until the controller
    /// clears `EXEC_TUNING`; success when `TUNED_CLK` is set. A missing
    /// Buffer Read Ready aborts (`Error::Timeout { TuningBufferReady }`:
    /// "Tuning timeout, falling back to fixed sampling clock"); exhausting
    /// `Retries::tuning_loop` or a clear `TUNED_CLK` is
    /// `Fault::TuningFailed` ("Tuning failed, falling back to fixed
    /// sampling clock").
    async fn execute_tuning_loop<H: Hal>(&mut self, hal: &H, op: u8) -> Result<()>
    where
        P: Platform<H>,
    {
        for _ in 0..self.cfg.retries.tuning_loop {
            if let Err(e) = self.send_tuning(hal, op).await {
                if matches!(e, Error::Timeout { .. }) {
                    self.abort_tuning(hal, op).await?;
                }
                return Err(e);
            }
            if op == opcode::SEND_TUNING_BLOCK && !self.cfg.timeouts.tuning_delay_cmd19.is_zero() {
                wait::delay(hal, self.cfg.timeouts.tuning_delay_cmd19).await;
            }
            let c2: HostControl2 = self.regs.read(regs::HOST_CONTROL2);
            if !c2.is_set(HostControl2::EXEC_TUNING) {
                if c2.is_set(HostControl2::TUNED_CLK) {
                    return Ok(());
                }
                break;
            }
        }
        self.reset_tuning();
        Err(Fault::TuningFailed.into())
    }

    /// Run the host's tuning protocol at the current timing. The scratch
    /// buffer receives one tuning block on hosts with software tuning.
    /// Returns the optional periodic re-tune interval in seconds.
    pub async fn tune_card<H: Hal, S: DmaBuffer>(
        &mut self,
        hal: &H,
        card: &crate::card::Card,
        scratch: &mut S,
    ) -> Result<Option<u32>>
    where
        P: Platform<H>,
    {
        self.request_retune();
        let r = P::tune(self, hal, card, scratch).await;
        let period = self.gone_on(hal, r)?;
        self.retune.restart(hal.now(), period);
        Ok(period)
    }
    pub(crate) async fn standard_tuning<H: Hal>(&mut self, hal: &H, op: u8) -> Result<Option<u32>>
    where
        P: Platform<H>,
    {
        let hs400_tuning = core::mem::take(&mut self.hs400_tuning);
        let mut tuning_count = 0;
        if self.info.tuning_mode == regs::TUNING_MODE_1 {
            tuning_count = self.info.tuning_count;
        }
        match self.timing {
            Timing::MmcHs400 => return Err(Invalid::Clock(0).into()),
            Timing::MmcHs200 => {
                if hs400_tuning {
                    tuning_count = 0;
                }
            }
            Timing::UhsSdr104 | Timing::UhsDdr50 => {}
            Timing::UhsSdr50 if self.info.sdr50_needs_tuning => {}
            _ => return Ok(None),
        }
        self.start_tuning();
        let r = self.execute_tuning_loop(hal, op).await;
        self.end_tuning();
        r.map(|()| Some(tuning_count))
    }

    /// `sdhci_prepare_hs400_tuning`: the next tuning is for HS400.
    pub fn prepare_hs400_tuning(&mut self) {
        self.hs400_tuning = true;
    }

    /// `sdhci_send_command_retry`'s wait: the inhibit bits `cmd` needs
    /// clear (`CMD_INHIBIT`, plus `DATA_INHIBIT` for data-line commands
    /// other than a stop), bounded by `Timeouts::inhibit`. Reports
    /// `NoCard` when the card leaves meanwhile, and Linux's `-EIO`
    /// (`CmdError::Inhibited`: "Controller never released inhibit bit(s)")
    /// when the bound passes.
    pub(crate) async fn wait_inhibit<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        cmd: &Command,
        has_data: bool,
    ) -> Result<()> {
        let mut mask = PresentState(0).with(PresentState::CMD_INHIBIT, 1).0;
        if cmd.uses_data_line(has_data) && cmd.opcode != opcode::STOP_TRANSMISSION {
            mask |= PresentState(0).with(PresentState::DATA_INHIBIT, 1).0;
        }
        let r = wait::until(hal, Wait::Inhibit, self.cfg.timeouts.inhibit, || {
            let ps: PresentState = self.regs.read(regs::PRESENT_STATE);
            if ps.is_all_ones() {
                Some(Err(Error::Gone))
            } else if ps.0 & mask == 0 {
                Some(Ok(()))
            } else if !self.card_present() {
                Some(Err(Fault::NoCard.into()))
            } else {
                None
            }
        })
        .await;
        let r = match r {
            Ok(r) => r,
            Err(_) => Err(CmdError::Inhibited.into()),
        };
        self.gone_on(hal, r)
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// `sdhci_execute_tuning(mmc, opcode)`: tune for the current timing.
    /// Needed for SDR104, DDR50, HS200, and SDR50 with `USE_SDR50_TUNING`;
    /// other timings return `Ok(None)` at once; HS400 is `Invalid` ("HS400
    /// tuning is done in HS200 mode"). Returns the re-tuning period in
    /// seconds tracked by [`Self::retune_deadline`] (`mmc->retune_period`, tuning mode
    /// 1 only, disabled for HS400 tuning).
    pub async fn execute_tuning<H: Hal>(&mut self, hal: &H, op: u8) -> Result<Option<u32>> {
        self.request_retune();
        let r = self.standard_tuning(hal, op).await;
        let period = self.gone_on(hal, r)?;
        self.retune.restart(hal.now(), period);
        Ok(period)
    }
}
