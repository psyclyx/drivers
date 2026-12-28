//! Qualcomm SDCC v5, the integrated register layout of Linux
//! `drivers/mmc/host/sdhci-msm.c`. The host handles VDD and I/O requests,
//! DLL, CDR and timing. The caller provides physical resources, the wired
//! speed limits and external card detection. No PCI probe is involved.
//!
//! Attach with [`Controller::new_msm`] while the register interface and
//! core clocks are available. For a removable socket call
//! [`Controller::set_card_status`] with a debounced sample. Then call
//! [`Controller::add_host`] and the usual [`crate::card`] functions.

mod clock;
mod dll;
mod power;
pub mod regs;
mod scale;
pub mod supplies;
pub use clock::{bandwidth, byte_rate};
pub use scale::{LowSpeed, Rate};

use core::future::{Future, ready};
use core::time::Duration;
use hw::pci::PciKey;
use hw::time::{ms, s, us};
use hw::{Bound, DmaBuffer, Fence, Hal, Mmio, PciId, Reg, wait};

use crate::card::Card;
use crate::platform::{Host, Platform, Sealed};
use crate::regs::{self as hc, HostControl2, SoftwareReset};
use crate::{
    Board, Controller, Error, HostCaps, Invalid, Ios, PowerMode, Quirks, Quirks2, Result,
    SignalVoltage, Timing, Unsupported,
};

pub use dll::{DllConfig, band, choose_phase, feedback_count};
pub use power::{PowerIrq, PowerIrqHandle};

/// Signalling rails. The card supply is selected independently through OCR.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pads {
    /// Supports the SD CMD11 transition from high to low.
    Switchable,
    /// Always low (1.8 V).
    Fixed180,
    /// Always high (3 V or 3.3 V).
    Fixed330,
}

/// Operations for the platform's clock, power and reset provider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Set the source clock to at most this many Hz. Return its actual rate.
    Rate(u32),
    /// Request a peak transfer rate in bytes per second, zero to release.
    /// Use [`bandwidth`] to resolve a pair of interconnect votes.
    Bandwidth(u32),
    /// Apply rails and pins as one transaction. `vdd` is the OCR bit index,
    /// `None` powers off. Complete all settling before returning success.
    Power {
        /// Card supply, independent of the signalling level.
        vdd: Option<u8>,
        /// VQMMC and pad signalling.
        signal: SignalVoltage,
    },
    /// Assert (`true`) or release the core reset line.
    CoreReset(bool),
    /// Assert (`true`) or release the eMMC reset line.
    CardReset(bool),
    /// Restore the caller's protected keyslots or release them on stop.
    /// Key material never passes through the storage driver.
    Ice(Option<qcom_ice::Profile>),
}

/// Supply a bounded operation per resource request. `Rate` returns the
/// achieved rate in Hz. Other requests return `Ok(0)`. Leave the previous
/// setting intact on error, or forward [crate::Fault::Supply] when power
/// votes need compensation. A synchronous callback can implement this directly.
pub trait Resources {
    /// Complete one transaction before the driver acknowledges hardware.
    fn apply(&mut self, action: Action) -> impl Future<Output = Result<u32>>;

    /// Report a partially applied [Action::Rate] or [Action::Bandwidth]
    /// on error. Dropping [Self::apply] always requires recovery.
    fn needs_clock_recovery(&self, _action: Action) -> bool {
        false
    }

    /// Reconcile one interrupted source-rate or bandwidth request. Undo
    /// uncommitted votes and restore provider access before returning.
    /// An error or cancellation retains the request for the next attempt.
    /// The default assumes a cancellation-safe provider.
    fn recover_clock(&mut self, _action: Action) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }

    /// Restore the last committed rails and pins after an interrupted
    /// power operation, including [crate::Fault::Supply]. The default
    /// assumes no changes survive a failed or cancelled future. Implement
    /// this for asynchronous votes. Drain the transport, restore any
    /// uncertain provider and invoke [supplies::Supplies::rollback].
    /// Return an error to leave the handshake pending for a later retry.
    fn recover_power(&mut self) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
}

impl<F: FnMut(Action) -> Result<u32>> Resources for F {
    fn apply(&mut self, action: Action) -> impl Future<Output = Result<u32>> {
        ready(self(action))
    }
}

/// Vendor timeouts and minimum hold times, separate from SDHCI timings.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Power interrupt delivery.
    pub power: Bound,
    /// Crossing the power W1C clock domain.
    pub clear: Bound,
    /// DLL lock and clock-out transitions.
    pub dll: Bound,
    /// HS400 DDR lock.
    pub ddr: Bound,
    /// DLL feedback clock settling.
    pub feedback: Duration,
    /// DLL reset hold.
    pub asserted: Duration,
    /// DLL recovery before enabling output.
    pub release: Duration,
    /// FIFO write-clock pulse.
    pub fifo: Duration,
    /// Core reset assertion and release.
    pub reset: Duration,
    /// Card reset pulse.
    pub card_reset: Duration,
    /// Card initialisation delay after reset.
    pub card_release: Duration,
    /// Software watchdog for a long low-frequency data timeout.
    pub slow_data: Duration,
}

impl Timeouts {
    /// linux: `sdhci_msm_check_power_status`, `sdhci_msm_clear_pwrctl_status`,
    /// `msm_init_cm_dll`, `sdhci_msm_cm_dll_sdc4_calibration`,
    /// `sdhci_msm_hw_reset`, `mmc_hw_reset_for_init`, `sdhci_msm_set_timeout`.
    pub const LINUX: Self = Self {
        power: Bound::new(s(5), us(10)),
        clear: Bound::new(us(100), us(10)),
        dll: Bound::new(us(50), us(1)),
        ddr: Bound::new(ms(1), us(10)),
        feedback: us(5),
        asserted: us(55),
        release: us(45),
        fifo: us(2),
        reset: us(200),
        card_reset: us(1),
        card_release: ms(1),
        slow_data: s(22),
    };
}

/// Electrical limits and policy supplied by the slot owner. Capabilities
/// such as 8-bit wiring, UHS, HS200, HS400, strobe and CQE must be explicit.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Ceiling at the card, in Hz. The input can run at twice this rate.
    pub max_hz: u32,
    /// Available VQMMC rails.
    pub pads: Pads,
    /// Wired bus widths, advanced modes, slot and card restrictions.
    pub caps: HostCaps,
    /// Card-supply OCR mask if more restrictive than CAPABILITIES.
    pub ocr_mask: Option<u32>,
    /// Optional supply current limit for SD cards, in mA.
    pub sd_current_ma: Option<u16>,
    /// Preferred SD output driver, subject to the card's support.
    pub sd_driver: crate::DriverType,
    /// Constrain both ADMA and CQHCI to 32-bit addresses.
    pub dma32: bool,
    /// DLL process trim. Defaults to the Linux POR programming.
    pub dll: DllConfig,
    /// Sample with a feedback clock routed through the board's level
    /// shifter. linux: `qcom,external-fb-clk`.
    pub external_feedback: bool,
    /// Power and DLL timing.
    pub timeouts: Timeouts,
    /// Standard host and card timing.
    pub host_timeouts: crate::Timeouts,
    /// SDHCI command and interrupt limits.
    pub retries: crate::Retries,
    /// A full software tuning sweep reads sixteen blocks.
    pub sweeps: u8,
}

impl Config {
    /// Integrated SDCC layout and host defaults. Linux `sdhci_msm_pdata`
    /// and `sdhci_msm_execute_tuning`.
    #[must_use]
    pub const fn v5(max_hz: u32, pads: Pads, caps: HostCaps) -> Self {
        Self {
            max_hz,
            pads,
            caps,
            ocr_mask: None,
            sd_current_ma: None,
            sd_driver: crate::DriverType::B,
            dma32: false,
            dll: DllConfig::POR,
            external_feedback: false,
            timeouts: Timeouts::LINUX,
            host_timeouts: crate::Timeouts::LINUX,
            retries: crate::Retries::LINUX,
            sweeps: 10,
        }
    }

    /// SD slot of the OnePlus 15, `sdhci@8804000`: four data lines, a
    /// switchable I/O rail behind a level shifter with an external
    /// feedback clock, and 202 MHz as the highest operating point.
    #[must_use]
    pub const fn sm8850_sd() -> Self {
        let caps = HostCaps::BIT_DATA_4.with(HostCaps::UHS);
        Self {
            dll: DllConfig::SM8850_SD,
            external_feedback: true,
            ..Self::v5(202_000_000, Pads::Switchable, caps)
        }
    }

    fn host(&self, caps0: u32, caps1: u32) -> Result<crate::Config> {
        if !(crate::card::ops::F_INIT..=208_000_000).contains(&self.max_hz) {
            return Err(Invalid::Clock(self.max_hz).into());
        }
        let mut hc = self.caps.without(HostCaps::HSX00_1_2V | HostCaps::DDR_1_2V);
        let mut q = Quirks::BROKEN_CARD_DETECTION
            | Quirks::SINGLE_POWER_WRITE
            | Quirks::CAP_CLOCK_BASE_BROKEN
            | Quirks::NO_ENDATTR_IN_NOPDESC
            | Quirks::MULTIBLOCK_READ_ACMD12
            | Quirks::DATA_TIMEOUT_USES_SDCLK;
        let mut q2 = Quirks2::PRESET_VALUE_BROKEN;
        if !hc.intersects(HostCaps::BIT_DATA_4 | HostCaps::BIT_DATA_8) {
            q |= Quirks::FORCE_1_BIT_DATA;
            hc = hc.without(HostCaps::DDR | HostCaps::HS200 | HostCaps::UHS);
        }
        if !hc.contains(HostCaps::BIT_DATA_8) {
            hc = hc.without(HostCaps::HS400 | HostCaps::HS400_ES);
        }
        if self.pads != Pads::Switchable {
            hc = hc.without(HostCaps::UHS);
        }
        if self.pads == Pads::Fixed330 {
            q2 |= Quirks2::NO_1_8_V;
            hc = hc.without(HostCaps::HSX00_1_8V | HostCaps::HS400_ES | HostCaps::DDR_1_8V);
        }
        if self.dma32 {
            q2 |= Quirks2::BROKEN_64_BIT_DMA;
        }
        let board = Board {
            quirks: q,
            quirks2: q2,
            caps: hc | HostCaps::WAIT_WHILE_BUSY | HostCaps::NEED_RSP_BUSY,
            caps_override: Some((caps0, caps1)),
            ..Board::GENERIC
        };
        // The common decoder consults a PCI revision only for JMicron chips.
        let mut host = crate::Config::for_board(PciKey::new(PciId::new(0, 0)), board);
        host.ocr_mask = self.ocr_mask;
        host.base_clock_hz = Some(self.max_hz);
        host.timeouts = self.host_timeouts;
        host.retries = self.retries;
        Ok(host)
    }
}

/// One integrated SDCC controller. No shared state between slots.
pub struct Msm<R> {
    pub(crate) resources: R,
    revision: u32,
    pads: Pads,
    timeouts: Timeouts,
    dll: DllConfig,
    external_feedback: bool,
    sweeps: u8,
    sd_current_ma: Option<u16>,
    sd_driver: crate::DriverType,
    present: bool,
    read_only: bool,
    requested_vdd: Option<u8>,
    signal: SignalVoltage,
    powered: bool,
    pending: Option<power::Pending>,
    bus_failed: bool,
    phase: Option<u8>,
    use_cdr: bool,
    calibrated: bool,
    core_hz: u32,
    clock: clock::State,
}

impl<R> Msm<R> {
    /// Raw CORE_MCI_VERSION.
    #[must_use]
    pub const fn revision(&self) -> u32 {
        self.revision
    }
    /// The selected delay tap before Gray coding.
    #[must_use]
    pub const fn phase(&self) -> Option<u8> {
        self.phase
    }
    /// Actual source clock in Hz, including the DDR multiplier.
    #[must_use]
    pub const fn core_hz(&self) -> u32 {
        self.core_hz
    }
    /// Commands are safe from a clocking perspective. This also checks
    /// DLL and FIFO restoration after a retained suspend.
    #[must_use]
    pub const fn clock_ready(&self) -> bool {
        matches!(self.clock, clock::State::Ready)
    }

    /// A rate or bandwidth vote, or the HS400 FIFO pulse, was interrupted.
    /// Use [Controller::recover_clock] before reset or power removal.
    #[must_use]
    pub const fn clock_pending(&self) -> bool {
        matches!(self.clock, clock::State::Vote(_) | clock::State::Fifo(_))
    }

    /// Whether the high-speed DDR calibration has completed.
    #[must_use]
    pub const fn calibrated(&self) -> bool {
        self.calibrated
    }
    /// Last acknowledged bus supply state.
    #[must_use]
    pub const fn powered(&self) -> bool {
        self.powered
    }
    /// A power operation was interrupted. Finish with
    /// [Controller::retry_power] before issuing commands or resetting.
    #[must_use]
    pub const fn power_pending(&self) -> bool {
        self.pending.is_some()
    }
    /// A rejected bus request or a bus or signalling timeout can leave
    /// POWER_CONTROL or HOST_CONTROL2 out of sync with the rails.
    /// Run [Controller::reset_core] and identify anew.
    #[must_use]
    pub const fn needs_power_reset(&self) -> bool {
        self.bus_failed
    }
    /// Resource provider.
    pub const fn resources(&self) -> &R {
        &self.resources
    }
    /// Recover the caller's provider after shutdown.
    pub fn into_resources(self) -> R {
        self.resources
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach the integrated MCI layout using CM_DLL with the revised
    /// DDR_CONFIG offset. The register interface and core clock must be live.
    /// Reads capabilities and version, leaving all writes to `add_host`.
    pub fn new_msm<R: Resources>(
        regs: M,
        adma: Option<D>,
        resources: R,
        cfg: Config,
    ) -> Result<Controller<M, D, Msm<R>>> {
        let revision = read(&regs, regs::MCI_VERSION)?;
        if revision >> 28 != 1 || (revision & 0xff) < 0x49 {
            return Err(Unsupported::CoreVersion(revision).into());
        }
        let caps = regs.read(hc::CAPABILITIES);
        let caps1 = regs.read(hc::CAPABILITIES_1);
        if caps.is_all_ones() || caps1.is_all_ones() {
            return Err(Error::Gone);
        }
        // sdhci_msm_probe corrects these two missing hardware capabilities.
        let caps0 = caps.0 | 1 << 25 | 1 << 18;
        let host = cfg.host(caps0, caps1.0)?;
        let platform = Msm {
            resources,
            revision,
            pads: cfg.pads,
            timeouts: cfg.timeouts,
            dll: cfg.dll,
            external_feedback: cfg.external_feedback,
            sweeps: cfg.sweeps.max(1),
            sd_current_ma: cfg.sd_current_ma,
            sd_driver: cfg.sd_driver,
            present: cfg.caps.contains(HostCaps::NONREMOVABLE),
            read_only: false,
            requested_vdd: None,
            signal: SignalVoltage::V180,
            powered: false,
            pending: None,
            bus_failed: false,
            phase: None,
            use_cdr: false,
            calibrated: false,
            core_hz: 0,
            clock: clock::State::Stopped,
        };
        let mut c = Controller::attach(regs, adma, &host, platform)?;
        if c.info.version < hc::SPEC_300 {
            return Err(Unsupported::Version(c.info.version).into());
        }
        // CAPABILITIES_1 alone cannot authorize a voltage or speed at the pins.
        let limits =
            HostCaps::UHS | HostCaps::HS200 | HostCaps::HS400 | HostCaps::HS400_ES | HostCaps::DDR;
        c.info.host_caps = c.info.host_caps.without(limits.without(host.board.caps));
        c.info.signaling_330 = cfg.pads != Pads::Fixed180;
        c.info.signaling_180 = cfg.pads != Pads::Fixed330;
        c.info.f_min = crate::card::ops::F_INIT;
        c.info.f_max = cfg.max_hz;
        Ok(c)
    }
}

impl<R> Sealed for Msm<R> {}
impl<R> Host for Msm<R> {
    fn check_power(&self, reset: bool) -> Result<()> {
        if self.power_pending() {
            Err(Invalid::PowerPending.into())
        } else if self.clock_pending() {
            Err(Invalid::ClockPending.into())
        } else if !reset && self.needs_power_reset() {
            Err(Invalid::PowerReset.into())
        } else {
            Ok(())
        }
    }
    fn check_clock(&self) -> Result<()> {
        if !self.present {
            Err(crate::Fault::NoCard.into())
        } else if !self.powered {
            Err(Invalid::CardPower.into())
        } else if !self.clock_ready() {
            Err(Invalid::ClockInactive.into())
        } else {
            Ok(())
        }
    }
    fn present(&self) -> Option<bool> {
        Some(self.present)
    }
    fn read_only(&self) -> Option<bool> {
        Some(self.read_only)
    }
    fn sd_current(&self, reported: u32) -> u32 {
        self.sd_current_ma.map_or(reported, u32::from)
    }
    fn sd_driver(&self) -> crate::DriverType {
        self.sd_driver
    }
    fn fast_modes(&self) -> bool {
        true
    }
    fn before_command<M: Mmio>(&self, regs: &M, op: u8, read: bool) {
        if self.use_cdr {
            dll::cdr(regs, read && !crate::wire::cmd::opcode::is_tuning(op));
        }
    }
    fn data_timeout(&self, hz: u32, count: u8) -> Duration {
        // sdhci_msm_set_timeout counts from bit 15 in the slow clock domain.
        if hz > 400_000
            && hz <= 50_000_000
            && 1_u64 << (u32::from(count.min(15)) + 15) > u64::from(hz) * 10
        {
            self.timeouts.slow_data
        } else {
            Duration::ZERO
        }
    }
    fn uhs_mode(&self, t: Timing, hz: u32) -> u16 {
        match t {
            Timing::MmcHs200 | Timing::MmcHs400 | Timing::UhsSdr104
                if hz <= clock::DLL_THRESHOLD =>
            {
                HostControl2::UHS_SDR12
            }
            Timing::MmcHs400 => HostControl2::UHS_SDR104,
            _ => t.uhs_mode().unwrap_or(0),
        }
    }
}

impl<R: Resources, H: Hal> Platform<H> for Msm<R> {
    async fn prepare<M: Mmio, D: DmaBuffer>(c: &mut Controller<M, D, Self>, h: &H) -> Result<()> {
        c.platform.check_power(false)?;
        power::prepare(c, h).await
    }
    async fn reset_card<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
    ) -> Result<()> {
        c.reset_card(h).await
    }
    async fn resetting<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
        mask: u8,
    ) -> Result<()> {
        if mask & SoftwareReset::RESET_ALL != 0 {
            c.platform.clock = clock::State::Stopped;
            power::reset_all(c, h).await?;
        }
        Ok(())
    }
    async fn remove<M: Mmio, D: DmaBuffer>(c: &mut Controller<M, D, Self>, h: &H) -> Result<()> {
        if !c.is_dead() {
            c.regs.write(regs::PWRCTL_MASK, 0);
            h.fence(Fence::Full);
        }
        // A vanished host may still have a pending transport request.
        c.recover_clock(h).await?;
        power::release(&mut c.platform).await?;
        c.platform.vote_clock(Action::Bandwidth(0)).await?;
        Ok(())
    }
    async fn clock<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
        hz: u32,
    ) -> Result<()> {
        c.recover_clock(h).await?;
        c.platform.check_power(false)?;
        clock::program(c, h, hz).await
    }
    async fn restore_clock<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
    ) -> Result<()> {
        c.resume_bus(h).await
    }

    async fn power<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
        mode: PowerMode,
        vdd_bit: u8,
    ) -> Result<()> {
        c.platform.check_power(false)?;
        power::set(c, h, mode, vdd_bit).await
    }
    async fn ios<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
        ios: Ios,
    ) -> Result<()> {
        c.recover_clock(h).await?;
        c.platform.check_power(false)?;
        clock::ios(c, h, ios).await
    }
    async fn voltage<M: Mmio, D: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
        v: SignalVoltage,
    ) -> Result<()> {
        c.platform.check_power(false)?;
        power::voltage(c, h, v).await
    }
    async fn tune<M: Mmio, D: DmaBuffer, S: DmaBuffer>(
        c: &mut Controller<M, D, Self>,
        h: &H,
        card: &Card,
        scratch: &mut S,
    ) -> Result<Option<u32>> {
        c.platform.check_power(false)?;
        c.platform.check_clock()?;
        dll::tune(c, h, card, scratch).await
    }
}

impl<M: Mmio, D: DmaBuffer, R: Resources> Controller<M, D, Msm<R>> {
    /// Feed a debounced external card-detect and write-protect sample.
    /// Changes latch a card event. Fixed slots ignore the presence input.
    /// An ejection also fails any current request, even if reinsertion
    /// precedes [Self::poll]. Drain the completion and any power request,
    /// power down the slot and identify the new card before reuse.
    pub fn set_card_status(&mut self, present: bool, read_only: bool) {
        let new = present || !self.info.removable();
        if !new && self.platform.present {
            self.removed();
            // Include BUS_ON between POWER_CONTROL and its first vote.
            self.ejected |= self.platform.power_pending();
        }
        self.card_event |= new != self.platform.present;
        self.platform.present = new;
        self.platform.read_only =
            read_only && !self.info.host_caps.contains(HostCaps::NO_WRITE_PROTECT);
    }

    /// Gate SDCLK and drop bandwidth while retaining registers and VDD.
    /// Only after success may the caller gate the input clocks. Commands
    /// are blocked from SDCLK shutdown through successful restoration.
    /// Retain clock access and DMA ownership across cancellation or failure.
    pub async fn gate_bus<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.set_clock(h, 0).await
    }

    /// After restoring the input clocks, restore the card clock, phase
    /// or DDR calibration, and the HS400 FIFO write clock.
    /// A retry reconciles an interrupted vote or finishes the previous
    /// FIFO pulse before allowing commands.
    pub async fn resume_bus<H: Hal>(&mut self, h: &H) -> Result<()> {
        if self.is_dead() {
            return Err(Error::Gone);
        }
        self.check_medium()?;
        if matches!(self.platform.clock, clock::State::Fifo(_)) {
            return self.recover_clock(h).await;
        }
        self.set_clock(h, self.ios.clock).await?;
        if self.platform.calibrated {
            let r = self.toggle_fifo(h).await;
            self.gone_on(h, r)?;
        }
        Ok(())
    }

    /// Assert the optional card reset line before identification. Discard any
    /// old card state and restart identification after this call.
    pub async fn reset_card<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.platform.check_power(false)?;
        if !self.info.host_caps.contains(HostCaps::HW_RESET) {
            return Err(Unsupported::CardReset.into());
        }
        if self.in_flight() {
            return Err(Invalid::Busy.into());
        }
        self.retune = crate::card::retune::Schedule::default();
        let p = &mut self.platform;
        p.resources.apply(Action::CardReset(true)).await?;
        wait::delay(h, p.timeouts.card_reset).await;
        p.resources.apply(Action::CardReset(false)).await?;
        wait::delay(h, p.timeouts.card_release).await;
        p.phase = None;
        p.calibrated = false;
        p.use_cdr = false;
        Ok(())
    }

    /// Power down and reset the core with the `sdhci_msm_hw_reset` delays.
    /// Reinitialises the host for a fresh card attach.
    pub async fn reset_core<H: Hal>(&mut self, h: &H) -> Result<()> {
        if self.in_flight() {
            return Err(Invalid::Busy.into());
        }
        self.remove_host(h).await?;
        if self.is_dead() {
            return Err(Error::Gone);
        }
        let p = &mut self.platform;
        p.resources.apply(Action::CoreReset(true)).await?;
        wait::delay(h, p.timeouts.reset).await;
        p.resources.apply(Action::CoreReset(false)).await?;
        wait::delay(h, p.timeouts.reset).await;
        self.add_host(h).await
    }
}

fn read<M: Mmio>(m: &M, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}

fn update<M: Mmio>(m: &M, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    let old = read(m, reg)?;
    m.write(reg, (old & !mask) | (value & mask));
    Ok(())
}
