//! `sdhci_msm_set_clock`, `msm_get_clock_mult_for_bus_mode`,
//! `msm_hc_select_hs400` and `sdhci_msm_set_uhs_signaling`.

use super::regs as r;
use super::{Action, Msm, Resources, dll, power, update};
use crate::regs::{self as hc, ClockControl, HostControl, HostControl2, IntStatus};
use crate::{BusWidth, Controller, Error, HostCaps, Invalid, Ios, PowerMode, Result, Timing};
use hw::{DmaBuffer, Fence, Hal, Mmio, wait::Delay};

// A frequency alone does not authorize DMA. DLL restoration and the
// HS400 FIFO pulse both occur after SDCLK has been turned back on.
pub(super) enum State {
    Stopped,
    Vote(Action),
    Fifo(Delay),
    Ready,
}

impl<R: Resources> Msm<R> {
    pub(super) async fn vote_clock(&mut self, op: Action) -> Result<u32> {
        if self.clock_pending() {
            return Err(Invalid::ClockPending.into());
        }
        self.clock = State::Vote(op);
        let result = self.resources.apply(op).await;
        if result.is_ok() || !self.resources.needs_clock_recovery(op) {
            self.clock = State::Stopped;
        }
        result
    }
}

impl<M: Mmio, D: DmaBuffer, R: Resources> Controller<M, D, Msm<R>> {
    /// Finish a pending FIFO pulse or reconcile an interrupted clock
    /// provider. A failed or cancelled repair remains pending. After
    /// repairing a provider, retry the intended clock operation. No
    /// commands can run until it succeeds. This method can drain
    /// external provider traffic even after the controller disappears.
    pub async fn recover_clock<H: Hal>(&mut self, h: &H) -> Result<()> {
        let dead = self.is_dead();
        let p = &mut self.platform;
        match &mut p.clock {
            State::Ready | State::Stopped => return Ok(()),
            State::Vote(op) => p.resources.recover_clock(*op).await?,
            State::Fifo(delay) if !dead => {
                delay.finish(h).await;
                let r = update(&self.regs, r::DLL_CONFIG_3, r::RCLK_TOGGLE, 0);
                self.gone_on(h, r)?;
                h.fence(Fence::Full);
                self.platform.clock = State::Ready;
                return Ok(());
            }
            State::Fifo(_) => {}
        }
        p.clock = State::Stopped;
        Ok(())
    }

    // linux: sdhci_msm_toggle_fifo_write_clk after the clock source
    // is restored. A retry must complete the original minimum pulse.
    pub(super) async fn toggle_fifo<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.platform.clock = State::Stopped;
        update(&self.regs, r::DLL_CONFIG_3, r::RCLK_TOGGLE, r::RCLK_TOGGLE)?;
        h.fence(Fence::Full);
        let mut delay = Delay::new();
        delay.arm(h.now(), self.platform.timeouts.fifo);
        self.platform.clock = State::Fifo(delay);
        self.recover_clock(h).await
    }
}

pub(super) const DLL_THRESHOLD: u32 = 100_000_000;

/// Peak bytes per second for the achieved source clock, including any
/// double-rate multiplier. Linux `sdhci_get_bw_required` in sdhci-msm.c.
#[must_use]
pub fn byte_rate(core_hz: u32, width: BusWidth) -> u32 {
    core_hz / (8 / u32::from(width.lines()))
}

/// Resolve [`Action::Bandwidth`] into host-to-memory and CPU-to-host
/// requests in that order. Select the lowest sufficient threshold in
/// bytes per second, saturating to the highest row. Zero releases both
/// paths. Submit both requests through [`interconnect::Path`].
/// linux: `sdhci_msm_bus_get_vote_for_bw`, `sdhci_msm_bus_set_vote`.
#[must_use]
pub fn bandwidth(
    table: interconnect::Table<'_, u32, 2>,
    bytes_per_sec: u32,
) -> [interconnect::Bandwidth; 2] {
    if bytes_per_sec == 0 {
        [interconnect::Bandwidth::ZERO; 2]
    } else {
        table.ceiling(bytes_per_sec)
    }
}

fn select<M: Mmio, D: DmaBuffer, R: Resources>(
    c: &Controller<M, D, Msm<R>>,
    hs400: bool,
) -> Result<()> {
    let mclk = if hs400 { 3 } else { 2 };
    let mode = if hs400 && (c.platform.phase.is_some() || c.ios.enhanced_strobe) {
        r::SELECT_IN_EN | 6 << 19
    } else if c.timing == Timing::UhsSdr50 && c.info.sdr50_needs_tuning {
        r::SELECT_IN_EN | 4 << 19
    } else {
        0
    };
    if !hs400 {
        update(&c.regs, r::VENDOR_SPEC3, r::PWRSAVE_DLL, 0)?;
    }
    update(
        &c.regs,
        r::VENDOR_SPEC,
        r::MCLK_SEL | r::SELECT_IN | r::SELECT_IN_EN,
        mclk << 8 | mode,
    )
}

pub(super) async fn program<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    hz: u32,
) -> Result<()> {
    if c.in_flight() {
        return Err(Invalid::Busy.into());
    }
    if hz > c.info.f_max {
        return Err(Invalid::Clock(hz).into());
    }
    if c.is_dead() {
        return Err(Error::Gone);
    }
    c.platform.clock = State::Stopped;
    c.regs.write(hc::CLOCK_CONTROL, ClockControl(0));
    h.fence(Fence::Full);
    c.actual_clock = 0;
    c.clock = 0;
    c.platform.core_hz = 0;
    c.platform.calibrated = false;
    c.platform.use_cdr = false;
    if hz == 0 {
        c.platform.vote_clock(Action::Bandwidth(0)).await?;
        return Ok(());
    }
    let hs400 = c.timing == Timing::MmcHs400 || c.hs400_tuning;
    let mult = if hs400 || matches!(c.timing, Timing::MmcDdr52 | Timing::UhsDdr50) {
        2
    } else {
        1
    };
    let requested = hz.checked_mul(mult).ok_or(Invalid::Clock(hz))?;
    select(c, hs400)?;
    h.fence(Fence::Full);
    let rate = c.platform.vote_clock(Action::Rate(requested)).await?;
    let actual = rate / mult;
    if actual == 0 || rate > requested {
        return Err(Invalid::Clock(rate).into());
    }
    let bytes_per_sec = byte_rate(rate, c.ios.bus_width);
    c.platform
        .vote_clock(Action::Bandwidth(bytes_per_sec))
        .await?;
    c.platform.core_hz = rate;
    c.actual_clock = actual;
    c.info.timeout_clk_khz = (actual / 1000).max(1);
    c.info.max_busy_timeout_ms =
        crate::clock::max_busy_timeout_ms(c.info.timeout_clk_khz, c.cfg.max_timeout_count);

    if actual <= DLL_THRESHOLD {
        update(&c.regs, r::DLL_CONFIG, r::DLL_RST, r::DLL_RST)?;
        update(&c.regs, r::DLL_CONFIG, r::DLL_PDN, r::DLL_PDN)?;
    }
    c.set_uhs_signaling(c.timing);
    h.fence(Fence::Full);
    c.enable_clk(h, ClockControl(0)).await?;
    if c.timing == Timing::MmcHs400 && actual > DLL_THRESHOLD {
        dll::calibrate(c, h).await?;
    } else if dll::needs_tuning(c)
        && let Some(phase) = c.platform.phase
    {
        dll::restore(c, h, phase).await?;
    }
    c.clock = hz;
    c.platform.clock = State::Ready;
    Ok(())
}

pub(super) async fn ios<M: Mmio, D: DmaBuffer, R: Resources, H: Hal>(
    c: &mut Controller<M, D, Msm<R>>,
    h: &H,
    mut ios: Ios,
) -> Result<()> {
    if c.is_dead() {
        return Err(Error::Gone);
    }
    if c.in_flight() {
        return Err(Invalid::Busy.into());
    }
    if ios.power_mode == PowerMode::Off {
        c.regs.write(hc::SIGNAL_ENABLE, IntStatus(0));
        program(c, h, 0).await?;
        power::set(c, h, PowerMode::Off, 0).await?;
        return c.reinit(h).await;
    }
    if (ios.bus_width == BusWidth::W8 && !c.info.can_8bit())
        || (ios.bus_width == BusWidth::W4 && !c.info.can_4bit())
    {
        return Err(Invalid::BusWidth.into());
    }
    if ios.clock > c.info.f_max {
        return Err(Invalid::Clock(ios.clock).into());
    }
    if ios.timing == Timing::MmcHs400 {
        if ios.bus_width != BusWidth::W8
            || !c.info.host_caps.intersects(HostCaps::HS400)
            || (ios.enhanced_strobe && !c.info.host_caps.contains(HostCaps::HS400_ES))
        {
            return Err(Invalid::BusWidth.into());
        }
        if !ios.enhanced_strobe && c.platform.phase.is_none() && ios.clock > DLL_THRESHOLD {
            return Err(Invalid::TuningRequired.into());
        }
    }
    // Keep the bus quiet until width, timing, source and VDD agree.
    c.platform.clock = State::Stopped;
    c.regs.write(hc::CLOCK_CONTROL, ClockControl(0));
    power::set(c, h, ios.power_mode, ios.vdd).await?;
    ios.signal_voltage = c.platform.signal;
    c.set_bus_width(ios.bus_width);
    let ctrl = c.regs.read(hc::HOST_CONTROL);
    if ctrl.is_all_ones() {
        return Err(Error::Gone);
    }
    c.regs.write(
        hc::HOST_CONTROL,
        ctrl.with(HostControl::HISPD, u8::from(ios.timing.high_speed())),
    );
    let c2 = c.regs.read(hc::HOST_CONTROL2);
    if c2.is_all_ones() {
        return Err(Error::Gone);
    }
    c.regs.write(
        hc::HOST_CONTROL2,
        c2.with(HostControl2::DRV_TYPE, ios.drv_type.hc2()),
    );
    c.timing = ios.timing;
    c.drv_type = ios.drv_type;
    c.ios = ios;
    program(c, h, ios.clock).await
}
