//! eMMC timing changes, Linux `mmc_select_hs200`, `mmc_select_hs400`,
//! `mmc_select_hs400es`, `mmc_hs400_to_hs200`, `mmc_select_hs_ddr` and
//! `__mmc_select_powerclass`. Set each host timing before the CMD13
//! confirming the matching CMD6.

use super::{Card, MmcCardType as Type, bus_width, field, ops, switch, switch_transition, timing};
use crate::platform::Platform;
use crate::wire::ExtCsd;
use crate::{
    BusWidth, Controller, HostCaps, Invalid, Ios, Result, SignalVoltage, Timing, Unsupported,
};
use hw::{DmaBuffer, Hal, Mmio, wait};

/// eMMC performance modes reachable from high speed without a reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// SDR at up to 52 MHz.
    HighSpeed,
    /// Double data rate at up to 52 MHz.
    Ddr52,
    /// SDR with CMD21 tuning.
    Hs200,
    /// DDR with an HS200 tuning pass for command recovery.
    Hs400,
    /// DDR with enhanced command strobe instead of an HS200 tuning pass.
    Hs400Es,
}

impl Mode {
    pub(crate) const fn current(card: &Card) -> Option<Self> {
        match card.timing {
            Timing::MmcHs => Some(Self::HighSpeed),
            Timing::MmcDdr52 => Some(Self::Ddr52),
            Timing::MmcHs200 => Some(Self::Hs200),
            Timing::MmcHs400 if card.enhanced_strobe => Some(Self::Hs400Es),
            Timing::MmcHs400 => Some(Self::Hs400),
            _ => None,
        }
    }
    pub(crate) fn available(self, card: &Card, max_hz: u32) -> bool {
        let wide = card.bus_width != BusWidth::W1;
        let types = card.mmc_avail_type;
        let sdr = types.contains(Type::HS200_1_8V) && wide && max_hz > 52_000_000;
        let ddr = types.contains(Type::HS400_1_8V)
            && card.bus_width == BusWidth::W8
            && max_hz > 100_000_000;
        match self {
            Self::HighSpeed => types.intersects(Type::HS),
            Self::Ddr52 => types.contains(Type::DDR_1_8V) && wide,
            Self::Hs200 => sdr,
            Self::Hs400 => ddr && sdr,
            Self::Hs400Es => ddr && types.contains(Type::HS400ES),
        }
    }
}

/// Linux `mmc_select_timing` order with the verified width and clock cap.
#[must_use]
pub fn best_mode(card: &Card, max_hz: u32) -> Mode {
    [Mode::Hs400Es, Mode::Hs400, Mode::Hs200, Mode::Ddr52]
        .into_iter()
        .find(|&mode| mode.available(card, max_hz))
        .unwrap_or(Mode::HighSpeed)
}

/// Power class for the active supply, bus, transfer rate and width. Each
/// byte encodes the 8-bit class in its high nibble and 4-bit in its low.
#[must_use]
pub const fn power_class(ext: &ExtCsd, ios: &Ios) -> u8 {
    let high = match ios.vdd {
        7 => 0,
        15..=23 => 1,
        _ => return 0,
    };
    let packed = match ios.clock {
        0 => return 0,
        1..=26_000_000 => ext.power_sdr[high * 2 + 1],
        26_000_001..=52_000_000 if matches!(ios.timing, Timing::MmcDdr52 | Timing::MmcHs400) => {
            ext.power_fast[high + 2]
        }
        26_000_001..=52_000_000 => ext.power_sdr[high * 2],
        _ if high == 1 && matches!(ios.timing, Timing::MmcHs400) => ext.power_ddr200,
        _ => ext.power_fast[high],
    };
    match ios.bus_width {
        BusWidth::W8 => packed >> 4,
        BusWidth::W4 => packed & 15,
        BusWidth::W1 => 0,
    }
}

async fn low_voltage<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
) -> Result<()> {
    if c.ios().signal_voltage != SignalVoltage::V180 {
        let clock = c.ios().clock;
        ops::set_clock(c, h, 0).await?;
        c.start_signal_voltage_switch(h, SignalVoltage::V180)
            .await?;
        wait::delay(h, c.timeouts().uhs_clock_gate).await;
        ops::set_clock(c, h, clock).await?;
    }
    Ok(())
}

fn cmd6_time(card: &Card) -> u32 {
    card.ext_csd.map_or(0, |e| e.generic_cmd6_time_ms)
}

async fn change<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &mut Card,
    (index, value): (usize, u8),
    mode: Mode,
    limit: u32,
) -> Result<()> {
    let timing = match mode {
        Mode::Hs200 => Timing::MmcHs200,
        Mode::Hs400 | Mode::Hs400Es => Timing::MmcHs400,
        Mode::HighSpeed => Timing::MmcHs,
        Mode::Ddr52 => Timing::MmcDdr52,
    };
    let strobe = mode == Mode::Hs400Es;
    let clock = if timing == Timing::MmcHs400 || timing == Timing::MmcHs200 {
        card.hs200_max_dtr
    } else {
        card.hs_max_dtr
    };
    let mut ios = *c.ios();
    ios.timing = timing;
    ios.enhanced_strobe = strobe;
    // CMD13 after the HS200 switch still uses the low-speed clock.
    // The DDR transition takes effect as a single timing and clock change.
    ios.clock = if timing == Timing::MmcHs200 {
        ios.clock
    } else {
        clock.min(limit)
    };
    switch_transition(c, h, card, index, value, cmd6_time(card), Some(ios)).await?;
    card.timing = timing;
    card.clock = ios.clock;
    card.enhanced_strobe = strobe;
    card.retune_period = 0;
    Ok(())
}

async fn to_high_speed<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &mut Card,
    limit: u32,
) -> Result<()> {
    if card.timing == Timing::MmcHs400 {
        change(
            c,
            h,
            card,
            (field::HS_TIMING, timing::HS),
            Mode::Ddr52,
            limit,
        )
        .await?;
    }
    if card.timing == Timing::MmcDdr52 {
        let value = if card.bus_width == BusWidth::W8 {
            bus_width::W8
        } else {
            bus_width::W4
        };
        change(
            c,
            h,
            card,
            (field::BUS_WIDTH, value),
            Mode::HighSpeed,
            limit,
        )
        .await?;
    } else if card.timing == Timing::MmcHs200 {
        change(
            c,
            h,
            card,
            (field::HS_TIMING, timing::HS),
            Mode::HighSpeed,
            limit,
        )
        .await?;
    }
    Ok(())
}

async fn hs200<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &mut Card,
    scratch: &mut S,
    for_ddr: bool,
    limit: u32,
) -> Result<()> {
    let value = timing::HS200 | card.drive_strength << timing::DRV_STR_SHIFT;
    change(c, h, card, (field::HS_TIMING, value), Mode::Hs200, limit).await?;
    ops::set_clock(c, h, card.hs200_max_dtr.min(limit)).await?;
    card.clock = c.ios().clock;
    if for_ddr {
        c.prepare_hs400_tuning();
    }
    card.retune_period = c.tune_card(h, card, scratch).await?.unwrap_or(0);
    Ok(())
}

async fn hs400<M: Mmio, D: DmaBuffer, H: Hal>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &mut Card,
    mode: Mode,
    limit: u32,
) -> Result<()> {
    let strobe = mode == Mode::Hs400Es;
    to_high_speed(c, h, card, limit).await?;
    let value = bus_width::DDR_W8 | if strobe { bus_width::STROBE } else { 0 };
    change(c, h, card, (field::BUS_WIDTH, value), Mode::Ddr52, limit).await?;
    let value = timing::HS400 | card.drive_strength << timing::DRV_STR_SHIFT;
    change(c, h, card, (field::HS_TIMING, value), mode, limit).await
}

/// Change a selected eMMC's performance mode, or re-tune by selecting the
/// current high-speed mode again. Drain outstanding requests and disable
/// command queuing first. Re-identify the card on a transport failure.
pub async fn set_mode<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &mut Card,
    scratch: &mut S,
    mode: Mode,
) -> Result<()> {
    set_mode_limited(c, h, card, scratch, mode, c.info().f_max).await
}

pub(crate) async fn set_mode_limited<M: Mmio, D: DmaBuffer, H: Hal, S: DmaBuffer>(
    c: &mut Controller<M, D, impl Platform<H>>,
    h: &H,
    card: &mut Card,
    scratch: &mut S,
    mode: Mode,
    limit: u32,
) -> Result<()> {
    if c.in_flight() {
        return Err(Invalid::Busy.into());
    }
    if !card.is_mmc()
        || !c.platform().fast_modes()
        || !mode.available(card, limit)
        || !matches!(
            card.timing,
            Timing::MmcHs | Timing::MmcDdr52 | Timing::MmcHs200 | Timing::MmcHs400
        )
    {
        return Err(Unsupported::Timing.into());
    }
    let ext = card.ext_csd.as_ref().ok_or(Unsupported::Timing)?;
    if matches!(mode, Mode::Hs200 | Mode::Hs400) {
        let need = if card.bus_width == BusWidth::W8 {
            128
        } else {
            64
        };
        if scratch.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: scratch.len(),
            }
            .into());
        }
    }
    let cmd6 = ext.generic_cmd6_time_ms;
    to_high_speed(c, h, card, limit).await?;
    if matches!(mode, Mode::Hs200 | Mode::Hs400 | Mode::Hs400Es)
        || (mode == Mode::Ddr52 && c.info().host_caps.contains(HostCaps::DDR_1_8V))
    {
        low_voltage(c, h).await?;
    }
    match mode {
        Mode::HighSpeed => {
            let target = card.hs_max_dtr.min(limit);
            if c.ios().clock != target {
                ops::set_clock(c, h, target).await?;
                card.clock = c.ios().clock;
            }
        }
        Mode::Ddr52 => {
            let value = if card.bus_width == BusWidth::W8 {
                bus_width::DDR_W8
            } else {
                bus_width::DDR_W4
            };
            change(c, h, card, (field::BUS_WIDTH, value), Mode::Ddr52, limit).await?;
        }
        Mode::Hs200 | Mode::Hs400 => {
            hs200(c, h, card, scratch, mode == Mode::Hs400, limit).await?;
            if mode == Mode::Hs400 && c.actual_clock() > 100_000_000 {
                hs400(c, h, card, mode, limit).await?;
            }
        }
        Mode::Hs400Es => hs400(c, h, card, mode, limit).await?,
    }
    if mode != Mode::Hs200 {
        c.retune.restart(h.now(), None);
    }
    let class = card
        .ext_csd
        .as_ref()
        .map_or(0, |ext| power_class(ext, c.ios()));
    if class != card.power_class {
        switch(c, h, card, field::POWER_CLASS, class, cmd6, None).await?;
        card.power_class = class;
    }
    Ok(())
}
