//! Clock scaling after identification. Linux drivers/mmc/core/mmc.c
//! mmc_change_bus_speed, mmc_scale_low, mmc_scale_high, and sd.c
//! mmc_sd_change_bus_speed. All inputs here use SDCLK Hz. The platform
//! chooses its own operating points and rounds the SDCC source clock down.
use super::{Msm, Resources, clock};
use crate::card::{
    Card,
    mmc::{self, Mode},
    ops,
};
use crate::{BusWidth, Controller, Error, Invalid, Result, Timing, Unsupported};
use hw::{DmaBuffer, Hal, Mmio};

/// eMMC low-rate policy below the HS200 range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LowSpeed {
    /// Single data rate high speed.
    HighSpeed,
    /// Use DDR52 if both ends negotiated it, falling back to high speed.
    Ddr52,
}

/// Proposed physical card clock and timing. Achievable source rates
/// depend on the resource provider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate {
    /// Card clock in Hz, independent of single or double data rate.
    pub hz: u32,
    /// Selected eMMC timing. None preserves the SD or legacy timing.
    pub mode: Option<Mode>,
}

impl Rate {
    /// Select a timing at the requested rate within the card and host limits.
    /// An HS400 device must drop to a slower timing at intermediate rates.
    /// SD keeps its selected function across frequency changes.
    pub fn choose(card: &Card, hz: u32, max: u32, low: LowSpeed) -> Result<Self> {
        if hz == 0 || hz > max {
            return Err(Invalid::Clock(hz).into());
        }
        let Some(current) = Mode::current(card) else {
            if hz > card.max_clock() {
                return Err(Invalid::Clock(hz).into());
            }
            return Ok(Self { hz, mode: None });
        };
        if !card.is_mmc() {
            return Err(Unsupported::Timing.into());
        }
        let mode = if hz <= card.hs_max_dtr {
            if low == LowSpeed::Ddr52 && Mode::Ddr52.available(card, max) {
                Mode::Ddr52
            } else {
                Mode::HighSpeed
            }
        } else if hz <= card.hs200_max_dtr {
            if hz == card.hs200_max_dtr.min(max) {
                // A manually selected non-ES card at the requested HS400
                // rate can keep its existing strobe choice.
                if current == Mode::Hs400 && hz == card.clock {
                    current
                } else {
                    mmc::best_mode(card, hz)
                }
            } else {
                Mode::Hs200
            }
        } else {
            return Err(Invalid::Clock(hz).into());
        };
        if !mode.available(card, hz)
            || (matches!(mode, Mode::HighSpeed | Mode::Ddr52) && hz > card.hs_max_dtr)
        {
            return Err(Unsupported::Timing.into());
        }
        Ok(Self {
            hz,
            mode: Some(mode),
        })
    }
}

impl<M: Mmio, D: DmaBuffer, R: Resources> Controller<M, D, Msm<R>> {
    pub(crate) fn rate_for(
        &self,
        card: &Card,
        hz: u32,
        low: LowSpeed,
        scratch: &impl DmaBuffer,
    ) -> Result<Rate> {
        self.idle_card(card)?;
        if hz < self.info().f_min {
            return Err(Invalid::Clock(hz).into());
        }
        let rate = Rate::choose(card, hz, self.info().f_max, low)?;
        // A changed eMMC timing can require in-flight HS200 tuning. Validate
        // scratch before switching the card or dropping command queue mode.
        if matches!(rate.mode, Some(Mode::Hs200 | Mode::Hs400))
            || (card.timing == Timing::UhsSdr104 && hz > clock::DLL_THRESHOLD)
            || (card.timing == Timing::UhsSdr50 && self.info().sdr50_needs_tuning)
        {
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
        Ok(rate)
    }

    /// Change SDCLK on a drained host. The resulting physical clock may
    /// be rounded down. On a pure clock change, restore the previous rate
    /// and sampling phase if the new rate cannot be programmed or tuned.
    /// On eMMC timing transition failure or cancellation, reset and
    /// re-identify before I/O. Service pending re-tuning independently.
    pub async fn set_rate<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        card: &mut Card,
        scratch: &mut S,
        hz: u32,
        low: LowSpeed,
    ) -> Result<u32> {
        let rate = self.rate_for(card, hz, low, scratch)?;
        if let Some(mode) = rate.mode
            && (Some(mode) != Mode::current(card)
                || (card.timing == Timing::MmcHs400 && hz != card.clock))
        {
            mmc::set_mode_limited(self, h, card, scratch, mode, hz).await?;
            return Ok(self.actual_clock());
        }
        if hz == card.clock {
            return Ok(self.actual_clock());
        }
        let saved = (card.clock, self.platform.phase, self.retune);
        self.request_retune();
        let result = async {
            ops::set_clock(self, h, hz).await?;
            self.tune_card(h, card, scratch).await
        }
        .await;
        match result {
            Ok(period) => {
                card.clock = self.ios().clock;
                card.retune_period = period.unwrap_or(0);
                Ok(self.actual_clock())
            }
            Err(Error::Gone) => Err(Error::Gone),
            Err(e) => {
                self.platform.phase = saved.1;
                ops::set_clock(self, h, saved.0).await?;
                self.retune = saved.2;
                Err(e)
            }
        }
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    use crate::{card::CardKind, wire::MmcCardType as Type};
    #[kani::proof]
    fn scaling_only_enters_hs400_at_ceiling() {
        let mut card = Card::blank(CardKind::Mmc, 0);
        card.timing = Timing::MmcHs;
        card.mmc_avail_type = Type::HS | Type::DDR_1_8V | Type::HS200_1_8V | Type::HS400_1_8V;
        card.bus_width = BusWidth::W8;
        card.hs_max_dtr = 52_000_000;
        card.hs200_max_dtr = 200_000_000;
        let hz: u32 = kani::any();
        let max: u32 = kani::any();
        let rate = Rate::choose(&card, hz, max, LowSpeed::Ddr52);
        assert_eq!(rate.is_ok(), hz > 0 && hz <= max.min(card.hs200_max_dtr));
        if let Ok(rate) = rate {
            assert_eq!(rate.hz, hz);
            assert_eq!(rate.mode == Some(Mode::Ddr52), hz <= card.hs_max_dtr);
            assert_eq!(
                rate.mode == Some(Mode::Hs400),
                hz > clock::DLL_THRESHOLD && hz == max.min(card.hs200_max_dtr)
            );
        }
    }
}
