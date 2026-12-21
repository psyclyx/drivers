//! Linux drivers/mmc/core/host.c mmc_retune and mmc_retune_timer.
//! The owner services the latch while the command path is quiescent.
use super::{Card, mmc};
use crate::platform::{Host, Platform};
use crate::{Controller, Error, Fault, Invalid, PowerMode, Result, State, Timing};
use core::time::Duration;
use hw::{DmaBuffer, Hal, Instant, Mmio};

#[derive(Default, Debug, Clone, Copy)]
pub(crate) struct Schedule {
    pending: bool,
    deadline: Option<Instant>,
}

impl Schedule {
    pub(crate) fn restart(&mut self, now: Instant, period: Option<u32>) {
        self.pending = false;
        self.deadline = period
            .filter(|&n| n != 0)
            .map(|seconds| now + Duration::from_secs(u64::from(seconds)));
    }
    fn due(self, now: Instant) -> bool {
        self.pending || self.deadline.is_some_and(|d| now >= d)
    }
}

impl<M: Mmio, D: DmaBuffer, P: Host> Controller<M, D, P> {
    /// Latch a tuning request, e.g. following a clock or temperature change.
    /// No I/O. IRQs and EILSEQ-class errors also latch it automatically.
    #[inline]
    pub fn request_retune(&mut self) {
        self.retune.pending = true;
    }
    /// A latched request or elapsed software timer is awaiting service.
    #[inline]
    #[must_use]
    pub fn retune_needed(&self, now: Instant) -> bool {
        self.retune.due(now)
    }
    /// Next software deadline. Interrupt-driven tuning has none.
    #[must_use]
    pub const fn retune_deadline(&self) -> Option<Instant> {
        self.retune.deadline
    }

    pub(crate) fn idle_card(&self, card: &Card) -> Result<()> {
        if self.is_dead() {
            return Err(Error::Gone);
        }
        if self.in_flight() {
            return Err(Invalid::Busy.into());
        }
        self.require_active()?;
        if self.partition_pending() {
            return Err(Invalid::PartitionState.into());
        }
        let ios = self.ios();
        if self.state() != State::Up
            || ios.power_mode != PowerMode::On
            || ios.timing != card.timing
            || ios.enhanced_strobe != card.enhanced_strobe
            || ios.bus_width != card.bus_width
            || ios.clock != card.clock
            || self.actual_clock() == 0
        {
            return Err(Invalid::CardState.into());
        }
        if !self.card_present() {
            return Err(Fault::NoCard.into());
        }
        Ok(())
    }

    /// Service a pending request between transfers. Returns true when the
    /// request was consumed, including modes with no sweep. For HS400,
    /// return to HS200 for CMD21 or recalibrate the enhanced strobe.
    /// Pass the identification scratch buffer again. A failed sweep stays
    /// pending. After cancellation or a failed eMMC timing transition,
    /// reset and re-identify the card before resuming I/O.
    pub async fn retune_if_needed<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        card: &mut Card,
        scratch: &mut S,
    ) -> Result<bool>
    where
        P: Platform<H>,
    {
        if self.is_dead() {
            return Err(Error::Gone);
        }
        if !self.retune_needed(h.now()) {
            return Ok(false);
        }
        self.idle_card(card)?;
        if card.timing == Timing::MmcHs400 {
            self.request_retune();
            if card.enhanced_strobe {
                // Restore the DLL at the active clock. There is no CMD21
                // training pass for enhanced strobe.
                self.set_ios(h, *self.ios()).await?;
                self.retune.restart(h.now(), None);
            } else {
                let r = mmc::set_mode_limited(self, h, card, scratch, mmc::Mode::Hs400, card.clock)
                    .await;
                if r.is_err() {
                    self.request_retune();
                }
                r?;
            }
        } else {
            card.retune_period = self.tune_card(h, card, scratch).await?.unwrap_or(0);
        }
        Ok(true)
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn retune_latch_and_timer() {
        let mut schedule = Schedule {
            pending: true,
            deadline: None,
        };
        let now = Instant::from_nanos(kani::any());
        let period: u32 = kani::any();
        assert!(schedule.due(now));
        schedule.restart(now, Some(period));
        assert!(!schedule.pending);
        if let Some(deadline) = schedule.deadline {
            assert!(period > 0 && deadline >= now);
            assert!(schedule.due(deadline));
            if now < deadline {
                assert!(!schedule.due(now));
            }
        } else {
            assert_eq!(period, 0);
            assert!(!schedule.due(now));
        }
    }
}
