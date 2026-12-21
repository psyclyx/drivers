//! Linux mmc_cqe_disable and mmc_cmdq_enable around commands which
//! require the card in ordinary transfer mode. Reuse a drained task
//! list and retain ownership of ICE slots across the transition.

use super::{Queue, Resources, State, lifecycle};
use crate::card::{partition, pm};
use crate::{Invalid, Result, card::erase, msm::LowSpeed};
use hw::{DmaBuffer, Hal, Instant, Mmio};

impl<M: Mmio, D: DmaBuffer, R: Resources, Q: Mmio> Queue<M, D, R, Q> {
    fn idle(&self) -> Result<()> {
        self.running()?;
        if self.active != 0 {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }

    async fn pause<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.halt(h).await?;
        // Do not submit more tags if a maintenance future is dropped or the
        // card's state is uncertain. The caller can stop or reset the queue.
        self.state = State::Recovery;
        let result = self.disable();
        self.fail(result)?;
        let result = self.switch(h, false).await;
        self.fail(result)
    }
    async fn finish<H: Hal, T>(&mut self, h: &H, result: Result<T>) -> Result<T> {
        let value = self.fail(result)?;
        let result = self.switch(h, true).await;
        self.fail(result)?;
        let result = self.enable(h).await;
        self.fail(result)?;
        lifecycle::enter(h, &mut self.state, State::Running);
        Ok(value)
    }

    /// Power state of the underlying card, including an interrupted
    /// suspend or resume. Only [`pm::Power::Active`] permits queue startup.
    #[must_use]
    pub const fn card_power(&self) -> pm::Power {
        self.parts.host.card_power()
    }

    /// Stop a drained queue and perform the selected card transition.
    /// Resolve outstanding key changes before stopping. This releases the
    /// ICE profile and leaves CQHCI disabled on a successful transition.
    pub async fn suspend_card<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        scratch: &mut S,
        mode: pm::Mode,
    ) -> Result<()> {
        self.idle()?;
        if self.ice_pending().is_some() {
            return Err(Invalid::Busy.into());
        }
        self.parts
            .host
            .suspend_plan(&self.parts.card, scratch, mode)?;
        self.stop(h).await?;
        let result = self
            .parts
            .host
            .suspend_card(h, &mut self.parts.card, scratch, mode)
            .await;
        if matches!(result, Err(crate::Error::Gone)) {
            self.state = State::Gone;
        }
        result
    }

    /// Resume after [`Self::suspend_card`]. Explicitly [`Self::start`]
    /// the disabled queue after restoring resources and provision managed
    /// keyslots again. An interrupted card transition can be recovered
    /// via [`Self::into_parts`] and [`crate::Controller::discard_suspended`].
    pub async fn resume_card<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        scratch: &mut S,
    ) -> Result<pm::Resume> {
        if self.state == State::Gone {
            return Err(crate::Error::Gone);
        }
        if self.state != State::Disabled {
            return Err(Invalid::QueueState.into());
        }
        let result = self
            .parts
            .host
            .resume_card(h, &mut self.parts.card, scratch)
            .await;
        if matches!(result, Err(crate::Error::Gone)) {
            self.state = State::Gone;
        }
        result
    }

    /// Latch a tuning request. Drain the queue before servicing it.
    pub fn request_retune(&mut self) {
        self.parts.host.request_retune();
    }
    /// True when a deadline or interrupt requests a tuning pass.
    #[must_use]
    pub fn retune_needed(&self, now: Instant) -> bool {
        self.parts.host.retune_needed(now)
    }
    /// Temporarily leave CMDQ mode to service a pending tuning request.
    /// A failed maintenance operation leaves the queue in recovery or gone.
    pub async fn retune_if_needed<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        scratch: &mut S,
    ) -> Result<bool> {
        self.running()?;
        if !self.retune_needed(h.now()) {
            return Ok(false);
        }
        self.idle()?;
        self.pause(h).await?;
        let result = self
            .parts
            .host
            .retune_if_needed(h, &mut self.parts.card, scratch)
            .await;
        self.finish(h, result).await
    }
    /// Reconfigure timing on an idle queue. Returns the achieved card
    /// clock in Hz. Stop or reset after a failed transition or cancellation.
    pub async fn set_rate<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        scratch: &mut S,
        hz: u32,
        low: LowSpeed,
    ) -> Result<u32> {
        self.idle()?;
        let rate = self
            .parts
            .host
            .rate_for(&self.parts.card, hz, low, scratch)?;
        if hz == self.parts.card.clock
            && rate.mode == crate::card::mmc::Mode::current(&self.parts.card)
        {
            return Ok(self.parts.host.actual_clock());
        }
        self.pause(h).await?;
        let result = self
            .parts
            .host
            .set_rate(h, &mut self.parts.card, scratch, hz, low)
            .await;
        self.finish(h, result).await
    }
    /// Erase or discard a range on a drained queue. See [`erase::execute`]
    /// for units and partial-completion rules. Do not replay a failed
    /// command. Successful completion includes re-entering queue mode.
    pub async fn erase<H: Hal>(
        &mut self,
        h: &H,
        method: erase::Method,
        start: u64,
        sectors: u32,
        progress: &mut erase::Progress,
    ) -> Result<erase::Plan> {
        *progress = erase::Progress::default();
        self.idle()?;
        let plan = erase::prepare(&self.parts.host, &self.parts.card, method, start, sectors)?;
        if plan.sectors() == 0 {
            return Ok(plan);
        }
        self.pause(h).await?;
        let result = erase::run(
            &mut self.parts.host,
            h,
            &self.parts.card,
            plan,
            method,
            progress,
        )
        .await;
        self.finish(h, result).await
    }

    /// Access a boot or general-purpose partition on a drained queue.
    /// The partition is restored before CMDQ is re-enabled.
    pub async fn transfer_partition<H: Hal>(
        &mut self,
        h: &H,
        transfer: &partition::Transfer<'_>,
    ) -> Result<crate::Completion> {
        self.idle()?;
        let prepared = partition::prepare(&self.parts.host, &self.parts.card, transfer)?;
        self.pause(h).await?;
        let result = prepared
            .run(&mut self.parts.host, h, &self.parts.card)
            .await;
        self.finish(h, result).await
    }
    /// Route caller-supplied RPMB frames without releasing ICE leases.
    /// Device authentication is the caller's responsibility. Use
    /// [`rpmb::Plan::verify`] before processing a response.
    pub async fn route_rpmb<H: Hal, S: DmaBuffer>(
        &mut self,
        h: &H,
        scratch: &mut S,
        request: &[rpmb::Frame],
        response: &mut [rpmb::Frame],
    ) -> Result<rpmb::Plan> {
        self.idle()?;
        let exchange = partition::Exchange::prepare(
            &self.parts.host,
            &self.parts.card,
            scratch,
            request,
            response.len(),
        )?;
        self.pause(h).await?;
        let result = exchange
            .run(
                &mut self.parts.host,
                h,
                &self.parts.card,
                scratch,
                request,
                response,
            )
            .await;
        self.finish(h, result).await
    }
}
