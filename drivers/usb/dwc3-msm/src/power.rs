//! Retained low power. Linux `dwc3_msm_prepare_suspend`,
//! `dwc3_msm_suspend` and `dwc3_msm_resume`.
use crate::{
    Controller, Invalid, Notice, Quirks, Request, Resource as R, Result, Revision, Role, State,
    Suspend, Wait, Wake, regs as r,
};
use hw::{Diag, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};

impl<M: Mmio> Controller<M> {
    pub(crate) async fn clocks_on(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        self.group(
            op,
            &[R::Iface, R::Noc, R::CoreClock, R::Utmi, R::BusAggr],
            true,
        )
        .await
    }

    async fn prepare(&mut self, h: &(impl Sleep + Diag + ?Sized), sleep: Suspend) -> Result<()> {
        let s = self.session.ok_or(Invalid::State)?;
        let m = &self.mmio;
        let stat = r::PWR_EVNT_IRQ_STAT;
        let p3 = r::Power::IN_P3.mask();
        let explicit = self.cfg.quirks.contains(Quirks::DIS_U3_SUSPHY);
        if explicit && s.route.super_speed() {
            r::ack(m, p3 | r::Power::OUT_P3.mask())?;
            r::update(m, r::GUSB3PIPECTL, r::USB3_SUSPHY, r::USB3_SUSPHY)?;
            self.p3 = false;
        }
        if s.route.super_speed() && (explicit || sleep.link == crate::Link::Super) {
            // Drain pending edges even when a previous handler reported P3.
            self.drain()?;
            if !self.p3 {
                wait::bit(
                    h,
                    Wait::P3,
                    &self.mmio,
                    stat,
                    r::Power::IN_P3,
                    true,
                    self.cfg.timeouts.p3,
                )
                .await?;
                self.drain()?;
                if !self.p3 {
                    return Err(Invalid::Link.into());
                }
            }
        }
        let m = &self.mmio;
        if self.cfg.quirks.contains(Quirks::DIS_SENDING_CM_L1)
            && r::read(m, r::USB_STS)? & r::UTMI_SUSPEND_N == 0
        {
            // UTMI suspended by itself. No further L2 event will come.
            return Ok(());
        }
        let l2 = r::Power::IN_L2.mask();
        r::ack(m, l2 | r::Power::OUT_L2.mask())?;
        let bits = r::ENBLSLPM | r::USB2_SUSPHY;
        r::update(m, r::GUSB2PHYCFG, bits, bits)?;
        wait::bit(
            h,
            Wait::L2,
            m,
            stat,
            r::Power::IN_L2,
            true,
            self.cfg.timeouts.l2,
        )
        .await?;
        r::ack(m, l2)?;
        Ok(())
    }

    async fn gate(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        sleep: Suspend,
    ) -> Result<()> {
        let session = self.session.ok_or(Invalid::State)?;
        self.set(op, R::Quiesced, true).await?;
        self.group(op, &[R::Latency, R::CoreIrq, R::PowerIrq], false)
            .await?;
        self.prepare(h, sleep).await?;
        self.set(op, R::HsSleep, true).await?;
        if sleep.suspend_ss(session) {
            if session.role == Role::Host {
                r::update(&self.mmio, r::GUSB3PIPECTL, r::DISRXDETU3, r::DISRXDETU3)?;
                if self.cfg.revision == Revision::Usb31A200 {
                    let bit = r::ESSINACT_RXDET_TIMER;
                    r::update(&self.mmio, r::GUCTL5, bit, bit)?;
                }
            }
            self.set(op, R::SsSleep, true).await?;
        }
        let wake = sleep.power_mask(session);
        if wake != 0 {
            r::ack(&self.mmio, wake)?;
            r::update(&self.mmio, r::PWR_EVNT_IRQ_MASK, r::WAKE, wake)?;
        }
        // linux: wmb before disabling the interface and voting clocks down.
        h.fence(Fence::DmaWrite);
        self.group(
            op,
            &[
                R::BusAggr,
                R::Utmi,
                R::CoreClock,
                R::Noc,
                R::Iface,
                R::Xo,
                R::Bandwidth,
            ],
            false,
        )
        .await?;
        self.bandwidth = sleep.link.bandwidth(session.role);
        if sleep.usb2 == Wake::Phy || sleep.usb3 == Wake::Phy {
            self.set(op, R::WakeRouting, true).await?;
        }
        if wake != 0 {
            self.set(op, R::PowerIrq, true).await?;
        }
        Ok(())
    }

    /// Enter retention. Reject a busy child or a link that cannot enter
    /// P3/L2. Roll back an incomplete transition before reporting it.
    pub async fn suspend(
        &mut self,
        h: &(impl Hal + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        sleep: Suspend,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !sleep.valid(self.session.ok_or(Invalid::State)?) {
            return Err(Invalid::Link.into());
        }
        self.epoch = self.epoch.wrapping_add(1);
        enter(h, &mut self.state, State::Suspending);
        self.sleep = Some(sleep);
        if let Err(e) = self.gate(h, op, sleep).await {
            let rollback = if self.has(R::Quiesced) {
                self.restore(op, true).await.map(|_| ())
            } else {
                self.sleep = None;
                Ok(())
            };
            let state = if rollback.is_ok() {
                State::Running
            } else {
                State::Failed
            };
            // linux: preserve the prepare_suspend failure returned to PM.
            hw::ignore(h, Wait::Release, rollback);
            enter(h, &mut self.state, state);
            return Err(e);
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }

    fn clear_sleep(&mut self) -> Result<Notice> {
        let s = self.session.ok_or(Invalid::State)?;
        let m = &self.mmio;
        let wake = self.sleep.ok_or(Invalid::State)?.power_mask(s);
        if wake != 0 {
            r::update(m, r::PWR_EVNT_IRQ_MASK, r::WAKE, 0)?;
        }
        if s.route.super_speed() {
            let explicit = self.cfg.quirks.contains(Quirks::DIS_U3_SUSPHY);
            let mask = r::DISRXDETU3 | if explicit { r::USB3_SUSPHY } else { 0 };
            r::update(m, r::GUSB3PIPECTL, mask, 0)?;
            if self.cfg.revision == Revision::Usb31A200 {
                r::update(m, r::GUCTL5, r::ESSINACT_RXDET_TIMER, 0)?;
            }
        }
        r::update(m, r::GUSB2PHYCFG, r::USB2_SUSPHY, 0)?;
        self.sleep_mode(s.role == Role::Host)?;
        self.drain()
    }

    pub(crate) async fn restore(
        &mut self,
        op: &mut impl AsyncFnMut(Request) -> bool,
        running: bool,
    ) -> Result<Notice> {
        self.set(op, R::PowerIrq, false).await?;
        self.group(op, &[R::Bandwidth, R::Xo], true).await?;
        self.clocks_on(op).await?;
        self.group(op, &[R::WakeRouting, R::SsSleep, R::HsSleep], false)
            .await?;
        // Complete the handback even on removal so stop can release
        // resources without attempting to access a gated clock bank.
        let notice = self.clear_sleep();
        self.set(op, R::Quiesced, false).await?;
        if running && notice.is_ok() {
            self.group(op, &[R::PowerIrq, R::CoreIrq], true).await?;
            self.set(op, R::Latency, self.boost).await?;
        }
        self.sleep = None;
        notice
    }

    /// Resume the clock tree, PHYs and transport. Returns wake events
    /// seen while clocks were gated. Deliver L1 wake to the gadget owner.
    pub async fn resume(
        &mut self,
        h: &(impl Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<Notice> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Resuming);
        let result = self.restore(op, true).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
}
