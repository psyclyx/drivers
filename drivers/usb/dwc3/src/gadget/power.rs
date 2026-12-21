//! Gadget PM and link wake. Linux `dwc3_gadget_suspend`,
//! `dwc3_gadget_resume`, `__dwc3_gadget_wakeup` and
//! `dwc3_gadget_func_wakeup`.
use super::{
    DCTL, DSTS, Dctl, Dsts, Ep0Phase, Error, EventBuffer, Gadget, GadgetState, Handled, Invalid,
    Ip, LinkState, Result, UsbState, Wait, dgcmd, rev,
};
use hw::{Diag, DmaBuffer, Hal, Mmio, Sleep, lifecycle};

impl<M: Mmio, D: DmaBuffer> Gadget<M, D> {
    fn read_link(&self) -> Result<LinkState> {
        let d: Dsts = self.regs.read(DSTS);
        if d.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(LinkState::from_raw(d.get(Dsts::USBLNKST) as u8))
    }

    /// Can a wrapper request retained suspend on this live gadget?
    /// The caller has to synchronize the IRQ and external endpoints and
    /// close the race with new traffic before removing clocks.
    pub fn can_retain<M2: Mmio, D2: DmaBuffer>(&self, ev: &EventBuffer<M2, D2>) -> Result<bool> {
        self.same_ring(ev)?;
        Ok(self.state == GadgetState::Connected
            && self.usb == UsbState::Configured
            && self.connected
            && self.pullups
            && self.outstanding == 0
            && self.ep0.phase == Ep0Phase::Setup
            && self.pending_wake == [0; 4]
            && ev.pending()? == 0
            && matches!(self.read_link()?, LinkState::U2 | LinkState::U3))
    }

    /// Soft-disconnect ahead of core power loss. The caller disables
    /// all non-control endpoints first. Synchronize the IRQ and release
    /// the event buffer after return, before removing clocks.
    pub async fn suspend<H, M2, D2, F>(
        &mut self,
        h: &H,
        ev: &mut EventBuffer<M2, D2>,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Handled),
    {
        if !matches!(
            self.state,
            GadgetState::Connected | GadgetState::Disconnected
        ) {
            return Err(Invalid::WrongRole.into());
        }
        if self.enabled & !3 != 0 || self.outstanding != 0 {
            return Err(Invalid::TransferInFlight.into());
        }
        let reconnect = *self.saved_pullup.get_or_insert(self.softconnect);
        self.disconnect(h, ev, deliver).await?;
        self.softconnect = reconnect;
        lifecycle::enter(h, &mut self.state, GadgetState::Quiesced);
        Ok(())
    }

    /// Restore the previous pull-up choice after the core, its event
    /// ring and the device role have been reinitialized.
    pub async fn resume<H, M2, D2>(&mut self, h: &H, ev: &mut EventBuffer<M2, D2>) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        if self.state != GadgetState::Quiesced {
            return Err(Invalid::WrongRole.into());
        }
        if self.softconnect {
            return self.connect(h, ev).await;
        }
        lifecycle::enter(h, &mut self.state, GadgetState::Disconnected);
        Ok(())
    }

    fn check_wake(&self) -> Result<()> {
        if !self.wakeup_configured
            || !self.connected
            || self.state != GadgetState::Connected
            || self.usb != UsbState::Configured
        {
            return Err(Invalid::Wakeup.into());
        }
        Ok(())
    }

    async fn request_recovery(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        link: LinkState,
    ) -> Result<()> {
        if !matches!(
            link,
            LinkState::Reset
                | LinkState::RxDetect
                | LinkState::U3
                | LinkState::U2
                | LinkState::U1
                | LinkState::Resume
        ) {
            return Err(Invalid::Wakeup.into());
        }
        self.linksts_events(true)?;
        if let Err(e) = self.set_link_state(h, LinkState::Recovery).await {
            // linux: __dwc3_gadget_wakeup unwinds the temporary event enable.
            hw::ignore(h, Wait::LinkState, self.linksts_events(false));
            return Err(e);
        }
        if self.v().is_prior(Ip::Dwc3, rev::DWC3_194A) {
            let d: Dctl = self.regs.read(DCTL);
            if d.is_all_ones() {
                return Err(Error::Gone);
            }
            self.dctl_write_safe(d);
        }
        self.link = LinkState::Recovery;
        Ok(())
    }

    /// Initiate host-armed device remote wake. The USB link finishes the
    /// operation asynchronously and reports [`Handled::Resumed`].
    pub async fn remote_wakeup(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.check_wake()?;
        if !self.wakeup_armed {
            return Err(Invalid::Wakeup.into());
        }
        self.request_recovery(h, self.read_link()?).await
    }

    /// Wake one SuperSpeed function. The composite owner authorizes the
    /// request from its delegated FUNCTION_SUSPEND state. Multiple
    /// requests in U3 coalesce by interface until the link returns to U0.
    pub async fn function_wakeup(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        interface: u8,
    ) -> Result<()> {
        self.check_wake()?;
        if !self.superspeed() {
            return Err(Invalid::Wakeup.into());
        }
        let link = self.read_link()?;
        if link == LinkState::U3 || self.pending_wake != [0; 4] {
            if self.pending_wake == [0; 4] {
                self.request_recovery(h, link).await?;
            }
            self.pending_wake[usize::from(interface / 64)] |= 1 << (interface % 64);
            if link == LinkState::U0 {
                self.flush_function_wakes(h).await?;
            }
            return Ok(());
        }
        self.generic_command(h, dgcmd::DEV_NOTIFICATION, dgcmd::function_wake(interface))
            .await
    }

    /// Retry pending notifications if a generic command failed on U0
    /// entry. Each successfully delivered interface is removed separately.
    pub async fn flush_function_wakes(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.pending_wake == [0; 4] {
            return Ok(());
        }
        self.check_wake()?;
        if self.read_link()? != LinkState::U0 {
            return Err(Invalid::Wakeup.into());
        }
        for i in 0..4 {
            let mut bits = self.pending_wake[i];
            while bits != 0 {
                let interface = (i * 64 + bits.trailing_zeros() as usize) as u8;
                self.generic_command(h, dgcmd::DEV_NOTIFICATION, dgcmd::function_wake(interface))
                    .await?;
                bits &= bits - 1;
                self.pending_wake[i] = bits;
            }
        }
        Ok(())
    }
}
