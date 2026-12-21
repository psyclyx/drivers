//! End Transfer ownership across the EP0 SETUP window, command polling
//! and request giveback. linux: dwc3_stop_active_transfer,
//! __dwc3_stop_active_transfer, dwc3_ep0_out_start, dwc3_remove_requests.
use super::{
    CmdStatus, DmaBuffer, Endpoint, Ep0Phase, EpCmd, Error, Fault, Gadget, Hal, Invalid, Mmio,
    Result, Submitted, Wait, bit, wait,
};

/// Physical endpoint bitmaps. An interrupting stop goes through queued
/// (also posted while CMDACT is set) then signaled until EPCmdCmplt.
/// A silent stop goes through posted then settling. Keep this record on
/// the controller because EP0 owns retry and has no endpoint borrows.
#[derive(Debug, Default)]
pub(super) struct Stops {
    queued: u32,
    posted: u32,
    signaled: u32,
    settling: u32,
    resources: [u8; 32],
}

impl Stops {
    pub(super) const fn busy(&self) -> u32 {
        self.queued | self.posted | self.signaled | self.settling
    }

    fn posted(&self, n: u8) -> bool {
        self.posted & bit(n) != 0
    }

    fn settling(&self, n: u8) -> bool {
        self.settling & bit(n) != 0
    }
}

impl<M: Mmio, D: DmaBuffer> Gadget<M, D> {
    /// Physical endpoints waiting for an interrupting End Transfer
    /// command. A SETUP TRB must be available to DMA an incoming SETUP
    /// packet or the controller can block the command itself.
    #[must_use]
    pub const fn delayed_stops(&self) -> u32 {
        self.stops.queued
    }

    /// A delegated request holds off the status phase while the gadget
    /// function changes configuration. Its new rings can be stopped
    /// immediately (e.g. the no-op transfer when enabling streams).
    fn can_stop(&self) -> bool {
        self.ep0.delayed_status || (self.ep0.phase == Ep0Phase::Setup && self.ep0.started[0])
    }

    /// Collect queued End Transfers if EP0 permits. The normal event
    /// path calls this automatically after arming a SETUP TRB. Also
    /// call it to resume an interrupted command or retry a rejection.
    /// A timeout leaves the command submitted and the mapping pinned.
    /// [`Self::delayed_stops`] reports commands still waiting, including
    /// an interrupted poll. The endpoint owner receives the completion
    /// through [`Endpoint::on_event`].
    pub async fn resume_stops(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let mut pending = self.stops.queued;
        if !self.can_stop() {
            pending &= self.stops.posted;
        }
        while pending != 0 {
            let n = pending.trailing_zeros() as u8;
            let resource = self.stops.resources[usize::from(n)];
            self.end_command(h, n, resource, false, true).await?;
            self.stops.queued &= !bit(n);
            self.stops.signaled |= bit(n);
            pending &= !bit(n);
        }
        Ok(())
    }

    /// Reconcile a command whose interrupt arrived before the next
    /// poll of its async owner. Never consume another endpoint's event.
    pub(super) async fn end_event(&mut self, h: &(impl Hal + ?Sized), n: u8) -> Result<()> {
        if self.stops.queued & self.stops.posted & bit(n) != 0 {
            let resource = self.stops.resources[usize::from(n)];
            self.end_command(h, n, resource, false, true).await?;
            self.stops.queued &= !bit(n);
        }
        self.stops.signaled &= !bit(n);
        Ok(())
    }

    pub(super) fn queue_stop<D2: DmaBuffer, const N: usize>(&mut self, ep: &mut Endpoint<D2, N>) {
        let n = ep.number();
        self.stops.queued |= bit(n);
        self.stops.resources[usize::from(n)] = ep.resource;
        ep.resource = 0;
        ep.end_pending = true;
    }

    /// Commit the command in the same poll that starts tracking it.
    /// Cancellation between the register write and CMDACT clearing
    /// must not cause a second End Transfer or an early giveback.
    async fn end_command(
        &mut self,
        h: &(impl Hal + ?Sized),
        n: u8,
        resource: u8,
        force: bool,
        interrupt: bool,
    ) -> Result<()> {
        if !self.stops.posted(n) {
            if !self.can_stop() {
                return Err(Invalid::Ep0Phase.into());
            }
            let cmd = EpCmd::EndTransfer {
                resource,
                force,
                interrupt,
            };
            let submitted = self.publish(h, n, cmd)?;
            debug_assert_eq!(submitted, Submitted::Pending);
            self.stops.posted |= bit(n);
        }
        let bound = self.t().ep_cmd;
        let done = wait::until(h, Wait::EpCommand(n), bound, || self.collect(n)).await?;
        self.stops.posted &= !bit(n);
        let done = done?;
        if done.status != CmdStatus::Ok {
            return Err(Error::Device(Fault::Command {
                ep: n,
                status: done.status,
            }));
        }
        Ok(())
    }

    pub(super) fn check_silent_end(&self, n: u8) -> Result<()> {
        if (self.stops.queued | self.stops.signaled) & bit(n) != 0 {
            return Err(Invalid::CommandBusy(n).into());
        }
        if !self.stops.posted(n) && !self.stops.settling(n) && !self.can_stop() {
            return Err(Invalid::Ep0Phase.into());
        }
        Ok(())
    }

    /// Silent End Transfer for endpoint flush or offload shutdown.
    /// Restart the whole settle interval after cancellation.
    pub(super) async fn silent_end(
        &mut self,
        h: &(impl Hal + ?Sized),
        n: u8,
        resource: u8,
        force: bool,
    ) -> Result<()> {
        self.check_silent_end(n)?;
        if !self.stops.settling(n) {
            self.end_command(h, n, resource, force, false).await?;
            self.stops.settling |= bit(n);
        }
        wait::delay(h, self.t().end_transfer_settle).await;
        self.stops.settling &= !bit(n);
        Ok(())
    }
}
