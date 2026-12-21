//! Protected boot and reset paths from edgetpu-firmware.c,
//! edgetpu-pm.c and mobile-soc-gsx01.c.
use crate::{
    Boot, Controller, Error, Fault, Invalid, Result, Services, State, Unsupported, Wait,
    control::Saved,
    error::{queue, resource, route, secure},
};
use gcip::kci::{self, Request};
use gcip_runtime::{Provider, Signals};
use gsa::{Loader, Manager, Ownership};
use hw::{DmaBuffer, Fence, Hal, Mmio, lifecycle::enter};

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    fn prepare(&mut self, boot: &Boot<'_>) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        self.image = Some(self.memory.install(&self.arenas, &self.monitors, boot)?);
        self.last = None;
        self.info = None;
        self.detected = None;
        self.locked = 0;
        self.signals = Signals::default();
        Ok(())
    }
    /// Validate grants, acquire secure ownership, stage and authenticate
    /// the code, then make both queue contexts visible to the processor.
    /// After a failed or cancelled transition, call [Self::stop].
    pub async fn start<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
        boot: &Boot<'_>,
    ) -> Result<kci::Info> {
        self.prepare(boot)?;
        enter(h, &mut self.state, State::Preparing);
        let result = self.cold(h, ports, boot).await;
        self.started(h, result)
    }
    async fn cold<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
        boot: &Boot<'_>,
    ) -> Result<kci::Info> {
        self.authority
            .reserve(h, ports.manager)
            .await
            .map_err(secure)?;
        self.power_up(h, ports.resources).await?;
        self.memory.stage(h, boot.image)?;
        self.authority
            .load(
                h,
                ports.loader,
                boot.image.standard_header().map_err(Invalid::Data)?,
                self.memory.code.physical().start(),
            )
            .await
            .map_err(secure)?;
        self.authority
            .verify(h, ports.manager)
            .await
            .map_err(secure)?;
        self.launch(h, ports).await
    }
    async fn power_up<H: Hal + ?Sized>(&mut self, h: &H, p: &mut impl Provider) -> Result<()> {
        let rate = self
            .image
            .as_ref()
            .ok_or(Invalid::State)?
            .rate
            .unwrap_or(self.cfg.rate);
        self.power.enable(h, p, rate).await.map_err(resource)?;
        self.detected = Some(self.local.start(h, &self.cfg).await?);
        Ok(())
    }
    fn started(&mut self, h: &(impl Hal + ?Sized), result: Result<kci::Info>) -> Result<kci::Info> {
        match result {
            Ok(info) => {
                self.info = Some(info);
                self.arm(h);
                enter(h, &mut self.state, State::Running);
                Ok(info)
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }
    async fn launch<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<kci::Info> {
        for bank in &mut self.routes {
            bank.start(h, &[]).map_err(route)?;
            if bank.mode() != Some(gs_ssmt::Mode::Client) {
                return Err(Unsupported::Routing.into());
            }
        }
        self.install_routes(h)?;
        self.image
            .as_mut()
            .ok_or(Invalid::State)?
            .firmware
            .bind(h, ports.resources)
            .await
            .map_err(resource)?;
        self.start_cpu(h, ports.manager).await?;
        self.handshake(h, ports.resources).await
    }
    fn install_routes(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        let initial = self.cfg.initial();
        for bank in &mut self.routes {
            bank.patch(h, &initial[..self.cfg.count()]).map_err(route)?;
        }
        Ok(())
    }
    async fn start_cpu<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        manager: &mut impl Manager,
    ) -> Result<()> {
        self.monitors.initialize(h)?;
        self.control.start(h).map_err(queue)?;
        self.user.start(h).map_err(queue)?;
        h.fence(Fence::Full);
        self.authority.start(h, manager).await.map_err(secure)
    }
    async fn handshake<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
    ) -> Result<kci::Info> {
        self.command(h, p, Request::Exchange(0)).await?;
        let info = self.control.firmware_info(h).map_err(queue)?;
        for (kind, segment) in self.monitors.persistent()? {
            if let Some(buffer) = segment {
                let result = self.command(h, p, Request::Map(kind, buffer)).await;
                // linux: edgetpu_firmware_handshake tolerates unsupported
                // telemetry. Transport faults still require reset.
                if let Err(e @ Error::Device(Fault::Status(_))) = result {
                    self.last = Some(e);
                    hw::ignore(h, Wait::Queue, result);
                } else {
                    result?;
                }
            }
        }
        for index in 0..Saved::COUNT {
            if let Some(policy) = self.image.as_ref().ok_or(Invalid::State)?.saved.get(index) {
                self.command(h, p, policy.request()?).await?;
            }
        }
        if let Some(khz) = self.cooling {
            self.notify_rate(h, p, khz).await?;
        }
        if let Some(properties) = self.image.as_ref().ok_or(Invalid::State)?.properties {
            self.command(h, p, Request::Properties(&properties)).await?;
        }
        Ok(info)
    }
    fn stop_queues(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        for e in self.external.iter_mut().rev().flatten() {
            e.stop(h)?;
        }
        self.user.stop_after_reset(h).map_err(queue)?;
        self.control.stop_after_reset(h).map_err(queue)
    }
    async fn halt_cpu<H: Hal + ?Sized>(&mut self, h: &H, manager: &mut impl Manager) -> Result<()> {
        if matches!(
            self.authority.ownership(),
            Ownership::Running | Ownership::Suspended
        ) {
            self.authority.shutdown(h, manager).await.map_err(secure)?;
        }
        h.fence(Fence::Full);
        self.stop_queues(h)
    }
    async fn graceful<H: Hal + ?Sized, A: Manager>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        manager: &mut A,
    ) -> Result<()> {
        let mut request = self.command(h, p, Request::Shutdown).await;
        for _ in 0..self.cfg.retries.shutdown {
            if request.is_ok() || request == Err(Error::Gone) {
                break;
            }
            self.last = request.err();
            self.halt_cpu(h, manager).await?;
            // Retain all mappings. The recovery firmware may only use
            // the initial zero-VID profile. Client work is never replayed.
            self.install_routes(h)?;
            self.signals = Signals::default();
            self.start_cpu(h, manager).await?;
            request = match self.command(h, p, Request::Exchange(0)).await {
                Ok(_) => self.command(h, p, Request::Shutdown).await,
                Err(e) => Err(e),
            };
        }
        let gated = match request {
            Ok(_) => self.local.wait_off(h, self.cfg.timeouts.shutdown).await,
            Err(e) => Err(e),
        };
        // linux: mobile_firmware_down and edgetpu_soc_pm_lpm_down.
        // A failed voluntary request still requires a confirmed GSA halt.
        match gated {
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => {
                self.last = Some(e);
                hw::ignore(h, Wait::Shutdown, gated);
            }
            Ok(()) => (),
        }
        Ok(())
    }
    async fn shutdown<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
        graceful: bool,
    ) -> Result<()> {
        self.authority
            .reconcile(h, ports.loader, ports.manager)
            .await
            .map_err(secure)?;
        if graceful && self.authority.ownership() == Ownership::Running {
            self.graceful(h, ports.resources, ports.manager).await?;
        }
        self.halt_cpu(h, ports.manager).await
    }
    async fn power_down<H: Hal + ?Sized>(&mut self, h: &H, p: &mut impl Provider) -> Result<()> {
        for bank in self.routes.iter_mut().rev() {
            bank.stop(h).map_err(route)?;
        }
        for slot in self.clients.iter_mut().rev().flatten() {
            slot.lease.release(h, p).await.map_err(resource)?;
            slot.active = false;
        }
        if let Some(image) = &mut self.image {
            image.firmware.release(h, p).await.map_err(resource)?;
        }
        self.local.restore()?;
        self.power.disable(h, p).await.map_err(resource)
    }
    /// Enter runtime power collapse while retaining authenticated code.
    /// Pause all clients and synchronize the interrupt handlers first.
    pub async fn suspend<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        self.running()?;
        if self.outstanding() != 0
            || self.links() != 0
            || self
                .clients
                .iter()
                .flatten()
                .any(|s| s.active || self.faulted(s.client) != Ok(false))
        {
            return Err(Invalid::Busy.into());
        }
        self.deadline = None;
        enter(h, &mut self.state, State::Stopping);
        self.shutdown(h, ports, true)
            .await
            .map_err(|e| self.fail(h, e))?;
        self.power_down(h, ports.resources)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Power up after [Self::suspend]. Restore firmware policy and the
    /// saved clock floor. Clients stay detached until [Self::resume].
    pub async fn wake<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<kci::Info> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Preparing);
        self.signals = Signals::default();
        self.locked = 0;
        self.power_up(h, ports.resources)
            .await
            .map_err(|e| self.fail(h, e))?;
        let result = self.launch(h, ports).await;
        self.started(h, result)
    }
    /// Halt the local processor after a failed or interrupted operation.
    /// Stop the DSP before using this emergency path with active peer
    /// queues. This retains all mappings until [Self::release].
    pub async fn quiesce<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped | State::Quiesced => return Ok(()),
            _ => (),
        }
        let graceful = self.state == State::Running && self.outstanding() == 0 && self.links() == 0;
        self.deadline = None;
        enter(h, &mut self.state, State::Stopping);
        self.shutdown(h, ports, graceful)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Quiesced);
        Ok(())
    }
    async fn cleanup<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        self.power_down(h, ports.resources).await?;
        self.authority
            .reconcile(h, ports.loader, ports.manager)
            .await
            .map_err(secure)?;
        if !self.authority.free() {
            self.authority
                .release(h, ports.manager)
                .await
                .map_err(secure)?;
        }
        Ok(())
    }
    /// Release translations, votes and secure ownership after resolving
    /// every ticket and confirming all external processors have stopped.
    /// Retry with the same ports if an operation was interrupted.
    pub async fn release<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => return Ok(()),
            State::Gone => return Err(Error::Gone),
            State::Quiesced => (),
            _ => return Err(Invalid::State.into()),
        }
        if self.outstanding() != 0 || self.links() != 0 {
            return Err(Invalid::Busy.into());
        }
        match self.cleanup(h, ports).await {
            Ok(()) => {
                self.image = None;
                self.clients = [const { None }; C];
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            Err(Error::Gone) => Err(self.fail(h, Error::Gone)),
            Err(e) => {
                self.last = Some(e);
                Err(e)
            }
        }
    }
    /// Gracefully halt and release a drained processor.
    pub async fn stop<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.outstanding() != 0 || self.links() != 0 {
            return Err(Invalid::Busy.into());
        }
        self.quiesce(h, ports).await?;
        self.release(h, ports).await
    }
    /// Record a caller-confirmed reset and DMA isolation after permanent
    /// removal. The platform owns revoked domains and GSA reconciliation.
    pub fn reset_after_removal(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        h.fence(Fence::Full);
        self.removed_reset = true;
        Ok(())
    }
}
