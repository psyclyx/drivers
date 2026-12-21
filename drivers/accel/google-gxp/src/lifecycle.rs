//! Authenticated boot and recovery. The GSA order follows
//! gxp-firmware-loader.c. Reset and power-gating paths follow
//! gxp-mcu-firmware.c and callisto-mcu.c.
use crate::{
    Boot, Controller, Error, Fault, Invalid, Result, Services, State, Unsupported,
    error::{queue, resource, route, secure},
};
use gcip::{
    image::Target,
    kci::{self, Buffer, Request},
};
use gcip_runtime::{Domain, Lease, Provider, Signals};
use gsa::{Loader, Manager, Ownership};
use hw::{DmaBuffer, Fence, Hal, Mmio, lifecycle::enter, wait};

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize> Controller<M, D, J, C> {
    fn prepare(&mut self, boot: &Boot<'_>) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let mut lease = Lease::new(Target::Dsp, Domain::Firmware);
        let installed = self.memory.install(boot, &mut lease, &self.pool)?;
        self.image = Some(installed);
        self.lease = lease;
        self.signals = Signals::default();
        self.last = None;
        self.info = None;
        self.transactions = None;
        self.detected = None;
        Ok(())
    }
    /// Validate all inputs before any effects. Authenticate the MCU,
    /// then DSPs in numerical order, and require a complete image set.
    /// A failure after validation retains resources for [Self::stop].
    pub async fn start<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
        boot: &Boot<'_>,
    ) -> Result<kci::Info> {
        self.prepare(boot)?;
        enter(h, &mut self.state, State::Preparing);
        match self.start_inner(h, ports, boot).await {
            Ok(info) => {
                self.info = Some(info);
                enter(h, &mut self.state, State::Running);
                Ok(info)
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }
    async fn start_inner<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
        boot: &Boot<'_>,
    ) -> Result<kci::Info> {
        self.authority
            .reserve(h, ports.manager)
            .await
            .map_err(secure)?;
        self.memory.stage(h, boot)?;
        let images = boot.images;
        self.authority
            .load(
                h,
                ports.loader,
                images.mcu.standard_header().map_err(Invalid::Data)?,
                self.memory.mcu.physical().start(),
            )
            .await
            .map_err(secure)?;
        for (i, image) in images.cores.iter().enumerate() {
            self.authority
                .load(
                    h,
                    ports.loader,
                    image.standard_header().map_err(Invalid::Data)?,
                    self.memory.cores[i].physical().start(),
                )
                .await
                .map_err(secure)?;
        }
        self.authority
            .verify(h, ports.manager)
            .await
            .map_err(secure)?;
        let layout = self.image.as_ref().ok_or(Invalid::State)?.layout;
        self.memory.arrange(h, boot, layout)?;
        self.block_up(h, ports).await?;
        let first = self.handshake(h, ports.resources, boot).await;
        if !matches!(first, Err(Error::Timeout { .. })) {
            return first;
        }
        // First try a local MCU reset without disturbing the block.
        let mut result = match self.reset(h, false).await {
            Ok(()) => self.handshake(h, ports.resources, boot).await,
            Err(e) => Err(e),
        };
        for _ in 0..self.cfg.retries.reboot {
            if !matches!(
                result,
                Err(Error::Timeout { .. } | Error::Device(Fault::Denied))
            ) {
                break;
            }
            self.shutdown(h, ports, false).await?;
            self.block_down(h, ports.resources).await?;
            self.signals = Signals::default();
            self.block_up(h, ports).await?;
            result = self.handshake(h, ports.resources, boot).await;
        }
        result
    }
    fn queues(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.user.start(h).map_err(queue)?;
        self.control.start(h).map_err(queue)?;
        if let Some(m) = &mut self.fences {
            m.start(h).map_err(queue)?;
        }
        Ok(())
    }
    fn stop_queues(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if let Some(m) = &mut self.fences {
            m.stop_after_reset(h).map_err(queue)?;
        }
        self.user.stop_after_reset(h).map_err(queue)?;
        self.control.stop_after_reset(h).map_err(queue)
    }
    async fn block_up<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        self.power
            .enable(h, ports.resources, self.cfg.rate)
            .await
            .map_err(resource)?;
        self.detected = Some(self.local.start(h, &self.cfg).await?);
        // Verify both banks are client-indexed before changing either.
        for bank in &mut self.routes {
            bank.start(h, &[]).map_err(route)?;
            if bank.mode() != Some(gs_ssmt::Mode::Client) {
                return Err(Unsupported::Routing.into());
            }
        }
        let initial = self.cfg.initial();
        for bank in &mut self.routes {
            bank.patch(h, &initial[..self.cfg.count()]).map_err(route)?;
        }
        self.lease
            .bind(h, ports.resources)
            .await
            .map_err(resource)?;
        if let Some(t) = &mut self.log {
            t.initialize(h).map_err(queue)?;
        }
        if let Some(t) = &mut self.trace {
            t.initialize(h).map_err(queue)?;
        }
        self.queues(h)?;
        self.local.boot(h, self.cfg.timeouts).await?;
        self.mode(h, false)?;
        h.fence(Fence::Full);
        self.authority.start(h, ports.manager).await.map_err(secure)
    }
    fn mode(&mut self, h: &(impl Hal + ?Sized), recovery: bool) -> Result<()> {
        let dump = self
            .image
            .as_ref()
            .ok_or(Invalid::State)?
            .diagnostics
            .mcu_dump;
        self.memory.mode(h, recovery, dump)
    }
    async fn handshake<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        boot: &Boot<'_>,
    ) -> Result<kci::Info> {
        self.command(h, p, Request::Exchange(kci::DSP_VERSION))
            .await?;
        let info = self.control.firmware_info(h).map_err(queue)?;
        self.transactions = self.local.stop_monitor()?;
        if let Some(log) = &self.log {
            self.command(h, p, Request::Map(Buffer::Log, log.mapping()))
                .await?;
        }
        if let Some(trace) = &self.trace {
            self.command(h, p, Request::Map(Buffer::Trace, trace.mapping()))
                .await?;
        }
        if let Some(khz) = self.cooling {
            self.command(h, p, Request::Throttling(khz)).await?;
        }
        if let Some(properties) = boot.properties {
            self.command(h, p, Request::Properties(properties)).await?;
        }
        Ok(info)
    }
    async fn reset<H: Hal + ?Sized>(&mut self, h: &H, recovery: bool) -> Result<()> {
        self.mode(h, recovery)?;
        let t = self.cfg.timeouts;
        self.local.assert_reset(h, t).await?;
        self.stop_queues(h)?;
        self.queues(h)?;
        self.local.release_reset(h, t).await?;
        if recovery {
            wait::delay(h, t.recovery).await;
        }
        Ok(())
    }
    async fn gate<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        graceful: bool,
    ) -> Result<()> {
        self.local.allow_sleep();
        let powered = self.local.powered()?;
        let wait = if powered && graceful {
            match self.command(h, p, Request::Shutdown).await {
                Ok(_) => true,
                Err(Error::Gone) => return Err(Error::Gone),
                Err(_) => false,
            }
        } else {
            !powered
        };
        let mut last = if wait {
            match self.local.wait_off(h, self.cfg.timeouts).await {
                Ok(()) => return Ok(()),
                Err(Error::Gone) => return Err(Error::Gone),
                Err(e) => e,
            }
        } else {
            Fault::Denied.into()
        };
        for _ in 0..self.cfg.retries.shutdown {
            let result = match self.reset(h, true).await {
                Ok(()) => self.local.wait_off(h, self.cfg.timeouts).await,
                Err(e) => Err(e),
            };
            match result {
                Ok(()) => return Ok(()),
                Err(e @ (Error::Timeout { .. } | Error::Device(Fault::Denied))) => last = e,
                Err(e) => return Err(e),
            }
        }
        Err(last)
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
        match self.authority.ownership() {
            Ownership::Running | Ownership::Suspended => {
                self.gate(h, ports.resources, graceful).await?;
                self.authority
                    .shutdown(h, ports.manager)
                    .await
                    .map_err(secure)?;
            }
            _ => (),
        }
        h.fence(Fence::Full);
        self.stop_queues(h)
    }
    /// Halt the MCU and DSPs, retaining all domain and command records.
    /// Stop IRQ delivery, synchronize handlers and block external peer
    /// traffic first. Re-enter after cancellation or denial.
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
        let graceful = self.state == State::Running && self.outstanding() == 0;
        enter(h, &mut self.state, State::Stopping);
        self.shutdown(h, ports, graceful)
            .await
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Quiesced);
        Ok(())
    }
    async fn block_down<H: Hal + ?Sized>(&mut self, h: &H, p: &mut impl Provider) -> Result<()> {
        for bank in self.routes.iter_mut().rev() {
            bank.stop(h).map_err(route)?;
        }
        for slot in self.clients.iter_mut().rev() {
            if let Some(active) = slot {
                active.lease.release(h, p).await.map_err(resource)?;
                *slot = None;
            }
        }
        self.lease.release(h, p).await.map_err(resource)?;
        self.local.stop(h, self.cfg.timeouts).await?;
        self.power.disable(h, p).await.map_err(resource)
    }
    async fn cleanup<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        self.block_down(h, ports.resources).await?;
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
    /// Restore mappings, drop power votes and release authenticated
    /// images. Retryable failures retain the remaining references.
    pub async fn release<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => return Ok(()),
            State::Quiesced => (),
            _ => return Err(Invalid::State.into()),
        }
        if self.outstanding() != 0 {
            return Err(Invalid::Busy.into());
        }
        match self.cleanup(h, ports).await {
            Ok(()) => {
                self.image = None;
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
    /// Normal stop with no outstanding work or peer links. Recover
    /// failed boot or control transfers with the same operation.
    pub async fn stop<H: Hal + ?Sized, P: Provider, L: Loader, A: Manager>(
        &mut self,
        h: &H,
        ports: &mut Services<'_, P, L, A>,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.outstanding() != 0
            || self
                .clients
                .iter()
                .flatten()
                .any(|s| s.link.peer().is_some())
        {
            return Err(Invalid::Busy.into());
        }
        self.quiesce(h, ports).await?;
        self.release(h, ports).await
    }
    /// Record a confirmed external reset after terminal removal. The
    /// caller must have halted the MCU, cores, all peers and DMA. This
    /// permits accounting for outstanding jobs without MMIO. It does
    /// not restore service or release secure or platform resources.
    pub fn reset_after_removal(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        h.fence(Fence::Full);
        self.removed_reset = true;
        Ok(())
    }
}
