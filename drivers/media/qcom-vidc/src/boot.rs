//! AR50 Lite boot, collapse and shutdown. The authenticated remote
//! processor is owned by the platform resource provider.
use crate::{
    Controller, Error, Event, Fault, Firmware, Identity, Invalid, Phase, Resources, Result,
    Sources, State, Step, Unsupported, Wait,
    ctrl::read,
    irq,
    power::apply,
    regs as r,
    transport::{QDSS, SFR, SHARED},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Sleep, lifecycle::enter, wait};
use vidc_hfi::{Command, property};

fn boot_result(regs: &impl Mmio) -> Result<Option<()>> {
    let value = read(regs, r::CTRL_STATUS)?;
    if value & r::BOOT_ERROR != 0 {
        return Err(Fault::Boot(value).into());
    }
    Ok((value & r::READY != 0).then_some(()))
}
fn collapsed(regs: &impl Mmio) -> Result<Option<()>> {
    if read(regs, r::INTR_STATUS)? & Sources::WATCHDOG.0 != 0 {
        return Err(Fault::Watchdog.into());
    }
    let cpu = read(regs, r::CPU_STATUS)?;
    let status = read(regs, r::CTRL_STATUS)?;
    Ok((status & r::PC_READY != 0 && cpu & r::WFI != 0).then_some(()))
}
impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize, F: video::Memory>
    Controller<'_, M, D, S, N, F>
{
    // __setup_ucregion_memory_map_ar50_lt and __boot_firmware_ar50_lt.
    async fn map_and_boot<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        product: u32,
    ) -> Result<Identity> {
        let base = self.transport.arena.base();
        let m = &self.regs;
        m.write(r::UC_REGION_ADDR, base);
        m.write(r::UC_REGION_SIZE, SHARED as u32);
        m.write(r::QTBL_ADDR, base);
        m.write(r::QTBL_INFO, 1);
        m.write(r::SFR_ADDR, base + SFR as u32);
        if !self.cfg.trace.is_empty() {
            m.write(r::MMAP_ADDR, base + QDSS as u32);
        }
        h.fence(Fence::DmaWrite);
        m.write(r::CTRL_INIT, 1);
        wait::until(h, Wait::Boot, self.cfg.timeouts.boot, || {
            boot_result(m).transpose()
        })
        .await??;
        m.write(r::SOFT_EN, 1);
        let identity = Identity {
            product,
            interface: read(m, r::VERSION_INFO)?,
        };
        if self.identity.is_some_and(|id| id != identity) {
            return Err(Fault::State.into());
        }
        Ok(identity)
    }
    fn system_commands<B: Barrier + ?Sized>(&mut self, b: &B, resume: bool) -> Result<()> {
        let mut batch = self.transport.batch(b)?;
        if !resume {
            batch.emit(Command::Init)?;
            if self.cfg.version {
                batch.emit(Command::SystemGet(property::SYS_IMAGE_VERSION))?;
            }
        }
        let mode = if self.cfg.trace.is_empty() { 1 } else { 3 };
        batch.emit(Command::SystemSet {
            key: property::SYS_DEBUG_CONFIG,
            value: &[self.cfg.debug.into(), mode],
        })?;
        if self.cfg.hardware_power {
            batch.emit(Command::SystemSet {
                key: property::SYS_CODEC_POWER_PLANE_CTRL,
                value: &[1],
            })?;
        }
        if let Some(ubwc) = self.cfg.ubwc {
            batch.emit(Command::SystemSet {
                key: property::SYS_UBWC_CONFIG,
                value: &ubwc.words(),
            })?;
        }
        if !self.cfg.caches.is_empty() && !self.cached {
            batch.emit(Command::RegisterCache {
                handle: 1,
                entries: self.cfg.caches,
            })?;
            self.cached = true;
        }
        batch.commit(&self.regs);
        Ok(())
    }
    fn awaited<B: Barrier + ?Sized>(&mut self, h: &B, event: Event) -> Result<Option<()>> {
        if let Some(irq) = irq::take(&self.regs)?
            && irq.sources.contains(Sources::WATCHDOG)
        {
            return Err(Fault::Watchdog.into());
        }
        let Some(notice) = self.receive(h)? else {
            return Ok(None);
        };
        if notice.event == event {
            return Ok(Some(()));
        }
        match notice.event {
            Event::Version | Event::Idle | Event::Prepared => Ok(None),
            _ => Err(Fault::State.into()),
        }
    }
    async fn activate<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        resume: bool,
    ) -> Result<Identity> {
        let vote = self.cfg.policy.maximum()?;
        self.held
            .power(h, p, vote, self.cfg.bridges, self.cfg.timeouts.bridge)
            .await?;
        let product = read(&self.regs, r::VERSION)?;
        if self.cfg.product.is_some_and(|expected| expected != product) {
            return Err(Unsupported::Product(product).into());
        }
        self.accessible = true;
        self.regs.write(r::INTR_MASK, Sources::CODEC.0);
        self.held.firmware = true;
        let action = if resume {
            Firmware::Resume
        } else {
            Firmware::Boot
        };
        apply(p, Step::Processor(action)).await?;
        if !resume {
            self.version = None;
            self.identity = None;
            // Linux hfi_common.c: protect CP memory after the firmware
            // loader succeeds and before publishing queue addresses.
            if let Some(banks) = self.banks {
                apply(p, Step::Protect(banks.protection())).await?;
            }
            self.transport.initialize(h, self.cfg.trace);
        }
        let id = self.map_and_boot(h, product).await?;
        self.identity = Some(id);
        if !self.cfg.caches.is_empty() {
            self.held.cache = true;
            apply(p, Step::Cache(true)).await?;
        }
        if !resume {
            enter(h, &mut self.state, State::Initializing);
        }
        self.system_commands(h, resume)?;
        if !resume {
            wait::until(h, Wait::Init, self.cfg.timeouts.response, || {
                self.awaited(h, Event::Initialized).transpose()
            })
            .await??;
        }
        self.last = None;
        enter(h, &mut self.state, State::Running);
        Ok(id)
    }
    /// Acquire resources, authenticate via the provider and initialize
    /// OX. Failures unwind acquired resources. A cancelled operation must
    /// be followed by [`Self::stop`].
    pub async fn start<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<Identity> {
        if self.removed {
            return Err(Error::Gone);
        }
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        match self.activate(h, p, false).await {
            Ok(id) => Ok(id),
            Err(e) => {
                self.fail(h, e);
                self.halt(h, p).await.map_err(|err| self.fail(h, err))?;
                Err(e)
            }
        }
    }
    fn mask(&mut self) -> Result<()> {
        if self.accessible && !self.removed {
            self.regs.write(r::SOFT_EN, 0);
            self.regs.write(
                r::INTR_MASK,
                (Sources::CODEC | Sources::WATCHDOG | Sources::MESSAGE).0,
            );
            read(&self.regs, r::INTR_MASK)?;
        }
        self.accessible = false;
        Ok(())
    }
    async fn prepare<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        ready: bool,
    ) -> Result<()> {
        if !ready {
            let mut batch = self.transport.batch(h)?;
            batch.emit(Command::Collapse)?;
            batch.commit(&self.regs);
            wait::until(h, Wait::Collapse, self.cfg.timeouts.collapse, || {
                collapsed(&self.regs).transpose()
            })
            .await??;
        }
        self.mask()?;
        apply(p, Step::Processor(Firmware::Suspend)).await?;
        self.held.stop(p, false).await?;
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }
    /// Prepare software power collapse. Process pending responses first.
    /// If the CPU has not reached WFI this returns busy without a transition.
    /// Keep the shared region and every session allocation mapped.
    pub async fn suspend<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        self.running()?;
        if self.ping.is_some()
            || self
                .instances
                .iter()
                .flatten()
                .any(|i| i.pending.is_some() || i.input.state().pending() != 0)
        {
            return Err(Invalid::Busy.into());
        }
        if read(&self.regs, r::INTR_STATUS).map_err(|e| self.fail(h, e))? & Sources::WATCHDOG.0 != 0
        {
            return Err(self.fail(h, Fault::Watchdog.into()));
        }
        let status = read(&self.regs, r::CTRL_STATUS).map_err(|e| self.fail(h, e))?;
        let ready = status & r::PC_READY != 0;
        if !ready
            && (status & r::IDLE == 0
                || read(&self.regs, r::CPU_STATUS).map_err(|e| self.fail(h, e))? & r::WFI == 0)
        {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Suspending);
        self.prepare(h, p, ready).await.map_err(|e| self.fail(h, e))
    }
    /// Resume power without resetting queue positions or client leases.
    pub async fn resume<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<Identity> {
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Resuming);
        self.activate(h, p, true).await.map_err(|e| self.fail(h, e))
    }

    async fn release_cache<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let mut batch = self.transport.batch(h)?;
        batch.emit(Command::ReleaseCache(1))?;
        batch.commit(&self.regs);
        wait::until(h, Wait::Command, self.cfg.timeouts.response, || {
            self.awaited(h, Event::CacheReleased).transpose()
        })
        .await??;
        Ok(())
    }
    async fn halt<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        // Even a disappeared aperture needs the external DMA stop.
        let mask = self.mask();
        self.removed |= mask == Err(Error::Gone);
        self.held.stop(p, true).await?;
        self.cached = false;
        self.ping = None;
        self.accessible = false;
        for i in self.instances.iter_mut().flatten() {
            i.reset(h, Phase::Attached);
        }
        mask
    }
    /// Shut down the processor before revoking frame leases or releasing
    /// clocks. Also recovers a stuck or cancelled operation. If a provider
    /// fails, retry stop before reusing any memory.
    pub async fn stop<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        let release =
            self.cached
                && self.state == State::Running
                && self.ping.is_none()
                && self.instances.iter().flatten().all(|i| {
                    i.pending.is_none() && matches!(i.phase, Phase::Attached | Phase::Closed)
                });
        enter(h, &mut self.state, State::Stopping);
        let release_result = if release {
            self.release_cache(h).await
        } else {
            Ok(())
        };
        self.removed |= release_result == Err(Error::Gone);
        self.halt(h, p).await.map_err(|e| self.fail(h, e))?;
        if self.removed {
            return Err(self.fail(h, Error::Gone));
        }
        enter(h, &mut self.state, State::Stopped);
        if let Err(e) = release_result {
            self.last = Some(e);
        }
        release_result
    }
}
