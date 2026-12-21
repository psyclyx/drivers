//! CQHCI enable, halt and error recovery. Linux `__cqhci_enable`,
//! `sdhci_msm_cqe_enable`, `cqhci_recovery_start`, `mmc_cqe_recovery`
//! and `cqhci_recovery_finish`.

mod maintenance;
use super::{Queue, Resources, State, ice, ice_error, read, regs as r};
use crate::card::{CardKind, mmc, ops};
use crate::msm::Action;
use crate::regs as hc;
use crate::wire::{
    adma,
    cmd::{Command, RespType, opcode},
    cqhci as desc,
    ext_csd::field,
};
use crate::{Error, Fault, HostCaps, Invalid, ResetReason, Result, Unsupported, Wait};
use core::time::Duration;
use hw::{Barrier, DmaBuffer, Fence, Field, Hal, Mmio, ignore, lifecycle, wait};

impl<M: Mmio, D: DmaBuffer, R: Resources, Q: Mmio> Queue<M, D, R, Q> {
    fn validate(&self) -> Result<Option<ice::Profile>> {
        let host = &self.parts.host;
        if host.is_dead() {
            return Err(Error::Gone);
        }
        if host.state() != crate::State::Up || host.in_flight() {
            return Err(Invalid::Busy.into());
        }
        host.require_active()?;
        if host.partition_pending() {
            return Err(Invalid::PartitionState.into());
        }
        if !host.info().use_adma
            || !host.info().host_caps.contains(HostCaps::CQE)
            || host.platform().revision() & 0xff < 0x6b
            || self.depth < 3
            || !self
                .parts
                .card
                .ext_csd
                .as_ref()
                .is_some_and(|e| e.cmdq_support && e.cmdq_depth >= self.depth)
            || self.parts.card.kind != CardKind::Mmc
            || !self.parts.card.blockaddr
        {
            return Err(Unsupported::CommandQueue.into());
        }
        if !(1..=hc::MAX_SEGS).contains(&usize::from(self.cfg.per_tag)) {
            return Err(Invalid::QueueCapacity.into());
        }
        let m = &self.parts.table;
        let need = self.layout.bytes();
        if m.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: m.len(),
            }
            .into());
        }
        if !m.bus_addr().0.is_multiple_of(desc::ALIGN) {
            return Err(Invalid::BufferMisaligned { align: desc::ALIGN }.into());
        }
        adma::check_range(m.bus_addr(), need as u64, host.info().dma64)?;
        let q = &self.parts.mmio;
        if (read(q, r::VER)? >> 8) & 15 != 1 {
            return Err(Unsupported::CommandQueue.into());
        }
        if read(q, r::CFG)? & r::ENABLE != 0 {
            return Err(Invalid::Busy.into());
        }
        if self.parts.ice.is_none() {
            return Ok(None);
        }
        if read(q, r::CAP)? & r::CS == 0 {
            return Err(Unsupported::Crypto.into());
        }
        ice::Profile::discover(q).map(Some).map_err(ice_error)
    }

    // Linux setup_trans_desc. Each data slot links to a private transfer
    // array. The direct command has an invalid, terminating link.
    fn init_list<B: Barrier>(&mut self, h: &B) {
        let l = self.layout;
        let m = &mut self.parts.table;
        for tag in 0..=desc::DIRECT {
            let off = l.task_offset(tag);
            m.write_bytes(off, &[0; 32][..l.stride()]);
            let link = off + l.task();
            if tag == desc::DIRECT {
                m.write_u32_le(link, desc::DIRECT_LINK);
            } else {
                let addr = m.bus_addr().0 + l.data_offset(tag) as u64;
                m.write_u32_le(link, desc::LINK);
                m.write_u32_le(link + 4, addr as u32);
                if l.adma().is_64() {
                    m.write_u32_le(link + 8, (addr >> 32) as u32);
                }
            }
        }
        m.sync_for_device(0, l.list());
        h.fence(Fence::DmaWrite);
    }

    async fn switch<H: Hal>(&mut self, h: &H, on: bool) -> Result<()> {
        let card = &self.parts.card;
        let ext = card.ext_csd.as_ref().ok_or(Unsupported::CommandQueue)?;
        // Once CMD6 goes out the response can be lost. Roll back even
        // if the acknowledgement never arrives.
        if on {
            self.card_enabled = true;
        }
        mmc::switch(
            &mut self.parts.host,
            h,
            card,
            field::CMDQ_MODE_EN,
            u8::from(on),
            ext.generic_cmd6_time_ms,
            None,
        )
        .await?;
        self.card_enabled = on;
        Ok(())
    }

    fn irqs(&self, mask: u32) {
        self.parts.mmio.write(r::ISTE, mask);
        self.parts.mmio.write(r::ISGE, mask);
    }

    fn clear_status(&self) {
        let q = &self.parts.mmio;
        q.write(r::IS, r::IRQS | r::HAC | r::TCL);
        q.write(r::TCN, u32::MAX);
        self.parts
            .host
            .regs
            .write(hc::INT_STATUS, hc::IntStatus(r::HOST_IRQS | 1));
    }

    async fn set_halt<H: Hal>(&mut self, h: &H, halted: bool) -> Result<()> {
        let q = &self.parts.mmio;
        self.irqs(if halted { r::HAC } else { 0 });
        q.write(r::CTL, if halted { r::HALT } else { 0 });
        wait::bit(
            h,
            Wait::QueueHalt { halted },
            q,
            r::CTL,
            Field::bit(0),
            halted,
            self.cfg.timeouts.halt,
        )
        .await?;
        self.irqs(0);
        if halted {
            q.write(r::IS, r::HAC);
            self.parts.host.set_default_irqs();
        } else {
            let host = &mut self.parts.host;
            host.config_dma();
            host.regs.write(
                hc::BLOCK_SIZE,
                hc::BlockSize::make(host.cfg.sdma_boundary, 512),
            );
            host.regs.write(hc::TIMEOUT_CONTROL, 0xf);
            host.ier = r::HOST_IRQS | (host.ier & (1 << 12));
            host.write_ier();
            h.fence(Fence::Full);
            self.irqs(r::IRQS);
            read(q, r::CFG)?;
        }
        Ok(())
    }

    async fn enable<H: Hal>(&mut self, h: &H) -> Result<()> {
        let q = &self.parts.mmio;
        let vendor = read(q, r::VENDOR_CFG1)?;
        q.write(
            r::VENDOR_CFG1,
            (vendor & !r::SEND_STATUS_TRIGGER) | r::DIS_RST_ON_CQ_EN,
        );
        let mask = r::DCMD | r::TASK_128 | r::ICE_ENABLE | r::ENABLE;
        let cfg = (read(q, r::CFG)? & !mask)
            | r::DCMD
            | if self.profile.is_some() {
                r::TASK_128 | r::ICE_ENABLE
            } else {
                0
            };
        q.write(r::CFG, cfg);
        let addr = self.parts.table.bus_addr().0;
        q.write(r::TDLBA, addr as u32);
        q.write(r::TDLBAU, (addr >> 32) as u32);
        q.write(r::SSC2, u32::from(self.parts.card.rca));
        self.irqs(0);
        self.clear_status();
        q.write(r::CFG, cfg | r::ENABLE);
        if read(q, r::CFG)? & mask != (cfg | r::ENABLE) & mask {
            return Err(Fault::QueueConfig.into());
        }
        self.set_halt(h, false).await
    }

    fn disable(&mut self) -> Result<()> {
        let q = &self.parts.mmio;
        let cfg = read(q, r::CFG)?;
        self.irqs(0);
        q.write(r::CFG, cfg & !(r::ENABLE | r::ICE_ENABLE));
        self.clear_status();
        self.parts.host.set_default_irqs();
        if read(q, r::CFG)? & r::ENABLE != 0 {
            return Err(Fault::QueueConfig.into());
        }
        Ok(())
    }

    /// Enter command queue mode. First validate all resources and detect
    /// the host revision. The card and ordinary SDHCI requests must be
    /// idle. A failed start rolls back or leaves a retryable `stop`.
    pub async fn start<H: Hal>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Disabled {
            return Err(Invalid::QueueState.into());
        }
        let profile = match self.validate() {
            Ok(p) => p,
            Err(Error::Gone) => return self.fail(Err(Error::Gone)),
            Err(e) => return Err(e),
        };
        self.state = State::Recovery;
        let result = self.configure(h, profile).await;
        if let Err(e) = self.fail(result) {
            let cleanup = self.stop(h).await;
            if self.state == State::Gone {
                return Err(Error::Gone);
            }
            ignore(h, Wait::QueueCleanup, cleanup);
            return Err(e);
        }
        lifecycle::enter(h, &mut self.state, State::Running);
        Ok(())
    }

    async fn configure<H: Hal>(&mut self, h: &H, profile: Option<ice::Profile>) -> Result<()> {
        self.slots.reset();
        self.init_list(h);
        if let (Some(engine), Some(p)) = (&mut self.parts.ice, profile) {
            engine.start(h).await.map_err(ice_error)?;
            self.parts
                .host
                .platform
                .resources
                .apply(Action::Ice(Some(p)))
                .await?;
            self.profile = Some(p);
        }
        self.switch(h, true).await?;
        self.enable(h).await
    }

    /// Halt an idle queue while preserving the task list and keyslots.
    pub async fn halt<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if self.active != 0 {
            return Err(Invalid::Busy.into());
        }
        self.state = State::Recovery;
        let result = self.set_halt(h, true).await;
        self.fail(result)?;
        lifecycle::enter(h, &mut self.state, State::Halted);
        Ok(())
    }

    /// Release a retained halt. A power loss requires a fresh attach.
    pub async fn resume<H: Hal>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Halted {
            return Err(Invalid::QueueState.into());
        }
        self.state = State::Recovery;
        let result = self.set_halt(h, false).await;
        self.fail(result)?;
        lifecycle::enter(h, &mut self.state, State::Running);
        Ok(())
    }

    async fn revoke(&mut self) -> Result<()> {
        if self.profile.is_some() {
            self.parts
                .host
                .platform
                .resources
                .apply(Action::Ice(None))
                .await?;
            self.slots.reset();
            self.profile = None;
        }
        Ok(())
    }

    async fn shutdown<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.disable()?;
        if self.card_enabled {
            self.switch(h, false).await?;
        }
        self.revoke().await?;
        if let Some(engine) = &mut self.parts.ice {
            engine.stop(h).map_err(ice_error)?;
        }
        Ok(())
    }

    /// Drain all tags before stopping. Disconnect the card from command
    /// queue mode, mask the engine and release external slots. On removal
    /// only slot revocation remains possible, with no further MMIO.
    pub async fn stop<H: Hal>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Disabled {
            return Ok(());
        }
        if self.state == State::Gone {
            return self.revoke().await;
        }
        if self.active != 0 {
            return Err(Invalid::Busy.into());
        }
        if self.state == State::Running {
            self.halt(h).await?;
        }
        self.state = State::Recovery;
        let result = self.shutdown(h).await;
        self.fail(result)?;
        lifecycle::enter(h, &mut self.state, State::Disabled);
        Ok(())
    }

    async fn discard<H: Hal>(&mut self, h: &H) -> Result<()> {
        let timeout = self.cfg.timeouts.recovery_ms;
        let host = &mut self.parts.host;
        let retries = host.config().retries.cmd;
        let stop =
            Command::new(opcode::STOP_TRANSMISSION, 0, RespType::R1b).with_busy_timeout(timeout);
        let result = ops::cmd(host, h, stop, retries).await;
        if matches!(result, Err(Error::Gone)) {
            return Err(Error::Gone);
        }
        // CMD12 may be rejected if there is no ongoing data transfer.
        ignore(h, Wait::QueueStop, result);
        ops::poll_dat0(host, h, Duration::from_millis(u64::from(timeout))).await?;
        let discard =
            Command::new(opcode::CMDQ_TASK_MGMT, 1, RespType::R1b).with_busy_timeout(timeout);
        let status = ops::cmd(host, h, discard, retries).await?.card_status();
        if status.errors() != 0 {
            return Err(Fault::CardStatus(status).into());
        }
        Ok(())
    }

    async fn reset<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.set_halt(h, true).await?;
        self.parts
            .host
            .reset_for(h, ResetReason::RequestError)
            .await?;
        self.discard(h).await?;
        let q = &self.parts.mmio;
        self.irqs(r::TCL);
        q.write(r::CTL, r::HALT | r::CLEAR_ALL_TASKS);
        wait::bit(
            h,
            Wait::QueueClear,
            q,
            r::CTL,
            Field::bit(8),
            false,
            self.cfg.timeouts.clear,
        )
        .await?;
        self.disable()?;
        self.slots.reset();
        if let Some(p) = self.profile {
            self.parts
                .host
                .platform
                .resources
                .apply(Action::Ice(Some(p)))
                .await?;
        }
        self.enable(h).await
    }

    /// Abort pending tasks and resume command queueing. Returns the mask
    /// of failed tags for the caller to retire. An error leaves their
    /// ownership unchanged. Contents of any partial writes are unknown.
    pub async fn recover<H: Hal>(&mut self, h: &H) -> Result<u32> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if !self.card_enabled
            || self.active == 0
            || !matches!(self.state, State::Running | State::Recovery)
        {
            return Err(Invalid::QueueState.into());
        }
        self.state = State::Recovery;
        let result = self.reset(h).await;
        self.fail(result)?;
        h.fence(Fence::DmaRead);
        self.reads = 0;
        let failed = core::mem::take(&mut self.active);
        lifecycle::enter(h, &mut self.state, State::Running);
        Ok(failed)
    }

    /// Last resort if HALT or discard cannot quiesce the queue. Requires
    /// exclusive ownership of the SDCC reset and supply. Power the card
    /// down and reset the entire host. Returns failed tags only after a
    /// reset with queue DMA disabled. On success the old card description
    /// is blank and the caller must take the parts and run MMC attach again.
    pub async fn reset_core<H: Hal>(&mut self, h: &H) -> Result<u32> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Recovery {
            return Err(Invalid::QueueState.into());
        }
        self.card_enabled = false;
        let result = self.power_cycle(h).await;
        self.fail(result)?;
        h.fence(Fence::DmaRead);
        self.parts.card = crate::card::Card::blank(CardKind::Mmc, 0);
        self.depth = 0;
        self.reads = 0;
        let failed = core::mem::take(&mut self.active);
        lifecycle::enter(h, &mut self.state, State::Disabled);
        Ok(failed)
    }

    async fn power_cycle<H: Hal>(&mut self, h: &H) -> Result<()> {
        self.irqs(0);
        self.parts.host.reset_core(h).await?;
        if read(&self.parts.mmio, r::CFG)? & r::ENABLE != 0 {
            return Err(Fault::QueueConfig.into());
        }
        self.revoke().await?;
        if let Some(engine) = &mut self.parts.ice {
            engine.stop(h).map_err(ice_error)?;
        }
        Ok(())
    }
}
