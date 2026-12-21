//! Power, handoff, queue lifecycle and reset.
//! linux: sde_hw_rotator_reset and sde_hw_rotator_pre_pmevent.
use crate::{
    Capabilities, Config, Error, Fault, Invalid, Job, Limits, Mode, Queue, Reservation, Resources,
    Result, SLOTS, Vote, Wait,
    program::MASK,
    regs as r,
    vbif::{Bus, read},
};
use blit::{Client, Engine, Pool, Ticket};
use hw::dma::memory::{Memory, Unmapped};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Segment, Sleep, lifecycle::enter, wait};
use scm::display::Switch;

/// Bytes of private scratch required for software completion packets.
pub const SCRATCH: usize = SLOTS * 4;

/// Lifecycle of the rotator and its two clients.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No MMIO or resource effects.
    Attached,
    /// Initial resource acquisition and handoff.
    Starting,
    /// Reset asserted, outstanding DMA still owned by the device.
    Resetting,
    /// Waiting for clocks or outstanding transaction changes.
    Configuring,
    /// Able to submit and retire work.
    Running,
    /// Shutdown in progress, retry stop after cancellation.
    Stopping,
    /// Powered off and CPU ownership restored.
    Stopped,
    /// Recovery or stop required.
    Failed,
    /// MMIO disappeared, external isolation required.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Starting=>Handoff,Resetting=>Reset,Configuring=>Configured,
    Running=>Running,Stopping=>Reset,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Lane {
    pub(crate) issued: u16,
    pub(crate) retired: u16,
}
impl Lane {
    pub(crate) const fn count(self) -> u16 {
        self.issued.wrapping_sub(self.retired) & MASK
    }
    pub(crate) const fn next(self) -> u16 {
        (self.issued + 1) & MASK
    }
}

/// Owns one rotator, both queues and all associated mappings.
/// Use [Engine::buffers] for exclusive CPU access to idle buffers.
pub struct Controller<M, V, D, const N: usize, I = D, S = Unmapped> {
    pub(crate) mdss: M,
    pub(crate) bus: Bus<V>,
    pub(crate) cfg: Config,
    pub(crate) pool: Pool<I, N, SLOTS>,
    pub(crate) route: Option<Switch<S>>,
    pub(crate) scratch: Option<D>,
    pub(crate) cap: Option<Capabilities>,
    pub(crate) lanes: [Lane; 2],
    pub(crate) inline: bool,
    pub(crate) reservation: Reservation,
    state: State,
    resources: bool,
    owned: bool,
    scratch_active: bool,
}
impl<M, V, D, const N: usize, I: Memory, S> Engine<N> for Controller<M, V, D, N, I, S> {
    type Buffer = I;
    #[inline]
    fn buffers(&mut self) -> Client<'_, I, N> {
        self.pool.client()
    }
    #[inline]
    fn active(&self, ticket: Ticket) -> bool {
        self.pool.active(ticket)
    }
}
impl<M: Mmio, V: Mmio, D: DmaBuffer, const N: usize> Controller<M, V, D, N> {
    /// Attach real apertures and up to 64 disjoint 32-bit DMA mappings.
    /// Pre-counter register DMA requires a separate scratch allocation.
    /// There are no register or resource effects during construction.
    pub fn new(mdss: M, vbif: V, cfg: Config, buffers: [D; N], scratch: Option<D>) -> Result<Self> {
        Self::protected(mdss, vbif, cfg, buffers, scratch)
    }
}
impl<M: Mmio, V: Mmio, D: DmaBuffer, const N: usize, I: Memory> Controller<M, V, D, N, I> {
    /// Attach ordinary and protected CP_PIXEL mappings. Each job must
    /// stay in one domain. The caller assigns protected pages and maps
    /// them in the secure context bank before use.
    pub fn protected(
        mdss: M,
        vbif: V,
        cfg: Config,
        buffers: [I; N],
        scratch: Option<D>,
    ) -> Result<Self> {
        Self::bind(mdss, vbif, &cfg, buffers, scratch, None)
    }
    /// Return allocations after [Self::stop] or independent DMA isolation.
    pub fn into_buffers(self) -> ([I; N], Option<D>) {
        (self.pool.into_buffers(), self.scratch)
    }
}
impl<M: Mmio, V: Mmio, D: DmaBuffer, const N: usize, I: Memory, S: DmaBuffer>
    Controller<M, V, D, N, I, S>
{
    /// Bind secure camera storage. Provide a physical firmware
    /// descriptor and secure rotator SID. Each protected mapping must
    /// be one contiguous physical allocation below 4 GiB granted to
    /// CP_CAMERA_PREVIEW. The normal context still serves timestamps.
    pub fn camera(
        mdss: M,
        vbif: V,
        cfg: Config,
        buffers: [I; N],
        scratch: Option<D>,
        descriptor: S,
        sid: u32,
    ) -> Result<Self> {
        // The display descriptor and camera frames share physical
        // addressing. Ordinary IOVAs can have independent translations.
        let list = scm::memory::Region {
            base: descriptor.bus_addr().0,
            size: descriptor.len() as u64,
        };
        if buffers.iter().any(|d| {
            d.is_protected()
                && list.intersects(scm::memory::Region {
                    base: d.iova().0,
                    size: d.bytes() as u64,
                })
        }) {
            return Err(Invalid::Scratch.into());
        }
        let route = Switch::rotator(descriptor, sid).map_err(Fault::Security)?;
        Self::bind(mdss, vbif, &cfg, buffers, scratch, Some(route))
    }
    /// Return all camera allocations and the stream descriptor after
    /// [Self::stop_camera] or [Self::isolated_camera]. The switch owns
    /// the descriptor until [`scm::display::Phase::Attached`].
    pub fn into_camera_buffers(self) -> ([I; N], Option<D>, Option<Switch<S>>) {
        (self.pool.into_buffers(), self.scratch, self.route)
    }
    fn bind(
        mdss: M,
        vbif: V,
        cfg: &Config,
        buffers: [I; N],
        scratch: Option<D>,
        route: Option<Switch<S>>,
    ) -> Result<Self> {
        cfg.validate()?;
        // linux: sde_rotator_util.c sde_mdp_map_buffer. Direct physical
        // extents reaching the 4 GiB boundary cannot be used.
        if buffers.iter().any(|d| {
            d.is_protected()
                && (d.iova().0 == 0
                    || (route.is_some() && !crate::security::physical(d.iova().0, d.bytes())))
        }) {
            return Err(Invalid::Protection.into());
        }
        let pool = Pool::new(buffers, u64::from(u32::MAX)).map_err(Invalid::Buffer)?;
        if let Some(d) = &scratch {
            if d.len() < SCRATCH || !d.bus_addr().is_aligned(4) {
                return Err(Invalid::Scratch.into());
            }
            let s = Segment::new(
                d.bus_addr(),
                u32::try_from(d.len()).map_err(|_| Invalid::Scratch)?,
            );
            pool.check_disjoint(s).map_err(|_| Invalid::Scratch)?;
            if s.end() > 1 << 32 {
                return Err(Invalid::Scratch.into());
            }
        }
        Ok(Self {
            mdss,
            bus: Bus::new(vbif, cfg.interface, cfg.timeouts.halt),
            cfg: *cfg,
            pool,
            scratch,
            route,
            cap: None,
            lanes: [Lane::default(); 2],
            inline: false,
            reservation: Reservation::default(),
            state: State::Attached,
            resources: false,
            owned: false,
            scratch_active: false,
        })
    }
    /// Lifecycle stage including partially completed asynchronous steps.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Static policy for this controller.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Advertised capabilities once handoff has identified both cores.
    pub const fn capabilities(&self) -> Option<Capabilities> {
        self.cap
    }
    /// Last committed resource and bus policy.
    pub const fn reservation(&self) -> Reservation {
        self.reservation
    }
    /// Active slots, high queue in bits 0..7 and low in bits 8..15.
    pub const fn pending(&self) -> u16 {
        self.pool.pending() as u16
    }
    /// Lookup for recovery after a cancelled future.
    pub fn ticket(&self, slot: usize) -> Option<Ticket> {
        self.pool.ticket(slot)
    }
    /// Occupancy per priority, including completed but unretired work.
    pub fn depth(&self, q: Queue) -> u16 {
        self.lanes[q.index()].count()
    }
    pub(crate) fn running(&self) -> Result<Capabilities> {
        match self.state {
            State::Gone => Err(Error::Gone),
            State::Running => self.cap.ok_or_else(|| Invalid::State.into()),
            _ => Err(Invalid::State.into()),
        }
    }
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let state = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, state);
        e
    }
    pub(crate) fn status(&self, caps: Capabilities) -> Result<u32> {
        let m = &self.mdss;
        let status = read(m, r::ROTTOP_STATUS)?;
        if status & (1 << 8) != 0 {
            return Err(Fault::Status(status).into());
        }
        if read(m, r::SSPP_TPG_RGB_MAPPING)? != 0 {
            return Err(Fault::Reset.into());
        }
        if caps.ubwc() != 0 {
            let errors = read(m, r::SSPP_UBWC_ERROR_STATUS)? | read(m, r::WB_UBWC_ERROR_STATUS)?;
            if errors != 0 {
                return Err(Fault::Compression(errors).into());
            }
        }
        Ok(status)
    }
    pub(crate) async fn idle<H: Sleep + Diag + ?Sized>(&self, h: &H, reason: Wait) -> Result<()> {
        wait::until(h, reason, self.cfg.timeouts.frame, || {
            let top = match read(&self.mdss, r::ROTTOP_STATUS) {
                Ok(v) => v,
                Err(e) => return Some(Err(e)),
            };
            match read(&self.mdss, r::REGDMA_BLOCK_STATUS) {
                Err(e) => Some(Err(e)),
                Ok(v) if (top | v) & 1 == 0 => Some(Ok(())),
                Ok(_) => None,
            }
        })
        .await?
    }
    fn reclaim<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.pool.reset(b);
        self.lanes = [Lane::default(); 2];
        self.inline = false;
        if self.scratch_active {
            if let Some(d) = &self.scratch {
                d.sync_for_cpu(0, SCRATCH);
            }
            self.scratch_active = false;
        }
    }
    // Keep every buffer owned until reset has propagated and both XINs
    // have acknowledged the halt. Re-entering this path is idempotent.
    async fn reset<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        limits: Limits,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        let m = &self.mdss;
        let cap = self.cap.ok_or(Invalid::State)?;
        if read(m, r::ROTTOP_HW_VERSION)? != cap.top() || read(m, r::MDSS_HW_VERSION)? != cap.mdss()
        {
            return Err(Fault::Reset.into());
        }
        m.write(r::ROTTOP_INTR_EN, 0);
        m.write(r::REGDMA_INT_EN, 0);
        m.write(r::ROTTOP_SW_RESET_OVERRIDE, 1);
        h.fence(Fence::Full);
        wait::delay(h, self.cfg.timeouts.reset).await;
        let value = read(m, r::ROTTOP_OP_MODE)?;
        m.write(r::ROTTOP_OP_MODE, value & !0x33);
        m.write(r::ROTTOP_SW_RESET_OVERRIDE, 0);
        h.fence(Fence::Full);
        if read(m, r::ROTTOP_SW_RESET_OVERRIDE)? & 1 != 0 {
            return Err(Fault::Reset.into());
        }
        m.write(r::REGDMA_OP_MODE, 0);
        self.idle(h, Wait::Reset).await?;
        self.bus.drain(m, h, limits).await?;
        m.write(r::ROTTOP_INTR_CLEAR, 1);
        m.write(r::REGDMA_INT_CLEAR, r::INTERRUPTS);
        self.reclaim(h);
        Ok(())
    }
    fn enable<B: Barrier + ?Sized>(&mut self, h: &B, caps: Capabilities) -> Result<()> {
        let m = &self.mdss;
        m.write(r::SSPP_TPG_RGB_MAPPING, 0);
        m.write(r::SSPP_TPG_PATTERN_GEN_INIT_VAL, 0);
        m.write(r::SSPP_CREQ_LUT, 0);
        if self.cfg.mode == Mode::RegisterDma {
            if caps.counters() {
                m.write(r::ROT_CNTR, 0);
                m.write(r::ROT_CNTR.at(1, 4), 0);
            } else {
                let d = self.scratch.as_ref().ok_or(Invalid::Scratch)?;
                d.sync_for_device(0, SCRATCH);
                self.scratch_active = true;
            }
            m.write(r::REGDMA_INT_EN, r::INTERRUPTS);
            h.fence(Fence::DmaWrite);
            m.write(r::REGDMA_OP_MODE, 1);
            if read(m, r::REGDMA_OP_MODE)? & 1 == 0 {
                return Err(Fault::Reset.into());
            }
        }
        self.status(caps)?;
        self.bus.errors()
    }
    async fn acquire<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<Capabilities> {
        let vote = Vote {
            hz: self.cfg.performance.minimum_hz,
            bytes: self.cfg.performance.minimum_bytes,
        };
        self.resources = true;
        p.set(h, vote).await.map_err(Fault::Vote)?;
        let caps = Capabilities::detect(
            read(&self.mdss, r::MDSS_HW_VERSION)?,
            read(&self.mdss, r::ROTTOP_HW_VERSION)?,
        )?;
        if !caps.counters() && self.cfg.mode == Mode::RegisterDma && self.scratch.is_none() {
            return Err(Invalid::Scratch.into());
        }
        self.reservation = Reservation::calculate(caps, &self.cfg, &[])?;
        self.idle(h, Wait::Idle).await?;
        self.cap = Some(caps);
        self.bus.configure(&self.mdss)?;
        self.owned = true;
        self.reset(h, self.reservation.limits).await?;
        self.enable(h, caps)?;
        Ok(caps)
    }
    /// Vote the idle floor, probe both identities and quiesce inherited
    /// state. A failed or interrupted start can be unwound with [Self::stop].
    pub async fn start<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<Capabilities> {
        match self.state {
            State::Attached | State::Stopped => (),
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        enter(h, &mut self.state, State::Starting);
        let caps = self.acquire(h, p).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(caps)
    }
    /// Retune only with both queues drained. Each element is one active
    /// stream, independent of its in-flight queue depth.
    pub async fn reserve<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        streams: &[Job],
    ) -> Result<Reservation> {
        let caps = self.running()?;
        if self.pending() != 0 {
            return Err(Invalid::Busy.into());
        }
        self.check_route()?;
        let next = Reservation::calculate(caps, &self.cfg, streams)?;
        if next == self.reservation {
            return Ok(next);
        }
        enter(h, &mut self.state, State::Configuring);
        self.idle(h, Wait::Idle)
            .await
            .map_err(|e| self.fail(h, e))?;
        if next.vote != self.reservation.vote {
            p.set(h, next.vote)
                .await
                .map_err(|e| self.fail(h, Fault::Vote(e).into()))?;
        }
        if next.limits != self.reservation.limits {
            self.bus
                .drain(&self.mdss, h, next.limits)
                .await
                .map_err(|e| self.fail(h, e))?;
        }
        self.reservation = next;
        enter(h, &mut self.state, State::Running);
        Ok(next)
    }
    /// Cancel all pending work. Only a successful return releases the
    /// affected buffers for reuse. Previous resource policy is replayed.
    pub async fn recover<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if !self.owned {
            return Err(Invalid::State.into());
        }
        let caps = self.cap.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Configuring);
        p.set(h, self.reservation.vote)
            .await
            .map_err(|e| self.fail(h, Fault::Vote(e).into()))?;
        self.bus
            .configure(&self.mdss)
            .map_err(|e| self.fail(h, e))?;
        self.reset(h, self.reservation.limits)
            .await
            .map_err(|e| self.fail(h, e))?;
        self.enable(h, caps).map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Abort work, drain VBIF, restore the parent fields and release power.
    /// Calls after partial shutdown resume at the first unfinished phase.
    pub async fn stop<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        self.require_attached()?;
        self.quiesce(h).await?;
        self.shutdown(h, p).await
    }
    pub(crate) async fn quiesce<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.owned {
            self.reset(h, Limits::default())
                .await
                .map_err(|e| self.fail(h, e))?;
            self.owned = false;
        }
        enter(h, &mut self.state, State::Stopping);
        Ok(())
    }
    pub(crate) async fn shutdown<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        self.bus.restore(&self.mdss).map_err(|e| self.fail(h, e))?;
        if self.resources {
            p.set(h, Vote::OFF)
                .await
                .map_err(|e| self.fail(h, Fault::Vote(e).into()))?;
            self.resources = false;
        }
        self.reservation = Reservation::default();
        self.cap = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Last-resort cleanup after removal. The caller must independently
    /// stop all bus transactions and isolate DMA before invoking this.
    /// No register access occurs and this instance cannot restart.
    pub async fn isolated<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
    ) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        self.require_attached()?;
        self.reclaim(h);
        if self.resources {
            p.set(h, Vote::OFF).await.map_err(Fault::Vote)?;
            self.resources = false;
        }
        self.owned = false;
        self.reservation = Reservation::default();
        Ok(())
    }
}
