//! Protected display transitions. On this revision secure camera and UI
//! use direct translation while the ordinary bank remains attached.
//! linux: sde_crtc.c _sde_drm_fb_sec_dir_trans, _sde_drm_fb_transactions,
//! sde_kms.c _sde_kms_secure_ctrl and _sde_kms_sui_misr_ctrl.
use super::{Controller, State, Tap};
use crate::{
    Color, Domain, Fault, Fill, Frame, Invalid, Result, Wait,
    color::{Histogram, Profile},
    read,
    regs::{INTF_TEAR_AUTOREFRESH_CONFIG, MDP_CLK_CTRL, VBIF_XIN_HALT_CTRL0, VBIF_XIN_HALT_CTRL1},
    security::{Content, DENIED, UI_STAGE},
    update,
};
use hw::{
    Barrier, DmaBuffer, Fence, Field, Hal, Mmio, dma::memory::Memory, lifecycle::enter, wait,
};
use scm::{
    Scm,
    display::{Bank, Phase, Purpose, Switch},
    memory::Region,
};

/// VIG0 and two other VBIF clients are blocked during trusted UI.
/// DMA0 (XIN 1) remains available. linux: sde_hw_catalog.c
/// _sde_hardware_pre_caps for SDE 6.6.
const BLOCKED_XIN: u32 = 0xc01;
pub(super) struct Direct<D> {
    route: Switch<D>,
    descriptor: Region,
}
impl<M: Mmio, V: Mmio, D: DmaBuffer> Controller<M, V, D> {
    /// Bind a physical SD_CTRL descriptor and one to twelve secure
    /// stream masks. Keep QTEE registration and both context banks
    /// valid across transitions. This constructor performs no I/O.
    pub fn with_streams(
        mdss: M,
        vbif: V,
        cfg: crate::Config,
        scratch: D,
        masks: &[u32],
    ) -> Result<Self> {
        let descriptor = Region {
            base: scratch.bus_addr().0,
            size: scratch.len() as u64,
        };
        descriptor.end().ok_or(DENIED)?;
        let route = Switch::display(scratch, masks).map_err(|_| DENIED)?;
        Self::bind(mdss, vbif, cfg, Some(Direct { route, descriptor }))
    }
    /// Recover registers and the optional stream switch after shutdown.
    /// [`Switch::into_buffer`] releases descriptor storage once the secure
    /// context bank is attached.
    #[must_use]
    pub fn into_buffers(self) -> (M, V, Option<Switch<D>>) {
        (self.m, self.vbif, self.direct.map(|d| d.route))
    }
    /// Current hardware routing or `None` without direct translation.
    #[must_use]
    pub fn stream_phase(&self) -> Option<Phase> {
        self.direct.as_ref().map(|d| d.route.phase())
    }
    /// The UI interlock also covers an incomplete VBIF halt or restore.
    #[must_use]
    pub const fn ui_guarded(&self) -> bool {
        self.held.is_some()
    }

    pub(super) fn attached(&self) -> bool {
        self.held.is_none() && matches!(self.stream_phase(), None | Some(Phase::Attached))
    }
    /// Prevent capture of old or new protected pixels until their last
    /// live frame is replaced and any direct session has ended.
    pub(super) fn sensitive(&self) -> bool {
        !self.attached() || self.current.sensitive() || self.pending.is_some_and(Content::sensitive)
    }

    /// Validate the complete storage table and publish a protected frame.
    /// Every component, including ordinary overlays, must be covered by
    /// exactly one entry. Supply ordinary and protected allocations in a
    /// [`hw::dma::memory::Allocation`] array or only device-only leases.
    /// The caller maintains the mappings and grants through replacement
    /// or drain, and performs cache maintenance for ordinary overlays.
    #[inline]
    pub fn submit_protected(
        &mut self,
        h: &impl Barrier,
        frame: &Frame<'_>,
        domain: Domain,
        storage: &[impl Memory],
        profile: Option<&Profile<'_>>,
    ) -> Result<()> {
        if !domain.permitted(self.stream_phase(), self.held.is_some()) {
            return Err(DENIED);
        }
        if let Some(p) = profile {
            p.validate()?;
        }
        let descriptor = self.direct.as_ref().map(|d| d.descriptor);
        let content = Content::classify(frame, storage, domain, descriptor)?;
        self.submit_inner(h, frame, profile, content)
    }

    /// Submit protected layers and await the first transfer boundary.
    pub async fn commit_protected(
        &mut self,
        h: &impl Hal,
        frame: &Frame<'_>,
        domain: Domain,
        storage: &[impl Memory],
        profile: Option<&Profile<'_>>,
    ) -> Result<()> {
        self.submit_protected(h, frame, domain, storage, profile)?;
        self.finish(h).await
    }

    // The previous dim layer is required on entry to secure UI. Video
    // mode additionally requires an empty plane set at the transition.
    // Keep a transition blank identifiable after cancellation.
    async fn blank(&mut self, h: &impl Hal) -> Result<()> {
        if self.pending == Some(Content::Blank) {
            return self.finish(h).await;
        }
        if self.current == Content::Blank && !self.pending() {
            return Ok(());
        }
        let fill = Fill {
            stage: UI_STAGE,
            rect: self.timing.bounds,
            color: Color::BLACK,
            exterior: false,
        };
        let frame = Frame {
            planes: &[],
            fills: &[fill],
            border: Color::BLACK,
        };
        self.submit_inner(h, &frame, None, Content::Blank)?;
        self.finish(h).await
    }

    // linux: sde_vbif_halt_xin_mask and sde_plane_secure_ctrl_xin_client.
    // Preserve pre-existing halt requests, including after cancellation.
    async fn start_ui(&mut self, h: &impl Hal) -> Result<()> {
        let saved = read(&self.vbif, VBIF_XIN_HALT_CTRL0)? & BLOCKED_XIN;
        self.held = Some(saved);
        self.misr(h, Tap::Interface, 0);
        self.misr(h, Tap::Mixer, 1);
        let mut remaining = BLOCKED_XIN;
        while remaining != 0 {
            let id = remaining.trailing_zeros();
            remaining &= remaining - 1;
            let bit = 1u32 << id;
            if saved & bit == 0 {
                update(&self.vbif, VBIF_XIN_HALT_CTRL0, bit, bit)?;
                h.fence(Fence::Full);
            }
            wait::bit(
                h,
                Wait::Halt,
                &self.vbif,
                VBIF_XIN_HALT_CTRL1,
                Field::<u32>::bit(16 + id),
                true,
                self.cfg.timeouts.halt,
            )
            .await?;
        }
        let old = read(&self.m, MDP_CLK_CTRL)?;
        self.m.write(MDP_CLK_CTRL, old | (1 << 8));
        let r = Self::remap(&dsi::handoff::Setup::Program(&self.vbif), 0x70);
        self.m.write(MDP_CLK_CTRL, old);
        h.fence(Fence::Full);
        r
    }
    fn end_ui(&mut self, h: &impl Barrier) -> Result<()> {
        if let Some(saved) = self.held {
            update(&self.vbif, VBIF_XIN_HALT_CTRL0, BLOCKED_XIN, saved)?;
            h.fence(Fence::Full);
            self.misr(h, Tap::Mixer, 0);
            self.revision()?;
            self.held = None;
        }
        Ok(())
    }

    /// Switch the secure bank to physical camera preview or UI. The
    /// controller inserts an opaque dim-only frame before UI and when
    /// retiring protected video. Quiesce other users of the shared XIN
    /// clients before UI entry. On interruption use [Self::leave_direct].
    pub async fn enter_direct(
        &mut self,
        h: &impl Hal,
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
        purpose: Purpose,
    ) -> Result<()> {
        if self.stream_phase() != Some(Phase::Attached) || self.held.is_some() {
            return Err(DENIED);
        }
        if self.pending == Some(Content::Blank) {
            self.finish(h).await?;
        }
        self.available()?;
        if self.cfg.tear.is_some() && read(&self.m, INTF_TEAR_AUTOREFRESH_CONFIG)? >> 31 != 0 {
            return Err(Invalid::Busy.into());
        }
        if purpose == Purpose::Ui || self.current.sensitive() {
            self.blank(h).await?;
        }
        if purpose == Purpose::Ui
            && let Err(e) = self.start_ui(h).await
        {
            if e != crate::Error::Gone {
                self.end_ui(h)?;
            }
            return Err(e);
        }
        h.fence(Fence::Full);
        let result = self
            .direct
            .as_mut()
            .ok_or(DENIED)?
            .route
            .enter(h, s, bank, purpose)
            .await;
        if result.is_err() && self.stream_phase() == Some(Phase::Attached) {
            self.end_ui(h)?;
        }
        result.map_err(|e| Fault::Security(e).into())
    }

    /// Remove active direct fetches with a dim-only commit, restore
    /// CP_PIXEL and reattach the secure bank. Release UI interlocks
    /// last. On interruption call again with the same providers.
    pub async fn leave_direct(
        &mut self,
        h: &impl Hal,
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        if self.pending == Some(Content::Blank) {
            self.finish(h).await?;
        }
        if self.attached() {
            return Ok(());
        }
        self.available()?;
        if self.current.sensitive() {
            self.blank(h).await?;
        }
        h.fence(Fence::Full);
        self.direct
            .as_mut()
            .ok_or(DENIED)?
            .route
            .release(h, s, bank)
            .await
            .map_err(Fault::Security)?;
        self.end_ui(h)
    }

    /// Complete outstanding scanout, restore the secure context and stop.
    /// Keep power and clocks until all three operations have completed.
    pub async fn stop_direct(
        &mut self,
        h: &impl Hal,
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        if self.pending() {
            self.finish(h).await?;
        }
        self.leave_direct(h, s, bank).await?;
        self.stop(h).await
    }

    /// Recovery after independent reset and DMA isolation. The caller
    /// must ensure both bus and display are quiescent and have lost their
    /// register state. Restore the firmware route without accessing MMIO.
    pub async fn isolated(
        &mut self,
        h: &impl Hal,
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        h.fence(Fence::Full);
        if let Some(d) = &mut self.direct {
            d.route.release(h, s, bank).await.map_err(Fault::Security)?;
        }
        self.held = None;
        self.current = Content::Ordinary;
        self.pending = None;
        self.histogram = Histogram::Disabled;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
