//! Secure bank handoff for physical camera buffers.
//! linux: sde_rotator_core.c sde_rotator_secure_session_ctrl.
//! CP_PIXEL overlays use the attached secure bank and need no switch.
use crate::{Controller, Fault, Invalid, Resources, Result, State, Wait};
use hw::{DmaBuffer, Fence, Hal, Mmio, dma::memory::Memory};
use scm::{
    Scm,
    display::{Bank, Phase, Purpose, Switch},
};

pub(crate) const fn physical(start: u64, bytes: usize) -> bool {
    start != 0 && bytes != 0 && start < (1u64 << 32) && (bytes as u64) < (1u64 << 32) - start
}

/// Reject a downgrade in either direction, and never use a camera
/// physical address as a protected video IOVA.
#[inline]
pub(crate) fn domain(route: Option<Phase>, read: bool, write: bool) -> Result<bool> {
    let allowed = match route {
        None => true,
        Some(Phase::Attached) => !read,
        Some(Phase::Active(Purpose::Camera)) => read,
        Some(_) => false,
    };
    if read != write || !allowed {
        return Err(Invalid::Protection.into());
    }
    Ok(read)
}

impl<M: Mmio, V: Mmio, D: DmaBuffer, const N: usize, I: Memory, S: DmaBuffer>
    Controller<M, V, D, N, I, S>
{
    /// A pending bank change blocks submissions until recovery.
    /// Ordinary and CP_PIXEL controllers have no switch.
    pub fn camera_phase(&self) -> Option<Phase> {
        self.route.as_ref().map(Switch::phase)
    }
    pub(crate) fn require_attached(&self) -> Result<()> {
        match self.camera_phase() {
            None | Some(Phase::Attached) => Ok(()),
            _ => Err(Invalid::Protection.into()),
        }
    }
    pub(crate) fn check_route(&self) -> Result<()> {
        match self.camera_phase() {
            None | Some(Phase::Attached | Phase::Active(Purpose::Camera)) => Ok(()),
            _ => Err(Invalid::Protection.into()),
        }
    }
    async fn drained(&mut self, h: &(impl Hal + ?Sized)) -> Result<&mut Switch<S>> {
        self.running()?;
        if self.pending() != 0 {
            return Err(Invalid::Busy.into());
        }
        if self.route.is_none() {
            return Err(Invalid::Protection.into());
        }
        self.idle(h, Wait::Idle)
            .await
            .map_err(|e| self.fail(h, e))?;
        h.fence(Fence::Full);
        self.route
            .as_mut()
            .ok_or_else(|| Invalid::Protection.into())
    }
    /// Require idle queues and route secure traffic to CP_CAMERA_PREVIEW.
    /// On cancellation or error call [Self::leave_camera] or
    /// [Self::stop_camera] before retrying.
    pub async fn enter_camera(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        self.drained(h)
            .await?
            .enter(h, s, bank, Purpose::Camera)
            .await
            .map_err(|e| Fault::Security(e).into())
    }
    /// Return idle queues to the attached secure bank. Protected
    /// camera storage cannot be submitted while this bank is attached.
    pub async fn leave_camera(
        &mut self,
        h: &(impl Hal + ?Sized),
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        self.drained(h)
            .await?
            .release(h, s, bank)
            .await
            .map_err(|e| Fault::Security(e).into())
    }
    /// Drain or abort DMA before switching back to CP_PIXEL. Keep
    /// clocks and bandwidth until the secure bank has been reattached.
    /// Retry after an interrupted transition or provider failure.
    pub async fn stop_camera(
        &mut self,
        h: &(impl Hal + ?Sized),
        p: &mut impl Resources,
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        self.quiesce(h).await?;
        if let Some(route) = &mut self.route {
            route.release(h, s, bank).await.map_err(Fault::Security)?;
        }
        self.shutdown(h, p).await
    }
    /// Release a removed camera session after independent DMA isolation.
    /// No register access. A failed switch leaves power held for retry.
    pub async fn isolated_camera(
        &mut self,
        h: &(impl Hal + ?Sized),
        p: &mut impl Resources,
        s: &mut (impl Scm + ?Sized),
        bank: &mut (impl Bank + ?Sized),
    ) -> Result<()> {
        if self.state() != State::Gone {
            return Err(Invalid::State.into());
        }
        if let Some(route) = &mut self.route {
            route.release(h, s, bank).await.map_err(Fault::Security)?;
        }
        self.isolated(h, p).await
    }
}
