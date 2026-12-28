//! Integration of platform UFSHCI blocks into the common controller.
//!
//! The PHY follows the lifetime of the *link*. In particular, a new HCE
//! attempt, a link retry and a reset from error recovery must go through
//! exactly the same sequence as first probe. The generic parameter on
//! [`Controller`] holds this state. PCI uses the zero-size [`Standard`].
//! None of these operations run on the request path.

use crate::{Error, regs as hci};
use core::future::{Future, ready};
use hw::{Diag, Mmio, Reg, Sleep};

use crate::wire::uic::{PaLayerAttr, attr, is_fast, pwr_mode};
use crate::{Controller, DevQuirks, Fault, Invalid, Result, Unsupported};

/// No platform registers (standard HCI and the PCI variants).
#[derive(Debug, Clone, Copy)]
pub struct Standard;

/// M-PHY high-speed series. These are the PA_HSSeries encodings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Series {
    /// Rate A.
    A = 1,
    /// Rate B.
    B = 2,
}

/// Local constraints on a symmetric M-PHY link. A local gear or lane
/// limit can only reduce the device's advertised values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Maximum number of simultaneously active lanes in each direction.
    pub lanes: u8,
    /// Highest high-speed gear that the PHY and clock tree can sustain.
    pub hs_gear: u8,
    /// Series selected when calibrating the PHY.
    pub series: Series,
}

impl Limits {
    pub(crate) fn validate(self, max_gear: u8) -> Result<()> {
        if !(1..=2).contains(&self.lanes) || !(1..=max_gear).contains(&self.hs_gear) {
            return Err(Invalid::LinkLimits.into());
        }
        Ok(())
    }

    /// Select the fastest *common* gear, capped for the controller, PHY
    /// and slot. Require a valid symmetric link before indexing any PHY
    /// register. Both endpoints must agree on HS vs PWM.
    ///
    /// linux: `ufs_qcom_get_pwr_dev_param()`, `exynos_ufs_init_pmc_req()`.
    pub fn negotiate(self, requested: PaLayerAttr) -> Result<PaLayerAttr> {
        self.validate(5)?;
        let rx = requested.lane_rx;
        let tx = requested.lane_tx;
        if rx != tx || !(1..=attr::UFS_MAX_LANES).contains(&rx) {
            return Err(Unsupported::Lanes { rx, tx }.into());
        }
        let fast = is_fast(requested.pwr_rx) && is_fast(requested.pwr_tx);
        let slow = pwr_mode::is_slow(requested.pwr_rx) && pwr_mode::is_slow(requested.pwr_tx);
        if !fast && !slow {
            return Err(Unsupported::PowerMode.into());
        }
        let max = if fast { u32::from(self.hs_gear) } else { 4 };
        let gear = requested.gear_rx.min(requested.gear_tx).min(max);
        if gear == 0 {
            return Err(Unsupported::Gear.into());
        }
        let lanes = rx.min(u32::from(self.lanes));
        Ok(PaLayerAttr {
            lane_rx: lanes,
            lane_tx: lanes,
            gear_rx: gear,
            gear_tx: gear,
            hs_rate: if fast { self.series as u32 } else { 0 },
            ..requested
        })
    }
}

mod sealed {
    pub trait Sealed {}
}
pub(crate) use sealed::Sealed;

impl Sealed for Standard {}

/// Auto-Hibern8 idle interval. UFSHCI AHIT uses ten count bits and
/// three scale bits. An interval is count × 10^scale microseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IdleTimer(u32);

impl IdleTimer {
    /// Build an enabled timer, rejecting zero and fields that do not fit.
    pub const fn new(count: u16, scale: u8) -> Option<Self> {
        if count == 0 || count > 0x3ff || scale > 7 {
            None
        } else {
            Some(Self((count as u32) | ((scale as u32) << 10)))
        }
    }
    /// linux: `ufs_qcom_apply_dev_quirks()`, 5 × 10³ µs.
    pub const QCOM: Self = Self(5 | 3 << 10);
    /// Value for the AHIT register.
    pub const fn raw(self) -> u32 {
        self.0
    }
}

/// Static part of a platform attachment. Implemented by this crate.
pub trait Host: Sealed + Sized {
    /// Device-specific additions and exclusions, resolved once per
    /// identification before the error handler can see them. `model` is
    /// the product name.
    #[must_use]
    fn fixups(&self, _manufacturer: u16, _model: &[u8], quirks: DevQuirks) -> DevQuirks {
        quirks
    }
    /// Physical link limits, if any.
    fn limits(&self) -> Option<Limits> {
        None
    }
    /// Host crypto capability profile, installed only on an explicit
    /// attachment with an ICE register window.
    fn ice_profile(&self) -> Option<qcom_ice::Profile> {
        None
    }
    /// Hardware idle timer when supported by CAP.AUTOH8.
    fn idle(&self) -> Option<IdleTimer> {
        None
    }
    /// Whether this host can gate device REF_CLK.
    const GATES_REFERENCE: bool = false;
    /// The `bRefClkFreq` to program on devices requiring a particular
    /// external clock. `None` leaves the device setting unchanged.
    fn reference(&self) -> Option<u32> {
        None
    }
}

impl Host for Standard {}

/// Sequencing across distinct hardware blocks. Sealed and statically
/// dispatched. A platform that orders MMIO across mappings also needs
/// `H: Barrier`. The standard controller retains its narrower bounds.
pub trait Platform<H: Sleep + Diag + ?Sized>: Host {
    /// Resolve a cancelled external resource request before reset,
    /// shutdown or restarting a system power transition.
    fn recover_resources(&mut self, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Reset and initialise the host and PHY with HCE clear.
    fn prepare<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Check PHY state after the controller has accepted HCE.
    fn enabled<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Calibrate for the low-speed startup mode on each link attempt.
    fn train<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Consume the capabilities exchanged on the link.
    fn linked<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Apply device timing requirements before setting the final mode.
    fn tune<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Set clocks and termination before changing gears.
    fn prepare_mode<M: Mmio>(
        _c: &mut Controller<M, Self>,
        _h: &H,
        _mode: PaLayerAttr,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Verify the new link and calibrate the active lanes.
    fn finish_mode<M: Mmio>(
        _c: &mut Controller<M, Self>,
        _h: &H,
        _mode: PaLayerAttr,
    ) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Gate the PHY after hibernation.
    fn sleep<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
    /// Ungate the PHY before leaving hibernation.
    fn wake<M: Mmio>(_c: &mut Controller<M, Self>, _h: &H) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
}

impl<H: Sleep + Diag + ?Sized> Platform<H> for Standard {}

/// The smallest peer PA_TActivate that strictly exceeds the host when
/// they use different granularities. A peer already slower is left alone.
///
/// linux: `ufshcd_quirk_tune_host_pa_tactivate()`.
pub fn activation(host: u32, host_unit: u32, peer: u32, peer_unit: u32) -> Result<Option<u32>> {
    let units = |g: u32| match g {
        1 => Ok(1u64),
        2 => Ok(4),
        3 => Ok(8),
        4 => Ok(16),
        5 => Ok(32),
        6 => Ok(100),
        _ => Err(Fault::Granularity(g)),
    };
    let target = (u64::from(host) * units(host_unit)?) / units(peer_unit)? + 1;
    if target <= u64::from(peer) {
        return Ok(None);
    }
    let value = u8::try_from(target).map_err(|_| Fault::Timing)?;
    Ok(Some(u32::from(value)))
}

impl<M: Mmio, P> Controller<M, P> {
    /// linux: `ufshcd_tune_unipro_params()`. Time values are PA units.
    pub(crate) async fn tune_activation<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.dev_quirks().contains(DevQuirks::PA_TACTIVATE) {
            self.dme_set(h, attr::PA_TACTIVATE, 10).await?;
        }
        if self.dev_quirks().contains(DevQuirks::HOST_PA_TACTIVATE) {
            let local = self.dme_get(h, attr::PA_GRANULARITY).await?;
            let remote = self.dme_peer_get(h, attr::PA_GRANULARITY).await?;
            let a = self.dme_get(h, attr::PA_TACTIVATE).await?;
            let b = self.dme_peer_get(h, attr::PA_TACTIVATE).await?;
            if let Some(v) = activation(a, local, b, remote)? {
                self.dme_peer_set(h, attr::PA_TACTIVATE, v).await?;
            }
        }
        Ok(())
    }
}

/// The implementor owns any references to clock controllers, regulators
/// and pins. Each request completes before the next operation, and may
/// wait through the caller's bounded sleep primitives. An error leaves
/// the resource unchanged or marks it for [Self::recover].
/// A synchronous `FnMut(Action) -> Result<()>`
/// is also a provider.
pub trait Resources<Action> {
    /// Commit a single change.
    fn apply(&mut self, action: Action) -> impl Future<Output = Result<()>>;

    /// Called on an error from [Self::apply]. Return true if a
    /// transport or hardware side effect remains unresolved.
    fn needs_recovery(&self, _action: Action) -> bool {
        false
    }

    /// Restore the last committed provider state after an error
    /// reported by [Self::needs_recovery] or a dropped [Self::apply]
    /// future. The host keeps the interrupted
    /// action until recovery succeeds, even across another cancellation.
    /// The default assumes a synchronous or cancellation-safe provider.
    /// An async provider with partial effects must override this hook.
    fn recover(&mut self, _action: Action) -> impl Future<Output = Result<()>> {
        ready(Ok(()))
    }
}

// Store the request before giving the provider a chance to suspend.
// Only a completed request can advance the host's software state.
pub(crate) struct Effects<A, R> {
    pub(crate) provider: R,
    pub(crate) pending: Option<A>,
}

impl<A: Copy, R: Resources<A>> Effects<A, R> {
    pub(crate) const fn new(provider: R) -> Self {
        Self {
            provider,
            pending: None,
        }
    }

    pub(crate) async fn apply(&mut self, action: A) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::ResourcePending.into());
        }
        self.pending = Some(action);
        let result = self.provider.apply(action).await;
        if result.is_ok() || !self.provider.needs_recovery(action) {
            self.pending = None;
        }
        result
    }

    pub(crate) async fn recover(&mut self) -> Result<()> {
        if let Some(action) = self.pending {
            self.provider.recover(action).await?;
            self.pending = None;
        }
        Ok(())
    }
}

impl<Action, F: FnMut(Action) -> Result<()>> Resources<Action> for F {
    fn apply(&mut self, action: Action) -> impl Future<Output = Result<()>> {
        ready(self(action))
    }
}

pub(crate) fn read<M: Mmio>(m: &M, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

// Read back the posted write before starting any reset or clock delay.
pub(crate) fn update<M: Mmio>(m: &M, r: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    let v = read(m, r)?;
    m.write(r, (v & !mask) | (value & mask));
    if read(m, r)? & mask != value & mask {
        return Err(Fault::Resource.into());
    }
    Ok(())
}

impl<M: Mmio, P> Controller<M, P> {
    pub(crate) fn idle_lists(&self) -> Result<()> {
        let data = self.mmio().read(hci::REG_UTP_TRANSFER_REQ_DOOR_BELL);
        let task = read(self.mmio(), hci::REG_UTP_TASK_REQ_DOOR_BELL)?;
        if data | task != 0 {
            return Err(Fault::Busy.into());
        }
        Ok(())
    }
}
