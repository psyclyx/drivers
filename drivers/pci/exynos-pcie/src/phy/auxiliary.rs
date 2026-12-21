//! Shared PMU control and optional parking of an unused one-lane PHY.
//! linux: pcie-exynos-rc.c exynos_pcie_phy_isolation,
//! exynos_pcie_rc_establish_link and exynos_pcie_ch2_phy_disable.
//!
//! The caller chooses the control word, mappings and applicable blocks.
//! Serialize masked updates with any other PMU clients. A port already
//! managed through a shared power gate needs only the calibration bit.

use super::lanes_off;
use crate::{
    Error, Fault, Port, Result, Timeouts, Wait,
    regs::{pma as p, udbg as u},
    setup::{modify, verify},
};
use hw::{Diag, Instant, Kind, Mmio, Reg, Sleep, error::BusError, lifecycle::enter, wait::delay};
use syscon::Syscon;

const BYPASS: u32 = 1;
const CALIBRATED: u32 = 1 << 10;

/// The PMU_ALIVE control register for one physical PHY. The host may
/// lend a firmware-mediated [`Syscon`] instead of a direct register map.
#[derive(Clone, Copy, Debug)]
pub struct Pmu(pub Reg<u32>);
fn error(kind: Kind) -> Error {
    if kind == Kind::Gone {
        Error::Gone
    } else {
        Fault::Pmu(kind).into()
    }
}
impl Pmu {
    fn set(self, s: &mut (impl Syscon + ?Sized), mask: u32, on: bool) -> Result<()> {
        let wanted = if on { mask } else { 0 };
        s.update(self.0, mask, wanted)
            .map_err(|e| error(e.bus_kind()))?;
        let got = s.status(self.0).map_err(error)?;
        if got & mask != wanted {
            return Err(Fault::Readback {
                offset: self.0.offset,
                wanted,
                got,
            }
            .into());
        }
        Ok(())
    }
    /// Set bit 0 for an exclusively owned isolation gate. A failure
    /// can leave this field uncertain. Reconcile before withdrawing power.
    pub fn bypass(self, s: &mut (impl Syscon + ?Sized), on: bool) -> Result<()> {
        self.set(s, BYPASS, on)
    }
    /// Set bit 10 after PHY calibration ([`crate::Resource::Override`]).
    /// Restore the host's saved level when handing back control. An
    /// error can require an idempotent retry or explicit rollback.
    pub fn calibrated(self, s: &mut (impl Syscon + ?Sized), on: bool) -> Result<()> {
        self.set(s, CALIBRATED, on)
    }
}

/// Auxiliary single-lane PHY lifetime.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuxiliaryState {
    /// No access yet.
    Attached,
    /// Clocks must remain active through recovery.
    Stopping,
    /// An access or isolation step failed.
    Failed,
    /// PMU isolation confirmed. Power-down may be incomplete.
    Isolated,
    /// Lane, bias and PLL off and PMU isolation confirmed.
    Parked,
}
hw::staged! {AuxiliaryState{Attached=>Attached,Stopping=>Stopped,Failed=>Failed,Isolated=>Stopped,Parked=>Stopped}}

/// One unused PHY sharing its clock domain with an active root port.
/// Map the PMA block and an independent word at the auxiliary UDBG PLL
/// control address. The host retains both mappings, the PMU vote and
/// clocks through a cancelled park until [`Self::park`] or
/// [`Self::isolate`] completes.
#[must_use]
pub struct Auxiliary<M> {
    pma: M,
    pll: M,
    control: Pmu,
    state: AuxiliaryState,
    gated: Option<Instant>,
}
impl<M: Mmio> Auxiliary<M> {
    /// No register access.
    pub const fn new(pma: M, pll: M, control: Pmu) -> Self {
        Self {
            pma,
            pll,
            control,
            state: AuxiliaryState::Attached,
            gated: None,
        }
    }
    /// Current parking stage.
    pub const fn state(&self) -> AuxiliaryState {
        self.state
    }
    /// Force isolation without touching the auxiliary block. Safe
    /// after cancellation or external containment of an inaccessible PHY.
    pub fn isolate(
        &mut self,
        h: &(impl Diag + ?Sized),
        s: &mut (impl Syscon + ?Sized),
    ) -> Result<()> {
        let result = self.control.bypass(s, false);
        if result.is_ok() {
            self.gated = None;
        }
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                AuxiliaryState::Isolated
            } else {
                AuxiliaryState::Failed
            },
        );
        result
    }
    async fn shutdown(&mut self, h: &(impl Sleep + ?Sized), t: &Timeouts) -> Result<()> {
        let until = if let Some(until) = self.gated {
            until
        } else {
            modify(&self.pma, p::REFCLK, |x| x & !0xc)?;
            lanes_off(h, &self.pma, Port::Single, t).await;
            delay(h, t.bias).await;
            verify(&self.pma, p::PHY_POWER, 0xa, 0xf)?;
            modify(&self.pll, u::AUX_CONTROL, |x| x.without(u::Clock::ENABLE))?;
            let until = h.now() + t.reset;
            self.gated = Some(until);
            until
        };
        delay(h, until.since(h.now())).await;
        verify(&self.pll, u::AUX_CONTROL, 0, u::Clock::ENABLE.mask())
    }
    /// Park an idle lane with no endpoint activity. Run with the parent
    /// clocks enabled, typically before releasing the PHY clocks in
    /// [`crate::Controller::park`]. On error check the isolation state.
    /// Retry on the same clock. Once gating starts a retry waits out
    /// the original interval without accessing the PMA. A new park
    /// after successful isolation performs the full sequence.
    pub async fn park(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        s: &mut (impl Syscon + ?Sized),
        t: &Timeouts,
    ) -> Result<()> {
        enter(h, &mut self.state, AuxiliaryState::Stopping);
        let result = match self.control.bypass(s, true) {
            Ok(()) => self.shutdown(h, t).await,
            Err(e) => Err(e),
        };
        let isolated = self.isolate(h, s);
        if let Err(e) = result {
            // linux: exynos_pcie_ch2_phy_disable always restores isolation.
            // Keep the primary error and expose unconfirmed cleanup in state.
            hw::ignore(h, Wait::Release, isolated);
            return Err(e);
        }
        isolated?;
        enter(h, &mut self.state, AuxiliaryState::Parked);
        Ok(())
    }
}
