//! Optional protection of selected sensor lanes via Qualcomm SCM.
//!
//! Linux `cam_csiphy_update_secure_info`, `cam_csiphy_notify_secure_mode`,
//! `__qcom_scm_camera_protect_phy_lanes`. The caller establishes feature
//! permission, clocks, power and CPAS votes first. Lane protection alone
//! cannot authorize downstream DMA or establish a secure camera session.

use crate::{Config, Controller, Error, Fault, Invalid, Irq, Result, State};
use csi2::{Lanes, Phy};
use hw::{Hal, Mmio, error::BusError};
use scm::{Scm, service};

/// CSIPHY v1.2.5 reserves one byte per PHY. Bits 0 through 2 select
/// C-PHY trios and bits 3 through 6 select D-PHY data lanes. The second
/// protection word starts with PHY 4. Clock banks are excluded.
#[must_use]
pub const fn lane_mask(phy: u8, lanes: Lanes) -> Option<u64> {
    if phy >= 6 {
        return None;
    }
    let shift = match lanes.phy() {
        Phy::Cphy => 0,
        Phy::Dphy => 3,
    };
    Some((lanes.mask() as u64) << (8 * phy + shift))
}

/// Secure transition state, independent of the PHY register state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// No active lanes and no outstanding protection.
    Idle,
    /// All selected lanes and protection requests match.
    Live,
    /// An acquisition, lane transition, reset or release needs completion.
    /// If interrupted, recover with [`Protected::stop`].
    Changing,
    /// Platform isolation replaced register quiescence. Only protection
    /// cleanup and returning the mapping remain possible.
    Isolated,
}

/// Exclusive receiver owner. Secure policy is fixed for each source slot.
/// The secure transport is borrowed for transitions. Keep using the same
/// serialized transport and hold all resource votes until cleanup completes.
pub struct Protected<M> {
    device: Controller<M>,
    masks: [u64; 3],
    selected: u8,
    held: u8,
    phase: Phase,
}

impl<M: Mmio> Protected<M> {
    /// Choose a nonempty subset of configured slots requiring protection.
    /// Supply the hardware PHY number independently of the source slot.
    /// Obtain platform authorization before constructing this owner.
    pub fn new(regs: M, cfg: Config, phy: u8, selected: u8) -> Result<Self> {
        let device = Controller::new(regs, cfg)?;
        if selected == 0 || selected & !device.plan().sources() != 0 {
            return Err(Invalid::Active(selected).into());
        }
        let mut masks = [0; 3];
        for (i, input) in [Some(cfg.first), cfg.additional[0], cfg.additional[1]]
            .into_iter()
            .enumerate()
        {
            if let Some(input) = input {
                masks[i] = lane_mask(phy, input.lanes).ok_or(Invalid::Index(phy))?;
            }
        }
        Ok(Self {
            device,
            masks,
            selected,
            held: 0,
            phase: Phase::Idle,
        })
    }

    /// Inspect the receiver or clone its IRQ handle.
    #[must_use]
    pub const fn device(&self) -> &Controller<M> {
        &self.device
    }

    /// Current protection transition.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// Source slots with live or uncertain secure state. Each requires
    /// a confirmed release before reusing the PHY.
    #[must_use]
    pub const fn held(&self) -> u8 {
        self.held
    }

    /// Deliver a snapshot captured through [`Controller::irq_handle`].
    pub fn on_irq(&mut self, snapshot: Result<Irq>) -> Result<bool> {
        self.device.on_irq(snapshot)
    }

    /// Poll the receiver's status banks.
    pub fn poll(&mut self) -> Result<bool> {
        self.device.poll()
    }

    /// Drain accumulated diagnostics.
    pub fn take_events(&mut self) -> Irq {
        self.device.take_events()
    }

    async fn notify(
        &mut self,
        h: &(impl Hal + ?Sized),
        scm: &mut (impl Scm + ?Sized),
        slots: u8,
        protect: bool,
    ) -> Result<()> {
        for i in 0..3 {
            let bit = 1 << i;
            if slots & bit == 0 {
                continue;
            }
            // From the first poll, the monitor may have committed even
            // when a future is dropped before the reply arrives.
            self.held |= bit;
            let request = service::camera_phy(protect, self.masks[i]);
            if let Err(e) = scm.call(h, &request).await {
                if protect && scm.rejected_busy(&e) {
                    self.held &= !bit;
                }
                return Err(match e.bus_kind() {
                    hw::Kind::Gone => Error::Gone,
                    kind => Fault::Monitor(kind).into(),
                });
            }
            // Linux returns qcom_scm_call's transport status directly.
            // Camera PHY defines no additional result word.
            if !protect {
                self.held &= !bit;
            }
        }
        Ok(())
    }

    /// Start or change the active source set. Quiesce affected streams
    /// and drain IRQ handlers first. New secure lanes are acquired before
    /// enable. Old grants are retained through confirmed lane disable.
    ///
    /// An error or dropped future in [`Phase::Changing`] requires a stop
    /// with all producers idle. Do not resume sensor traffic on failure.
    pub async fn activate(
        &mut self,
        h: &(impl Hal + ?Sized),
        scm: &mut (impl Scm + ?Sized),
        active: u8,
    ) -> Result<()> {
        if self.device.state() == State::Gone {
            return Err(Error::Gone);
        }
        let start = match self.phase {
            Phase::Idle => true,
            Phase::Live => false,
            Phase::Changing | Phase::Isolated => return Err(Invalid::State.into()),
        };
        self.device.plan().lanes(active)?;
        let wanted = active & self.selected;
        self.phase = Phase::Changing;
        self.notify(h, scm, wanted & !self.held, true).await?;
        if start {
            self.device.start_selected(h, active).await?;
        } else {
            self.device.set_active(h, active).await?;
        }
        self.notify(h, scm, self.held & !wanted, false).await?;
        self.phase = Phase::Live;
        Ok(())
    }

    /// Stop all sensor traffic and synchronize IRQs before calling.
    /// Reset the receiver, then release outstanding masks. After an SCM
    /// failure, retry once the previous request is known to be complete
    /// and the transport usable. Releases set the requested bits to zero.
    pub async fn stop(
        &mut self,
        h: &(impl Hal + ?Sized),
        scm: &mut (impl Scm + ?Sized),
    ) -> Result<()> {
        match self.phase {
            Phase::Idle => return Ok(()),
            Phase::Isolated => return self.notify(h, scm, self.held, false).await,
            Phase::Changing | Phase::Live => {}
        }
        self.phase = Phase::Changing;
        if !matches!(self.device.state(), State::Attached | State::Stopped) {
            self.device.stop(h).await?;
        }
        self.notify(h, scm, self.held, false).await?;
        self.phase = Phase::Idle;
        Ok(())
    }

    /// Terminal recovery if register quiescence is impossible. First
    /// externally isolate the receiver, stop all producers and drain IRQ
    /// handlers. Keep the PHY isolated until every release is confirmed.
    /// This does not access the register mapping or enable a restart.
    pub async fn after_isolation(
        &mut self,
        h: &(impl Hal + ?Sized),
        scm: &mut (impl Scm + ?Sized),
    ) -> Result<()> {
        self.phase = Phase::Isolated;
        self.notify(h, scm, self.held, false).await
    }

    /// Return the register handle only after quiescence and confirmed release.
    #[allow(
        clippy::result_large_err,
        reason = "an interrupted owner must retain all outstanding protection masks without allocation"
    )]
    pub fn into_inner(self) -> core::result::Result<M, Self> {
        if self.held == 0 && matches!(self.phase, Phase::Idle | Phase::Isolated) {
            Ok(self.device.into_inner())
        } else {
            Err(self)
        }
    }
}
