//! Firmware sharing and WLAN power transactions. A successful callback
//! has committed the transition. An explicit refusal preserves the last
//! state. A cancelled change may already have taken effect. Callbacks
//! must re-establish the requested state idempotently on retry.
//!
//! linux: icnss2/power.c icnss_hw_power_on, icnss_vreg_on_single,
//! icnss_vreg_unvote, icnss_hw_power_off, ath10k/snoc.c ath10k_hw_power_on
//! and ath10k/qmi.c ath10k_qmi_setup_msa_permissions.
use crate::{Fault, Invalid, Msa, Permissions, Result, Wait};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::Votes, wait};
use qmi::wlfw::{Region, Regions};

mod grants;
mod supply;
pub use grants::{ASSIGNMENT_BYTES, Grants, assign_region};
pub use supply::Supply;

/// Supply names in the ICNSS sequencing order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Rail {
    /// Common logic and memory.
    CxMx,
    /// Oscillator.
    Xo,
    /// RF analog.
    Rfa,
    /// Second RF chain.
    Chain1,
    /// First RF chain.
    Chain0,
    /// Switch-mode supply.
    Smps,
}
const RAILS: [Rail; 6] = [
    Rail::CxMx,
    Rail::Xo,
    Rail::Rfa,
    Rail::Chain1,
    Rail::Chain0,
    Rail::Smps,
];

/// Per-rail constraints selected by the platform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vote {
    /// Voltage range in microvolts. None leaves voltage untouched.
    pub voltage: Option<(u32, u32)>,
    /// Optional requested load in microamps, zero for no change.
    pub load: u32,
    /// Minimum interval from load programming to rail enable.
    pub settle: Duration,
    /// Remove constraints after successful probe while leaving the rail on.
    pub unvote: bool,
}
impl Vote {
    /// Independent enable without voltage or load programming.
    pub const SWITCH: Self = Self {
        voltage: None,
        load: 0,
        settle: Duration::ZERO,
        unvote: false,
    };
}

/// Platform-provided power topology. Unsupported supplies remain absent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Rails indexed by [`Rail`].
    pub rails: [Option<Vote>; 6],
    /// Optional reference clock rate. Zero keeps the current rate.
    pub reference: Option<u32>,
    /// Platform power sequencer before the first regulator.
    pub sequencer: bool,
    /// Keep the host votes across boot and WLAN mode changes.
    pub always_on: bool,
}
impl Plan {
    /// A platform with externally managed power.
    pub const EXTERNAL: Self = Self {
        rails: [None; 6],
        reference: None,
        sequencer: false,
        always_on: false,
    };
    /// Check every enabled voltage range.
    pub fn valid(&self) -> bool {
        self.rails
            .iter()
            .flatten()
            .all(|v| v.voltage.is_none_or(|(min, max)| min != 0 && min <= max))
    }
}

/// Resource change requested of the kernel. The separate boolean argument
/// acquires when true and releases exactly this resource when false.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Share a verified MSA region read/write with MSS_MSA and WLAN.
    /// Include WLAN_CE only for non-secure regions. Release restores
    /// exclusive host ownership. linux: ath10k_qmi_map_msa_permission.
    Assignment(Region),
    /// Optional shared power sequencing domain.
    Sequencer,
    /// Regulator minimum and maximum in microvolts.
    Voltage(Rail, u32, u32),
    /// Requested load in microamps.
    Load(Rail, u32),
    /// Regulator enable.
    Supply(Rail),
    /// Clock rate and gate.
    Reference(u32),
}

async fn change(
    action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    key: Resource,
    on: bool,
) -> Result<()> {
    if !action(key, on).await {
        return Err(Fault::Resource(key).into());
    }
    Ok(())
}

impl Resource {
    // Distinct IDs for the sequencer, clock and three fields of each
    // rail. Firmware memory transfers use separate ownership records.
    const fn vote_id(self) -> Option<u8> {
        match self {
            Self::Sequencer => Some(0),
            Self::Reference(_) => Some(1),
            Self::Voltage(r, ..) => Some(2 + r as u8 * 3),
            Self::Load(r, _) => Some(3 + r as u8 * 3),
            Self::Supply(r) => Some(4 + r as u8 * 3),
            Self::Assignment(_) => None,
        }
    }
}

#[derive(Default)]
pub(crate) struct Managed {
    pub(crate) regions: Regions,
    pub(crate) assignments: usize,
    votes: Votes,
    pub(crate) powered: bool,
    pub(crate) single_chain: bool,
}

impl Managed {
    pub(crate) async fn assign(
        &mut self,
        h: &(impl Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        msa: Msa,
        regions: Regions,
    ) -> Result<()> {
        if !msa.accepts(&regions) {
            return Err(Fault::Regions.into());
        }
        if self.assignments != 0 {
            return Err(Invalid::State.into());
        }
        self.regions = regions;
        if msa.permissions == Permissions::Fixed {
            return Ok(());
        }
        for &region in regions.as_slice() {
            // Account before a potentially cancelling call. A rejected
            // request guarantees no change and needs no withdrawal.
            self.assignments += 1;
            if let Err(error) = change(action, Resource::Assignment(region), true).await {
                self.assignments -= 1;
                // linux: ath10k_qmi_setup_msa_permissions, err_unmap.
                hw::ignore(h, Wait::Unwind, self.release(action).await);
                return Err(error);
            }
        }
        Ok(())
    }

    pub(crate) async fn release(
        &mut self,
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
    ) -> Result<()> {
        while self.assignments != 0 {
            let index = self.assignments - 1;
            change(
                action,
                Resource::Assignment(self.regions.as_slice()[index]),
                false,
            )
            .await?;
            self.assignments = index;
        }
        self.regions = Regions::default();
        Ok(())
    }
    async fn vote(
        &mut self,
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        resource: Resource,
        on: bool,
    ) -> Result<()> {
        let id = resource.vote_id().ok_or(Invalid::Plan)?;
        if self
            .votes
            .set(id, on, async || action(resource, on).await)
            .await
        {
            Ok(())
        } else {
            Err(Fault::Resource(resource).into())
        }
    }
    fn held(&self, resource: Resource) -> bool {
        resource.vote_id().and_then(|id| self.votes.status(id)) == Some(true)
    }
    async fn acquire(
        &mut self,
        h: &(impl Sleep + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        plan: &Plan,
    ) -> Result<()> {
        if plan.sequencer {
            self.vote(action, Resource::Sequencer, true).await?;
        }
        for rail in RAILS {
            // linux: wlfw_cap_send_sync_msg and icnss_vreg_on.
            if rail == Rail::Chain1 && self.single_chain {
                continue;
            }
            let Some(vote) = plan.rails[rail as usize] else {
                continue;
            };
            let supply = Resource::Supply(rail);
            // A cancelled reactivation may have committed both
            // constraints and stopped before the settling delay.
            let mut settle = !self.held(supply) || (self.powered && vote.unvote);
            if let Some((lo, hi)) = vote.voltage {
                let voltage = Resource::Voltage(rail, lo, hi);
                settle |= !self.held(voltage);
                self.vote(action, voltage, true).await?;
            }
            if vote.load != 0 {
                let load = Resource::Load(rail, vote.load);
                settle |= !self.held(load);
                self.vote(action, load, true).await?;
            }
            if settle {
                wait::delay(h, vote.settle).await;
            }
            self.vote(action, supply, true).await?;
        }
        if let Some(hz) = plan.reference {
            self.vote(action, Resource::Reference(hz), true).await?;
        }
        self.powered = true;
        Ok(())
    }
    pub(crate) async fn power_on(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        plan: &Plan,
    ) -> Result<()> {
        // Even an always-on device may have dropped load and voltage
        // floors after the previous mode change. Re-establish them.
        let was_on = self.powered;
        if let Err(e) = self.acquire(h, action, plan).await {
            if was_on {
                return Err(e);
            }
            // linux: icnss_hw_power_on unwinds regulators after a clock failure.
            hw::ignore(h, Wait::Unwind, self.power_off(action, plan, true).await);
            return Err(e);
        }
        Ok(())
    }
    async fn unwind(
        &mut self,
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        plan: &Plan,
        disable: bool,
    ) -> Result<()> {
        for rail in RAILS.into_iter().rev() {
            let i = rail as usize;
            let Some(vote) = plan.rails[i] else { continue };
            if !disable && !vote.unvote {
                continue;
            }
            if disable {
                self.vote(action, Resource::Supply(rail), false).await?;
            }
            if vote.load != 0 {
                self.vote(action, Resource::Load(rail, vote.load), false)
                    .await?;
            }
            if let Some((lo, hi)) = vote.voltage {
                self.vote(action, Resource::Voltage(rail, lo, hi), false)
                    .await?;
            }
        }
        Ok(())
    }
    pub(crate) async fn unvote(
        &mut self,
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        plan: &Plan,
    ) -> Result<()> {
        self.unwind(action, plan, false).await
    }
    pub(crate) async fn power_off(
        &mut self,
        action: &mut impl AsyncFnMut(Resource, bool) -> bool,
        plan: &Plan,
        force: bool,
    ) -> Result<()> {
        if plan.always_on && !force {
            return Ok(());
        }
        self.powered = false;
        if let Some(hz) = plan.reference {
            self.vote(action, Resource::Reference(hz), false).await?;
        }
        self.unwind(action, plan, true).await?;
        if plan.sequencer {
            self.vote(action, Resource::Sequencer, false).await?;
        }
        Ok(())
    }
}
