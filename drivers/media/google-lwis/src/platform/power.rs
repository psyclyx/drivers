//! Shared power sequences from `lwis_dev_process_power_sequence`,
//! `lwis_dev_power_up_locked` and `lwis_dev_power_down_locked`.
//! The caller describes resources and ordering, including any default
//! sequence. A shared resource has one index in the global table.
use super::failure;
use crate::{Error, Fault, Invalid, Result};
use core::time::Duration;
use hw::{
    Diag, Sleep,
    error::BusError,
    time::{ms, us},
    wait,
};

/// Platform-owned resource. Each numeric identifier is local to its
/// provider. GPIO values are logical and include caller-side polarity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Runtime PM reference.
    Runtime(u16),
    /// IOMMU fault handler registration.
    FaultHandler(u16),
    /// Bus traffic scenario.
    Scenario(u16),
    /// Clock gate. Use a separate rate consumer for direct clock updates.
    Clock(u16),
    /// Supply with an optional exact voltage programmed before enable.
    Regulator {
        /// Supply provider ID.
        id: u16,
        /// Microvolts, or leave the configured voltage unchanged.
        uv: Option<u32>,
    },
    /// A GPIO or a grouped set of GPIO lines.
    Gpio(u16),
    /// Paired active and inactive pinctrl states.
    Pins(u16),
    /// PHY power reference.
    Phy(u16),
}

impl Resource {
    fn same(self, other: Self) -> bool {
        match (self, other) {
            (Self::Regulator { id: a, .. }, Self::Regulator { id: b, .. }) => a == b,
            _ => self == other,
        }
    }
}

/// Timing shared by power sequences in one domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Time to hold a GPIO at the opposite level before its final drive.
    pub pulse: Duration,
}
impl Timeouts {
    /// Pulse length in lwis_dev_process_power_sequence.
    pub const LINUX: Self = Self { pulse: ms(1) };
}

/// One state change, optional GPIO pulse and post-change delay.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// Resource index.
    pub index: usize,
    /// First drive the opposite state for [Timeouts::pulse].
    pub pulse: bool,
    /// Microseconds to settle after the final change.
    pub settle_us: u32,
}
impl Step {
    /// Direct transition without delay.
    #[must_use]
    pub const fn new(index: usize) -> Self {
        Self {
            index,
            pulse: false,
            settle_us: 0,
        }
    }
    /// Precede the transition by a pulse. [Timeouts::LINUX] uses the
    /// lower bound of `usleep_range(1000, 1500)`.
    #[must_use]
    pub const fn pulse(mut self) -> Self {
        self.pulse = true;
        self
    }
    /// Delay only after a physical transition.
    #[must_use]
    pub const fn settle(mut self, microseconds: u32) -> Self {
        self.settle_us = microseconds;
        self
    }
}

/// Device-specific up and down sequences. Both sides must contain the
/// same resources exactly once. Their orders need not be inverses.
#[derive(Debug, Clone, Copy)]
pub struct Sequence<'a> {
    /// First user's enable order.
    pub up: &'a [Step],
    /// Last user's release order. Also used to unwind partial startup.
    pub down: &'a [Step],
}
impl Sequence<'_> {
    fn validate(self, resources: &[Resource], device: usize) -> Result<()> {
        if self.up.len() != self.down.len() {
            return Err(Invalid::Sequence(device).into());
        }
        for list in [self.up, self.down] {
            for (i, step) in list.iter().enumerate() {
                let r = resources
                    .get(step.index)
                    .ok_or(Invalid::Resource(step.index))?;
                if step.pulse && !matches!(r, Resource::Gpio(_)) {
                    return Err(Invalid::Resource(step.index).into());
                }
                if list[..i].iter().any(|s| s.index == step.index)
                    || !self.up.iter().any(|s| s.index == step.index)
                {
                    return Err(Invalid::Sequence(device).into());
                }
            }
        }
        Ok(())
    }
}

/// Concrete provider for all resources in a table. Calls replace
/// logical state and must be safe to repeat after cancellation. Grouped
/// resources must also support release following a partial enable.
pub trait Service {
    /// Provider failure.
    type Error: BusError;
    /// Apply the logical state, including required voltage and polarity.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        resource: Resource,
        active: bool,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}

/// Current step within an interrupted request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Decide whether this resource must change.
    Select,
    /// Drive the pulse's initial level.
    Opposite,
    /// Hold the pulse.
    Hold,
    /// Drive the requested state.
    Apply,
    /// Observe the post-change delay.
    Settle,
}

/// Incomplete operation. Retry with `Power::resume` after recovering
/// providers or unwind an interrupted acquisition with `Power::abort`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transition {
    /// Index of the device sequence.
    pub device: u8,
    /// Requesting client.
    pub client: u8,
    /// True when enabling.
    pub active: bool,
    /// True when unwinding a partial enable.
    pub rollback: bool,
    /// Index in the selected sequence.
    pub position: usize,
    /// Progress within the current step.
    pub phase: Phase,
}
impl Transition {
    const fn new(device: u8, client: u8, active: bool) -> Self {
        Self {
            device,
            client,
            active,
            rollback: false,
            position: 0,
            phase: Phase::Select,
        }
    }
    fn advance(&mut self) {
        self.position += 1;
        self.phase = Phase::Select;
    }
}

/// Up to 64 sequences with up to 64 clients each. Sharing individual
/// resources handles both unified sequences and partial pin sharing.
pub struct Power<'a> {
    timeouts: Timeouts,
    resources: &'a [Resource],
    programs: &'a [Sequence<'a>],
    owners: &'a mut [u64],
    clients: &'a mut [u64],
    current: Option<Transition>,
}

impl<'a> Power<'a> {
    /// Borrow one mutable bitmap per resource and per sequence, in that
    /// order. Reject conflicting descriptions before touching storage.
    pub fn new(
        resources: &'a [Resource],
        programs: &'a [Sequence<'a>],
        storage: &'a mut [u64],
    ) -> Result<Self> {
        Self::with_timeouts(resources, programs, storage, Timeouts::LINUX)
    }

    /// Attach the sequences with an explicit pulse duration.
    /// Per-transition settling remains part of [Step].
    pub fn with_timeouts(
        resources: &'a [Resource],
        programs: &'a [Sequence<'a>],
        storage: &'a mut [u64],
        timeouts: Timeouts,
    ) -> Result<Self> {
        if programs.len() > 64 {
            return Err(Invalid::Sequence(programs.len()).into());
        }
        let needed = resources
            .len()
            .checked_add(programs.len())
            .ok_or(Invalid::Storage)?;
        let storage = storage.get_mut(..needed).ok_or(Invalid::Storage)?;
        for (i, &resource) in resources.iter().enumerate() {
            if matches!(resource, Resource::Regulator { uv: Some(0), .. })
                || resources[..i].iter().any(|p| p.same(resource))
            {
                return Err(Invalid::Resource(i).into());
            }
        }
        for (i, &program) in programs.iter().enumerate() {
            program.validate(resources, i)?;
        }
        storage.fill(0);
        let (owners, clients) = storage.split_at_mut(resources.len());
        Ok(Self {
            timeouts,
            resources,
            programs,
            owners,
            clients,
            current: None,
        })
    }
    /// Immutable pulse timing.
    #[must_use]
    pub const fn timeouts(&self) -> Timeouts {
        self.timeouts
    }

    /// Current request, if interrupted.
    #[must_use]
    pub const fn pending(&self) -> Option<Transition> {
        self.current
    }
    /// Devices holding a resource, including tentative claims during startup.
    pub fn owners(&self, index: usize) -> Result<u64> {
        self.owners
            .get(index)
            .copied()
            .ok_or_else(|| Invalid::Resource(index).into())
    }
    /// Clients with committed requests for a device.
    pub fn clients(&self, device: u8) -> Result<u64> {
        let i = usize::from(device);
        self.clients
            .get(i)
            .copied()
            .ok_or_else(|| Invalid::Sequence(i).into())
    }

    fn begin(&mut self, device: u8, client: u8, active: bool) -> Result<()> {
        if self.current.is_some() {
            return Err(Invalid::Pending.into());
        }
        let old = self.clients(device)?;
        let bit = 1u64
            .checked_shl(u32::from(client))
            .ok_or(Invalid::Client(client))?;
        if !active && old & bit == 0 {
            return Err(Invalid::Client(client).into());
        }
        let new = if active { old | bit } else { old & !bit };
        if old == 0 || new == 0 {
            self.current = Some(Transition::new(device, client, active));
        } else {
            self.clients[usize::from(device)] = new;
        }
        Ok(())
    }

    fn select(&mut self, t: &mut Transition, s: Step) {
        let owners = &mut self.owners[s.index];
        let bit = 1u64 << t.device;
        let change = if t.active {
            let first = *owners == 0;
            // Reserve before the provider await. Rollback also visits
            // a resource whose provider failed after a partial enable.
            *owners |= bit;
            first
        } else if *owners == bit {
            true
        } else {
            *owners &= !bit;
            false
        };
        if !change {
            t.advance();
        } else if s.pulse && !t.rollback {
            t.phase = Phase::Opposite;
        } else {
            t.phase = Phase::Apply;
        }
    }

    async fn drive<P: Service + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        while let Some(mut t) = self.current {
            let dev = usize::from(t.device);
            let seq = self.programs[dev];
            let list = if t.active { seq.up } else { seq.down };
            let Some(&s) = list.get(t.position) else {
                self.clients[dev] = if t.active { 1u64 << t.client } else { 0 };
                self.current = None;
                break;
            };
            match t.phase {
                Phase::Select => self.select(&mut t, s),
                Phase::Opposite | Phase::Apply => {
                    let pulse = t.phase == Phase::Opposite;
                    p.set(h, self.resources[s.index], t.active ^ pulse)
                        .await
                        .map_err(|e| {
                            failure(e, |kind| Fault::Resource {
                                index: s.index,
                                kind,
                            })
                        })?;
                    if pulse {
                        t.phase = Phase::Hold;
                    } else {
                        if !t.active {
                            self.owners[s.index] = 0;
                        }
                        t.phase = Phase::Settle;
                    }
                }
                Phase::Hold => {
                    wait::delay(h, self.timeouts.pulse).await;
                    t.phase = Phase::Apply;
                }
                Phase::Settle => {
                    wait::delay(h, us(u64::from(s.settle_us))).await;
                    t.advance();
                }
            }
            self.current = Some(t);
        }
        Ok(())
    }
    fn unwind(&mut self) {
        if let Some(t) = self.current
            && t.active
        {
            self.current = Some(Transition {
                rollback: true,
                ..Transition::new(t.device, t.client, false)
            });
        }
    }

    /// First client enables the sequence. Repeated acquisition by a
    /// single client is idempotent. Failed startup unwinds owned steps.
    pub async fn acquire<P: Service + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        device: u8,
        client: u8,
    ) -> Result<()> {
        self.begin(device, client, true)?;
        self.resume(p, h).await
    }
    /// Last client releases the sequence. On failure restore the
    /// provider first, then continue the interrupted release.
    pub async fn release<P: Service + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        device: u8,
        client: u8,
    ) -> Result<()> {
        self.begin(device, client, false)?;
        self.drive(p, h).await
    }
    /// Replay an interrupted operation from its current phase.
    /// Interrupted settle and pulse delays restart in full.
    pub async fn resume<P: Service + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        let Err(e) = self.drive(p, h).await else {
            return Ok(());
        };
        if self.current.is_none_or(|t| !t.active) {
            return Err(e);
        }
        self.unwind();
        if e == Error::Gone {
            return Err(e);
        }
        if let Err(release) = self.drive(p, h).await {
            if release == Error::Gone {
                return Err(release);
            }
            let class = |error: Error| match error {
                Error::Device(Fault::Resource { kind, .. }) => kind,
                _ => error.kind(),
            };
            return Err(Fault::Rollback {
                initial: class(e),
                release: class(release),
            }
            .into());
        }
        Err(e)
    }
    /// Abort a pending enable or continue a pending release.
    /// Unwinding drives the inactive level directly without a new pulse.
    pub async fn abort<P: Service + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.unwind();
        self.drive(p, h).await
    }
    /// Discard all votes after externally resetting every resource.
    pub fn after_reset(&mut self) {
        self.clients.fill(0);
        self.owners.fill(0);
        self.current = None;
    }
}
