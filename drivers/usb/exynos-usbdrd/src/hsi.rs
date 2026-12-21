//! HSI0 supply votes for the eUSB2 and USB/DP power domain.
//!
//! linux: soc/google/exynos-pd_hsi0.c exynos_pd_hsi0_ldo_control and
//! exynos_pd_hsi0_ldo_manual_control. Both directions use the same order.
//!
//! Start the rails before powering on the domain. Afterwards restore
//! protection and clocks before starting its clients. Stop the PHY,
//! quiesce other clients, revoke accesses and power off the domain before
//! stopping the rails. Serialize the entire transition, including the
//! repeater notification. Keep PMU isolation under [`crate::Resource`].
use crate::{Error, Fault, Invalid, Result, Wait};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter};
use regulator::Level;

/// Order in the provider and level arrays.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Rail {
    /// VDD low.
    Low,
    /// VDD medium.
    Medium,
    /// VDD high, also used by the repeater.
    High,
}
impl Rail {
    /// Linux order for both enable and disable.
    pub const ORDER: [Self; 3] = [Self::Low, Self::Medium, Self::High];
    const fn bit(self) -> u8 {
        1 << self as u8
    }
}

/// State of the HSI0 votes, independent of any other consumers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No outstanding request.
    Off,
    /// Acquiring the votes or notifying the repeater.
    Raising,
    /// The three minimum levels and the notification were accepted.
    On,
    /// Releasing the votes or notifying the repeater.
    Lowering,
    /// Reconcile the provider and retry [`Rails::stop`].
    Failed,
}
hw::staged! {
    State {
        Off=>Stopped, Raising=>Handoff, On=>Running, Lowering=>Reset, Failed=>Failed,
    }
}

/// Durable votes for one power domain. Keep this object across all
/// transitions and reborrow the same providers in [`Rail::ORDER`].
pub struct Rails {
    levels: [u16; 3],
    state: State,
    held: u8,
    notify: bool,
}

impl Rails {
    /// Begin with all three votes withdrawn. Each level must be positive.
    /// Use a [`regulator::Manager`] port for a shared rail, for instance
    /// if the Type-C AUX path also needs the high supply.
    pub fn new(levels: [u16; 3]) -> Result<Self> {
        if levels.contains(&0) {
            return Err(Invalid::Level.into());
        }
        Ok(Self {
            levels,
            state: State::Off,
            held: 0,
            notify: false,
        })
    }
    /// Last confirmed state or incomplete transition.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Whether the vote may be active, including an interrupted request.
    pub const fn held(&self, rail: Rail) -> bool {
        self.held & rail.bit() != 0
    }
    fn request(&mut self, rail: Rail, on: bool) -> Option<u16> {
        if on {
            self.held |= rail.bit();
            Some(self.levels[rail as usize])
        } else {
            self.held(rail).then_some(0)
        }
    }
    fn complete(&mut self, rail: Rail, on: bool) {
        if !on {
            self.held &= !rail.bit();
        }
    }
    async fn apply<B: ?Sized, V: Level<B>, E: BusError>(
        &mut self,
        votes: &mut [V; 3],
        bus: &mut B,
        h: &(impl Diag + Sleep + ?Sized),
        on: bool,
        supply: &mut impl AsyncFnMut(&mut B, bool) -> core::result::Result<(), E>,
    ) -> Result<()> {
        for rail in Rail::ORDER {
            if let Some(level) = self.request(rail, on) {
                votes[rail as usize]
                    .level(bus, h, level)
                    .await
                    .map_err(|e| {
                        let kind = e.bus_kind();
                        if kind == Kind::Gone {
                            Error::Gone
                        } else {
                            Fault::Supply { rail, level, kind }.into()
                        }
                    })?;
                self.complete(rail, on);
            }
        }
        if on || self.notify {
            self.notify = true;
            supply(bus, on).await.map_err(|e| {
                let kind = e.bus_kind();
                if kind == Kind::Gone {
                    Error::Gone
                } else {
                    Fault::Notify { on, kind }.into()
                }
            })?;
            self.notify = on;
        }
        Ok(())
    }
    /// Raise all three rails and report the power edge. The callback
    /// usually calls the repeater's `supply` operation, with the data
    /// role selected by the Type-C owner. The callback can use the
    /// same transport or capture an independent bus.
    ///
    /// On failure attempt to release acquired votes in hardware order
    /// and report the first error. If cancelled or if cleanup failed,
    /// follow the recovery contract of [`Self::stop`].
    pub async fn start<B: ?Sized, V: Level<B>, E: BusError>(
        &mut self,
        votes: &mut [V; 3],
        bus: &mut B,
        h: &(impl Diag + Sleep + ?Sized),
        supply: &mut impl AsyncFnMut(&mut B, bool) -> core::result::Result<(), E>,
    ) -> Result<()> {
        if self.state != State::Off {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Raising);
        if let Err(e) = self.apply(votes, bus, h, true, supply).await {
            let r = self.stop(votes, bus, h, supply).await;
            // linux: exynos_pd_hsi0_ldo_control reports the failed
            // regulator and releases the prefix on the way out.
            hw::ignore(h, Wait::Release, r);
            return Err(e);
        }
        enter(h, &mut self.state, State::On);
        Ok(())
    }
    /// Withdraw votes, lowest first, then notify loss of power. Do not
    /// access the repeater during the off notification. A release can
    /// repeat after cancellation. Reconcile the transport and interrupted
    /// [`regulator::Manager`] instances before retrying with the same
    /// providers and callback. A failed release retains the remaining
    /// votes until the next attempt.
    pub async fn stop<B: ?Sized, V: Level<B>, E: BusError>(
        &mut self,
        votes: &mut [V; 3],
        bus: &mut B,
        h: &(impl Diag + Sleep + ?Sized),
        supply: &mut impl AsyncFnMut(&mut B, bool) -> core::result::Result<(), E>,
    ) -> Result<()> {
        if self.state == State::Off {
            return Ok(());
        }
        enter(h, &mut self.state, State::Lowering);
        let r = self.apply(votes, bus, h, false, supply).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() { State::Off } else { State::Failed },
        );
        r
    }
}

#[cfg(kani)]
#[kani::proof]
fn interrupted_vote_survives_until_release() {
    let levels: [u16; 3] = kani::any();
    let Ok(mut owner) = Rails::new(levels) else {
        assert!(levels[0] == 0 || levels[1] == 0 || levels[2] == 0);
        return;
    };
    let index: usize = kani::any();
    kani::assume(index < 3);
    let rail = Rail::ORDER[index];
    owner.held = kani::any::<u8>() & 7;
    let old = owner.held;
    assert_eq!(owner.request(rail, true), Some(levels[index]));
    assert_ne!(levels[index], 0);
    assert!(owner.held(rail));
    if kani::any() {
        owner.complete(rail, true);
    }
    assert_eq!(owner.request(rail, false), Some(0));
    assert!(owner.held(rail));
    owner.complete(rail, false);
    assert_eq!(owner.held, old & !(1 << index));
    assert_eq!(owner.request(rail, false), None);
}
