//! Power and interconnect vote groups for PIL.
//!
//! A platform with its own resource manager can implement [`Power`]
//! directly. [`Votes`] composes workspace clock and regulator providers.
//! Clocks shared between proxy and persistent requests stay enabled
//! until the last vote is released.
use crate::{Error, Invalid, Result};
use clock::{Demand, Provider};
use hw::{Hal, Kind, error::BusError};
use regulator::Level;
mod fabric;
pub use fabric::{Fabric, Reservation};
/// Resource vote group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Vote {
    /// Startup and shutdown supplies, clocks and bandwidth.
    Proxy,
    /// Operational resources held until secure shutdown.
    Active,
    /// Interconnect and clock support for secure monitor commands.
    Secure,
}

impl Vote {
    pub(crate) const fn bit(self) -> u8 {
        1 << (self as u8)
    }
}
/// Replace one group vote. A cancelled or failed vote may have applied
/// in part. Accept an idempotent release or reapplication on recovery.
pub trait Power {
    /// Provider-specific error.
    type Error: BusError;
    /// Enable or release the group. Settle before returning success.
    fn vote<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        group: Vote,
        on: bool,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}
/// One programmable regulator vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supply {
    /// Index in the regulator slice.
    pub index: usize,
    /// Nonzero minimum performance level.
    pub level: u16,
}

/// One clock gate or minimum rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock<I> {
    /// Clock provider identifier.
    pub id: I,
    /// Nonzero rate or gate request.
    pub demand: Demand,
}

/// One ordered vote list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group<'a, I> {
    /// Regulators in enable order.
    pub supplies: &'a [Supply],
    /// Clocks in enable order.
    pub clocks: &'a [Clock<I>],
}

impl<I> Group<'_, I> {
    /// No resources in this group.
    pub const EMPTY: Self = Self {
        supplies: &[],
        clocks: &[],
    };
}
/// Combine votes across the three groups. A group remains held through
/// interrupted changes until all its supplies and clocks are released.
/// Keep this state and rebind the same logical providers after recovery.
#[must_use]
pub struct Votes<'g, I> {
    groups: [Group<'g, I>; 3],
    applied: u8,
}
impl<'g, I: Copy + Eq> Votes<'g, I> {
    /// Describe proxy, active and secure votes in that order. The same
    /// resource can appear in several groups. Each port validates the
    /// complete profile before touching either provider.
    pub const fn new(groups: [Group<'g, I>; 3]) -> Self {
        Self { groups, applied: 0 }
    }
    /// Set before the first enabling operation, cleared after the last
    /// successful release. Includes any partially applied requests.
    pub const fn held(&self, group: Vote) -> bool {
        self.applied & group.bit() != 0
    }
    /// Lend regulator and clock providers with separate transports. Use
    /// dedicated consumer ports when sharing a controller with other users.
    pub fn port<'a, B: ?Sized, T: ?Sized, R: Level<B>, C: Provider<T, Id = I> + ?Sized>(
        &'a mut self,
        regulators: &'a mut [R],
        supply_bus: &'a mut B,
        clocks: &'a mut C,
        clock_bus: &'a mut T,
    ) -> Result<impl Power<Error = Kind> + 'a> {
        self.validate(regulators.len())?;
        Ok(Port {
            owner: self,
            regulators,
            supply_bus,
            clocks,
            clock_bus,
        })
    }
    /// Lend regulator and clock providers on one transport, such as RPM.
    /// The port borrows it for only one operation at a time.
    pub fn shared<'a, B: ?Sized, R: Level<B>, C: Provider<B, Id = I> + ?Sized>(
        &'a mut self,
        regulators: &'a mut [R],
        clocks: &'a mut C,
        bus: &'a mut B,
    ) -> Result<impl Power<Error = Kind> + 'a> {
        self.validate(regulators.len())?;
        Ok(Port {
            owner: self,
            regulators,
            supply_bus: bus,
            clocks,
            clock_bus: (),
        })
    }
    fn validate(&self, slots: usize) -> Result<()> {
        for group in self.groups {
            for (i, r) in group.supplies.iter().enumerate() {
                if r.index >= slots
                    || r.level == 0
                    || group.supplies[..i].iter().any(|x| x.index == r.index)
                {
                    return Err(Error::Invalid(Invalid::Resources));
                }
            }
            for (i, c) in group.clocks.iter().enumerate() {
                if !c.demand.valid()
                    || c.demand == Demand::Off
                    || group.clocks[..i].iter().any(|x| x.id == c.id)
                {
                    return Err(Error::Invalid(Invalid::Resources));
                }
            }
        }
        Ok(())
    }
    fn releasing(&self, group: Vote) -> u8 {
        self.applied & !group.bit()
    }
    fn supply(&self, mask: u8, index: usize) -> u16 {
        self.groups
            .iter()
            .enumerate()
            .filter(|(i, _)| mask & (1 << i) != 0)
            .flat_map(|(_, g)| g.supplies)
            .filter(|r| r.index == index)
            .map(|r| r.level)
            .max()
            .unwrap_or(0)
    }
    fn demand(&self, mask: u8, id: I) -> Demand {
        self.groups
            .iter()
            .enumerate()
            .filter(|(i, _)| mask & (1 << i) != 0)
            .flat_map(|(_, g)| g.clocks)
            .filter(|c| c.id == id)
            .map(|c| c.demand)
            .fold(Demand::Off, Demand::merge)
    }
}

// Choose a separate clock bus or reborrow the supply bus. Both bindings
// share one ordering and recovery path.
trait ClockBus<B: ?Sized> {
    type Bus: ?Sized;
    fn get<'a>(&'a mut self, supply: &'a mut B) -> &'a mut Self::Bus;
}
impl<B: ?Sized, T: ?Sized> ClockBus<B> for &mut T {
    type Bus = T;
    fn get<'a>(&'a mut self, _: &'a mut B) -> &'a mut T {
        self
    }
}
impl<B: ?Sized> ClockBus<B> for () {
    type Bus = B;
    fn get<'a>(&'a mut self, supply: &'a mut B) -> &'a mut B {
        supply
    }
}

struct Port<'a, 'g, I, R, C: ?Sized, B: ?Sized, T> {
    owner: &'a mut Votes<'g, I>,
    regulators: &'a mut [R],
    supply_bus: &'a mut B,
    clocks: &'a mut C,
    clock_bus: T,
}

impl<I: Copy + Eq, R: Level<B>, C: Provider<T::Bus, Id = I> + ?Sized, B: ?Sized, T: ClockBus<B>>
    Port<'_, '_, I, R, C, B, T>
{
    async fn level<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        mask: u8,
        r: Supply,
    ) -> core::result::Result<(), Kind> {
        let level = self.owner.supply(mask, r.index);
        self.regulators[r.index]
            .level(self.supply_bus, h, level)
            .await
            .map_err(|e| e.bus_kind())
    }
    async fn clock<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        mask: u8,
        c: Clock<C::Id>,
    ) -> core::result::Result<(), Kind> {
        let demand = self.owner.demand(mask, c.id);
        self.clocks
            .request(self.clock_bus.get(self.supply_bus), h, c.id, demand)
            .await
            .map_err(|e| e.bus_kind())
    }
}
impl<I: Copy + Eq, R: Level<B>, C: Provider<T::Bus, Id = I> + ?Sized, B: ?Sized, T: ClockBus<B>>
    Power for Port<'_, '_, I, R, C, B, T>
{
    type Error = Kind;
    async fn vote<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
        on: bool,
    ) -> core::result::Result<(), Kind> {
        let group = self.owner.groups[vote as usize];
        if on {
            self.owner.applied |= vote.bit();
            for r in group.supplies {
                self.level(h, self.owner.applied, *r).await?;
            }
            for c in group.clocks {
                self.clock(h, self.owner.applied, *c).await?;
            }
        } else {
            let next = self.owner.releasing(vote);
            for c in group.clocks.iter().rev() {
                self.clock(h, next, *c).await?;
            }
            for r in group.supplies.iter().rev() {
                self.level(h, next, *r).await?;
            }
            self.owner.applied = next;
        }
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    /// The rail and the clock that every group in `votes` shares.
    fn groups<'a>(
        rails: &'a [[Supply; 1]; 3],
        clocks: &'a [[Clock<u8>; 1]; 3],
    ) -> [Group<'a, u8>; 3] {
        [0usize, 1, 2].map(|i| Group {
            supplies: &rails[i],
            clocks: &clocks[i],
        })
    }
    const OFF: [[Clock<u8>; 1]; 3] = [[Clock {
        id: 0,
        demand: Demand::Gate,
    }]; 3];

    /// Releasing the proxy group leaves a shared rail at the highest level
    /// that the groups still held ask for, whatever they ask for.
    #[kani::proof]
    #[kani::unwind(5)]
    fn proxy_release_preserves_active_resources() {
        let levels: [u16; 3] = kani::any();
        let rails = levels.map(|level| [Supply { index: 0, level }]);
        let mut owner = Votes::new(groups(&rails, &OFF));
        owner.applied = kani::any();
        let after = owner.releasing(Vote::Proxy);
        let active = if owner.held(Vote::Active) {
            levels[1]
        } else {
            0
        };
        let secure = if owner.held(Vote::Secure) {
            levels[2]
        } else {
            0
        };
        assert_eq!(owner.supply(after, 0), active.max(secure));
    }

    /// The same for a shared clock.
    #[kani::proof]
    #[kani::unwind(5)]
    fn proxy_release_preserves_active_clocks() {
        let rates: [u64; 3] = kani::any();
        kani::assume(rates.iter().all(|hz| *hz != 0));
        let rails = [[Supply { index: 0, level: 1 }]; 3];
        let clocks = rates.map(|hz| {
            [Clock {
                id: 0,
                demand: Demand::Rate(hz),
            }]
        });
        let mut owner = Votes::new(groups(&rails, &clocks));
        owner.applied = kani::any();
        let after = owner.releasing(Vote::Proxy);
        let active = if owner.held(Vote::Active) {
            rates[1]
        } else {
            0
        };
        let secure = if owner.held(Vote::Secure) {
            rates[2]
        } else {
            0
        };
        let want = match active.max(secure) {
            0 => Demand::Off,
            hz => Demand::Rate(hz),
        };
        assert_eq!(owner.demand(after, 0), want);
    }
}
