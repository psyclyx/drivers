//! Clock provider interface and fixed-capacity demand arbitration.
//!
//! ## Layers
//!
//! [`Provider`] accepts one clock request. [`Manager`] takes the highest
//! rate across consumers and releases a clock only after its last user.
//! A separate manager of [`Ceiling`] votes takes the lowest active cap.
//! [`Port`] lends one consumer's view to another driver.
//!
//! ## Who owns what
//!
//! The platform owns the manager and assigns each consumer a distinct
//! number. Providers own physical clock topology, rounding, parent and
//! voltage dependencies, and transition deadlines. Pass the external
//! transport separately so multiple providers can share one firmware
//! endpoint without holding overlapping borrows. MMIO clocks can use
//! the unit type as their bus.
//!
//! ## Concurrency contract
//!
//! Serialize updates through exclusive references. On cancellation or
//! provider failure restore the previous physical demand with `recover`
//! before accepting new requests. If the provider itself needs recovery,
//! do that first. When using both kinds of vote, serialize access to
//! both managers and recover the pending one before using either.
//!
//! ## Lifecycle
//!
//! Start the provider before taking a port. Each user releases its
//! votes before provider shutdown. After a full reset recreate the
//! manager and replay the desired requests.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Diag, Sleep, error::BusError};
pub mod error;
pub mod pair;
pub use error::{Error, Fault, Invalid, Result};
pub use pair::{Pair, PairPlan};
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "clock";
/// Operating point used for clock selection and thermal power estimates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OperatingPoint {
    /// Frequency in kHz.
    pub khz: u32,
    /// Nominal voltage in µV.
    pub uv: u32,
}

/// Desired state of one clock output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demand {
    /// Release this consumer's request.
    Off,
    /// Enable the gate without requesting a specific frequency.
    Gate,
    /// Enable with a nonzero minimum frequency in hertz.
    Rate(u64),
}
impl Demand {
    /// Minimum rate in kHz. Zero releases the clock.
    #[must_use]
    pub const fn from_khz(khz: u32) -> Self {
        if khz == 0 {
            Self::Off
        } else {
            Self::Rate(khz as u64 * 1000)
        }
    }
    /// Merge consumers on the same output.
    pub const fn merge(self, other: Self) -> Self {
        match (self, other) {
            (Self::Rate(a), Self::Rate(b)) => Self::Rate(if a > b { a } else { b }),
            (Self::Rate(_), _) => self,
            (_, Self::Rate(_)) => other,
            (Self::Gate, _) | (_, Self::Gate) => Self::Gate,
            (Self::Off, Self::Off) => Self::Off,
        }
    }
    /// A zero rate is ambiguous. Use `Off` to release a request.
    pub const fn valid(self) -> bool {
        !matches!(self, Self::Rate(0))
    }
}
/// A dynamic upper limit on a rate, independent of the enable count.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ceiling {
    /// Release the frequency limit.
    Unbounded,
    /// Limit to at most this many hertz, rounded down to an available rate.
    Rate(u64),
}
impl Ceiling {
    /// Limit in kHz. Zero releases this client's constraint.
    #[must_use]
    pub const fn from_khz(khz: u32) -> Self {
        if khz == 0 {
            Self::Unbounded
        } else {
            Self::Rate(khz as u64 * 1000)
        }
    }
    /// Take the tightest constraint across consumers.
    pub const fn merge(self, other: Self) -> Self {
        match (self, other) {
            (Self::Rate(a), Self::Rate(b)) => Self::Rate(if a < b { a } else { b }),
            (_, Self::Unbounded) => self,
            (Self::Unbounded, _) => other,
        }
    }
    /// A zero rate cannot express a gate request through a ceiling.
    pub const fn valid(self) -> bool {
        !matches!(self, Self::Rate(0))
    }
}
/// Combination law for independent clients of a clock output.
pub trait Request: Copy + Eq {
    /// Identity of [`Request::merge`]. Frees a client's slot.
    const RELEASE: Self;
    /// Combine requests. Must be commutative, associative and idempotent.
    fn merge(self, other: Self) -> Self;
    /// Check a vote before it enters the table.
    fn valid(self) -> bool;
}
impl Request for Demand {
    const RELEASE: Self = Self::Off;
    fn merge(self, other: Self) -> Self {
        self.merge(other)
    }
    fn valid(self) -> bool {
        self.valid()
    }
}
impl Request for Ceiling {
    const RELEASE: Self = Self::Unbounded;
    fn merge(self, other: Self) -> Self {
        self.merge(other)
    }
    fn valid(self) -> bool {
        self.valid()
    }
}
/// Replace a demand on a clock. A successful return commits the state.
/// Repeating an unchanged demand is idempotent.
pub trait Provider<B: ?Sized = (), V: Request = Demand> {
    /// Hardware or binding identifier.
    type Id: Copy + Eq;
    /// Provider-specific error.
    type Error: BusError;
    /// Apply one clock request.
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: Self::Id,
        demand: V,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}
#[derive(Clone, Copy)]
struct Vote<I, V> {
    client: u32,
    id: I,
    demand: V,
}
/// One slot per independently adjustable client/clock pair.
pub struct Manager<I, const N: usize, V: Request = Demand> {
    votes: [Option<Vote<I, V>>; N],
    pending: Option<I>,
}
impl<I: Copy + Eq, const N: usize, V: Request> Default for Manager<I, N, V> {
    fn default() -> Self {
        Self::new()
    }
}
impl<I: Copy + Eq, const N: usize, V: Request> Manager<I, N, V> {
    /// Empty table.
    pub const fn new() -> Self {
        Self {
            votes: [None; N],
            pending: None,
        }
    }
    /// Clock requiring restoration, if any.
    pub const fn pending(&self) -> Option<I> {
        self.pending
    }
    /// Combined accepted demand.
    pub fn demand(&self, id: I) -> V {
        self.votes
            .iter()
            .flatten()
            .filter(|v| v.id == id)
            .fold(V::RELEASE, |d, v| d.merge(v.demand))
    }
    /// Last committed request for one client.
    pub fn requested(&self, client: u32, id: I) -> V {
        self.votes
            .iter()
            .flatten()
            .find(|v| v.id == id && v.client == client)
            .map_or(V::RELEASE, |v| v.demand)
    }
    /// Lend a provider to one numbered consumer.
    pub fn port<'a, P: ?Sized>(
        &'a mut self,
        provider: &'a mut P,
        client: u32,
    ) -> Port<'a, I, N, P, V> {
        Port {
            manager: self,
            provider,
            client,
        }
    }
    /// Restore the previously accepted state after a failed or cancelled update.
    pub async fn recover<
        B: ?Sized,
        H: Sleep + Diag + ?Sized,
        P: Provider<B, V, Id = I> + ?Sized,
    >(
        &mut self,
        provider: &mut P,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(id) = self.pending {
            provider
                .request(b, h, id, self.demand(id))
                .await
                .map_err(error::map)?;
            self.pending = None;
        }
        Ok(())
    }
}
/// A per-consumer view of a shared provider.
pub struct Port<'a, I, const N: usize, P: ?Sized, V: Request = Demand> {
    manager: &'a mut Manager<I, N, V>,
    provider: &'a mut P,
    client: u32,
}
impl<B: ?Sized, I: Copy + Eq, const N: usize, V: Request, P: Provider<B, V, Id = I> + ?Sized>
    Provider<B, V> for Port<'_, I, N, P, V>
{
    type Id = I;
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        id: I,
        demand: V,
    ) -> Result<()> {
        let m = &mut *self.manager;
        if m.pending.is_some() {
            return Err(Error::Invalid(Invalid::Pending));
        }
        if !demand.valid() {
            return Err(Error::Invalid(Invalid::Rate));
        }
        if m.requested(self.client, id) == demand {
            return Ok(());
        }
        let i = m
            .votes
            .iter()
            .position(|slot| slot.is_some_and(|v| v.client == self.client && v.id == id))
            .or_else(|| m.votes.iter().position(Option::is_none))
            .ok_or(Error::Invalid(Invalid::Capacity))?;
        let combined = m
            .votes
            .iter()
            .flatten()
            .filter(|v| v.id == id && v.client != self.client)
            .fold(demand, |d, v| d.merge(v.demand));
        if combined != m.demand(id) {
            m.pending = Some(id);
            self.provider
                .request(b, h, id, combined)
                .await
                .map_err(error::map)?;
            m.pending = None;
        }
        m.votes[i] = (demand != V::RELEASE).then_some(Vote {
            client: self.client,
            id,
            demand,
        });
        Ok(())
    }
}
