//! Physical regulator constraints shared by independently sequenced clients.
//!
//! Linux `regulator_set_voltage`, `regulator_set_load` and
//! `regulator_enable`. A demand completely replaces one consumer's
//! constraints. Keep the same consumer slot through startup, low-power
//! transitions, recovery and shutdown. Firmware may own other slots.

mod group;
mod manager;
pub use group::{Failure, Group};
use hw::{Diag, Sleep};
pub use manager::{Bank, Manager, Provider, Slot};

/// One consumer's independent supply requirements. The hardware owner
/// chooses the selector satisfying the aggregate voltage constraints,
/// combines loads and settles the output before reporting success.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Demand {
    /// Request that the rail remain powered. A client can program voltage
    /// and load constraints ahead of enabling or leave them during shutdown.
    pub enabled: bool,
    /// Inclusive minimum and maximum in µV, or no voltage contribution.
    /// Zero minimum permits any supported voltage up to the maximum.
    pub voltage: Option<(u32, u32)>,
    /// Required µA. `Some(0)` requests the lowest available load mode.
    /// `None` withdraws the contribution.
    pub load_ua: Option<u32>,
}
impl Demand {
    /// Withdraw this consumer's entire contribution.
    pub const OFF: Self = Self {
        enabled: false,
        voltage: None,
        load_ua: None,
    };
    /// Enable without additional constraints.
    pub const ON: Self = Self {
        enabled: true,
        ..Self::OFF
    };
    /// Check the request before provider-specific selector and load checks.
    pub const fn valid(self) -> bool {
        match self.voltage {
            Some((min, max)) => max != 0 && min <= max,
            None => true,
        }
    }
    /// Combine two independent physical requests. Intersect voltage
    /// ranges, sum specified loads and retain either enable vote.
    /// Explicit constraints remain in force while disabled. Reject
    /// malformed inputs, disjoint ranges and unrepresentable loads.
    /// [Self::OFF] is the identity for every valid demand.
    pub fn merge(self, other: Self) -> Option<Self> {
        if !self.valid() || !other.valid() {
            return None;
        }
        let voltage = match (self.voltage, other.voltage) {
            (Some((a, b)), Some((c, d))) => Some((a.max(c), b.min(d))),
            (a, b) => a.or(b),
        };
        let load_ua = match (self.load_ua, other.load_ua) {
            (Some(a), Some(b)) => Some(a.checked_add(b)?),
            (a, b) => a.or(b),
        };
        let combined = Self {
            enabled: self.enabled || other.enabled,
            voltage,
            load_ua,
        };
        combined.valid().then_some(combined)
    }
    /// Release load and voltage floors, keeping any voltage ceiling.
    /// Preserves the enable vote and the distinction between unsupported
    /// constraints and explicit zero requests.
    pub const fn relaxed(self) -> Self {
        Self {
            enabled: self.enabled,
            voltage: match self.voltage {
                Some((_, max)) => Some((0, max)),
                None => None,
            },
            load_ua: match self.load_ua {
                Some(_) => Some(0),
                None => None,
            },
        }
    }
}

/// One client of a supply provider, with caller-owned transport.
///
/// Reject malformed ranges, unsupported requests and conflicting voltage
/// constraints before applying a new demand. A replacement must be safe to
/// repeat. After an interrupted update, recover the provider first, then
/// resubmit the desired complete request. Callers serialize changes to
/// shared supplies and keep all slots alive during recovery.
pub trait Consumer<B: ?Sized = ()> {
    /// Provider-specific failure.
    type Error: hw::error::BusError;
    /// Replace and settle the client's constraints.
    fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        request: Demand,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>>;
}

/// A two-state [`crate::Level`] provider for one physical consumer.
/// Level zero withdraws all fields. Level one submits the complete
/// enabled demand, preserving its voltage limits and requested load.
/// The consumer retains responsibility for aggregate constraints.
pub struct Switch<C> {
    consumer: C,
    active: Demand,
}
impl<C> Switch<C> {
    /// Bind a single enabled demand without changing the consumer.
    pub fn new(consumer: C, active: Demand) -> Result<Self, hw::Kind> {
        if !active.enabled || !active.valid() {
            return Err(hw::Kind::Invalid);
        }
        Ok(Self { consumer, active })
    }
    /// Prepare independent consumers in [`crate::sequence::Sequence`]
    /// order. Check every enabled request before returning the array.
    pub fn array<const N: usize>(
        consumers: [C; N],
        active: [Demand; N],
    ) -> Result<[Self; N], hw::Kind> {
        if active.iter().any(|d| !d.enabled || !d.valid()) {
            return Err(hw::Kind::Invalid);
        }
        let mut i = 0;
        Ok(consumers.map(|consumer| {
            let request = active[i];
            i += 1;
            Self {
                consumer,
                active: request,
            }
        }))
    }
    /// Request selected by a level. No provider calls.
    pub const fn request(&self, level: u16) -> Result<Demand, hw::Kind> {
        match level {
            0 => Ok(Demand::OFF),
            1 => Ok(self.active),
            _ => Err(hw::Kind::Invalid),
        }
    }
    /// Return the consumer without withdrawing the request.
    pub fn into_inner(self) -> C {
        self.consumer
    }
}
impl<B: ?Sized, C: Consumer<B>> crate::Level<B> for Switch<C> {
    type Error = hw::Kind;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<(), Self::Error> {
        use hw::error::BusError;
        let request = self.request(level)?;
        self.consumer
            .demand(b, h, request)
            .await
            .map_err(|e| e.bus_kind())
    }
}

#[cfg(kani)]
#[kani::proof]
fn switch_request() {
    let request = Demand {
        enabled: kani::any(),
        voltage: kani::any(),
        load_ua: kani::any(),
    };
    let level: u16 = kani::any();
    match Switch::new((), request) {
        Ok(s) => {
            assert!(request.enabled && request.valid());
            match level {
                0 => assert_eq!(s.request(level), Ok(Demand::OFF)),
                1 => assert_eq!(s.request(level), Ok(request)),
                _ => assert!(s.request(level).is_err()),
            }
        }
        Err(_) => assert!(!request.enabled || !request.valid()),
    }
}
