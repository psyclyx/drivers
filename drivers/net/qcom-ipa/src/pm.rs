//! IPA clock and interconnect vote selection.
//!
//! linux: ipa_pm.c calculate_throughput, set_current_threshold,
//! do_clk_scaling, ipa_pm_deferred_deactivate, ipa_pm_handle_suspend.
//! Supply the platform's four power levels, paths, client groups and
//! throughput thresholds. Client indices are zero based throughout.
//!
//! Serialize edits, call [Manager::begin], and satisfy [Manager::pending]
//! in order. Start traffic only when [Manager::settled]. Stop the affected
//! traffic before down-voting. A pending step survives cancellation and
//! provider failure. Retry against the same bindings after recovering
//! the provider. Flush any deferred releases before retained suspend.

use crate::{Invalid, Result};
use core::time::Duration;
use hw::{Instant, time::ms};
use interconnect::Bandwidth;
mod votes;
pub use votes::Vote;

/// Maximum client count in the downstream interface.
pub const CLIENTS: usize = 31;
/// Number of optional threshold exceptions in the downstream interface.
pub const EXCEPTIONS: usize = 5;
/// Maximum number of interconnect routes in the hardware power table.
pub const PATHS: usize = 4;
/// Downstream deactivation timer for real hardware.
pub const DEFERRED: Duration = ms(100);

/// Throughput in one shared direction is counted once for all of
/// its active clients. Independent clients contribute individually.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group {
    /// Independent endpoint or peripheral.
    Independent,
    /// Application processor.
    Apps,
    /// Modem subsystem.
    Modem,
}
/// One registered user. Each pipe can signal at most one client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client {
    /// Bandwidth-sharing group.
    pub group: Group,
    /// A passive client contributes throughput but never holds the
    /// clock on its own. The caller arranges power for passive traffic.
    pub passive: bool,
    /// Consumer endpoint wake bitmask, or zero for none. Endpoints from 32 up
    /// have no bit. Activate their client on [`crate::Irq::suspended_high`].
    pub consumers: u32,
}
/// An alternative trip-point table selected when all listed clients
/// are active. First matching exception wins, as in the vendor driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Exception {
    /// Required client bitmask.
    pub clients: u32,
    /// Inclusive breakpoints in megabits per second.
    pub thresholds: [u32; 3],
}
/// IPA bus and clock operating point.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// All active references released.
    Off,
    /// Lowest operating point.
    Svs2,
    /// Low operating point.
    Svs,
    /// Nominal operating point.
    Nominal,
    /// Highest operating point.
    Turbo,
}
impl Level {
    fn select(throughput: u64, thresholds: [u32; 3]) -> Self {
        match thresholds
            .iter()
            .filter(|&&n| throughput >= u64::from(n))
            .count()
        {
            0 => Self::Svs2,
            1 => Self::Svs,
            2 => Self::Nominal,
            _ => Self::Turbo,
        }
    }
}
/// One platform-supplied set of matching requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Point<const P: usize> {
    /// Minimum rate in hertz.
    pub hz: u64,
    /// Sustained and peak traffic per route.
    pub paths: [Bandwidth; P],
}
impl<const P: usize> Point<P> {
    const OFF: Self = Self {
        hz: 0,
        paths: [Bandwidth::ZERO; P],
    };
}
/// Power contract shared by all IPA clients.
#[derive(Debug, Clone, Copy)]
pub struct Plan<'a, const P: usize> {
    /// SVS2, SVS, nominal and turbo in that order.
    pub points: [Point<P>; 4],
    /// Inclusive ascending throughput breakpoints in megabits per second.
    pub thresholds: [u32; 3],
    /// Ordered client-group overrides.
    pub exceptions: &'a [Exception],
    /// Interval used for deferred deactivation.
    pub delay: Duration,
}
impl<const P: usize> Plan<'_, P> {
    /// Resolve a selected operating point. Off withdraws all requests.
    pub const fn point(&self, level: Level) -> Point<P> {
        match level {
            Level::Off => Point::OFF,
            Level::Svs2 => self.points[0],
            Level::Svs => self.points[1],
            Level::Nominal => self.points[2],
            Level::Turbo => self.points[3],
        }
    }
    fn check(&self, clients: &[Client]) -> Result<()> {
        if clients.is_empty()
            || clients.len() > CLIENTS
            || P > PATHS
            || self.delay.is_zero()
            || self.exceptions.len() > EXCEPTIONS
            || !self.thresholds.is_sorted()
            || self.points[0].hz == 0
            || self.points.windows(2).any(|w| w[0].hz > w[1].hz)
        {
            return Err(Invalid::Clock.into());
        }
        for exception in self.exceptions {
            if exception.clients == 0
                || exception.clients >> clients.len() != 0
                || !exception.thresholds.is_sorted()
            {
                return Err(Invalid::Clock.into());
            }
        }
        let mut used = 0;
        for client in clients {
            if client.consumers & used != 0 {
                return Err(Invalid::Endpoint.into());
            }
            used |= client.consumers;
        }
        Ok(())
    }
}
/// Desired state after aggregation. The clock and fabric are ready
/// only after all requests from the corresponding [Manager::begin].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Selection {
    /// Clients still active, including pending timer releases.
    pub active: u32,
    /// Active clients explicitly retaining power.
    pub holding: u32,
    /// AP wake holds, a subset of `holding`.
    pub wake: u32,
    /// Throughput after matching source and sink traffic, in Mb/s.
    pub throughput: u64,
    /// Index of the first selected exception, if any.
    pub exception: Option<usize>,
    /// Requested clock and bus point.
    pub level: Level,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Expiry {
    Release,
    Keep,
    Rearm,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Activity {
    Idle,
    Active,
    Waiting(Instant, Expiry),
}
impl Activity {
    fn activate(&mut self) {
        *self = match *self {
            Self::Waiting(t, _) => Self::Waiting(t, Expiry::Keep),
            _ => Self::Active,
        };
    }
    fn defer(&mut self, now: Instant, delay: Duration) {
        *self = match *self {
            Self::Idle => Self::Idle,
            Self::Active => Self::Waiting(now.saturating_add(delay), Expiry::Release),
            Self::Waiting(t, _) => Self::Waiting(t, Expiry::Rearm),
        };
    }
    fn expire(&mut self, now: Instant, delay: Duration) -> bool {
        if let Self::Waiting(t, action) = *self
            && now >= t
        {
            *self = match action {
                Expiry::Release => Self::Idle,
                Expiry::Keep => Self::Active,
                Expiry::Rearm => Self::Waiting(now.saturating_add(delay), Expiry::Release),
            };
            return *self == Self::Idle;
        }
        false
    }
}
/// Match the largest remaining source and sink, add the smaller
/// throughput and keep the difference. This is not a sum of requests.
fn aggregate(values: &mut [u32]) -> u64 {
    fn take_max(values: &mut [u32]) -> u32 {
        let mut at = 0;
        for i in 1..values.len() {
            if values[i] > values[at] {
                at = i;
            }
        }
        let n = values[at];
        values[at] = values[values.len() - 1];
        n
    }
    let mut n = values.len();
    let mut sum = 0;
    while n > 1 {
        let first = take_max(&mut values[..n]);
        n -= 1;
        let second = take_max(&mut values[..n]);
        values[n - 1] = first - second;
        sum += u64::from(second);
    }
    sum
}
/// Exclusive IPA PM owner. No timer or asynchronous work runs in
/// the background. Supply expiry times from one monotonic clock.
pub struct Manager<'a, const N: usize, const P: usize> {
    plan: Plan<'a, P>,
    clients: [Client; N],
    activity: [Activity; N],
    rates: [u32; N],
    shared: [u32; 2],
    current: Level,
    target: Level,
    cursor: usize,
    pending: Option<Vote>,
    withdrawing: bool,
}
impl<'a, const N: usize, const P: usize> Manager<'a, N, P> {
    /// Start with dedicated host vote slots and no clock references.
    /// Recover pre-existing requests in the providers before attaching.
    pub fn new(plan: Plan<'a, P>, clients: [Client; N]) -> Result<Self> {
        plan.check(&clients)?;
        Ok(Self {
            plan,
            clients,
            activity: [Activity::Idle; N],
            rates: [0; N],
            shared: [0; 2],
            current: Level::Off,
            target: Level::Off,
            cursor: 0,
            pending: None,
            withdrawing: false,
        })
    }
    fn editable(&self) -> Result<()> {
        if self.pending.is_some() {
            Err(Invalid::Busy.into())
        } else {
            Ok(())
        }
    }
    fn client(&mut self, index: usize) -> Result<&mut Activity> {
        self.editable()?;
        self.activity.get_mut(index).ok_or(Invalid::Resource.into())
    }
    /// Set the latest rate for one client or its entire shared group,
    /// including when the client is idle.
    pub fn throughput(&mut self, index: usize, mbps: u32) -> Result<()> {
        self.editable()?;
        match self.clients.get(index).ok_or(Invalid::Resource)?.group {
            Group::Independent => self.rates[index] = mbps,
            Group::Apps => self.shared[0] = mbps,
            Group::Modem => self.shared[1] = mbps,
        }
        Ok(())
    }
    /// Enable the client, cancelling a pending release.
    pub fn activate(&mut self, index: usize) -> Result<()> {
        self.client(index)?.activate();
        Ok(())
    }
    /// Drop this client's reference without a timer.
    pub fn deactivate(&mut self, index: usize) -> Result<()> {
        *self.client(index)? = Activity::Idle;
        Ok(())
    }
    /// Delay the release. A repeated request before expiry schedules
    /// one further interval on the next timer event.
    pub fn defer(&mut self, index: usize, now: Instant) -> Result<()> {
        let delay = self.plan.delay;
        self.client(index)?.defer(now, delay);
        Ok(())
    }
    /// Next deferred timer event, including cancelled timers.
    pub fn deadline(&self) -> Option<Instant> {
        self.activity
            .iter()
            .filter_map(|a| match a {
                Activity::Waiting(t, _) => Some(*t),
                _ => None,
            })
            .min()
    }
    /// Apply due timer actions and return the mask of clients released.
    pub fn tick(&mut self, now: Instant) -> Result<u32> {
        self.editable()?;
        let mut released = 0;
        for (i, a) in self.activity.iter_mut().enumerate() {
            if a.expire(now, self.plan.delay) {
                released |= 1 << i;
            }
        }
        Ok(released)
    }
    /// Resolve outstanding timer actions before suspend. Clients
    /// reactivated after deferral remain active.
    pub fn flush(&mut self) -> Result<()> {
        self.editable()?;
        for a in &mut self.activity {
            if let Activity::Waiting(_, action) = *a {
                *a = if action == Expiry::Keep {
                    Activity::Active
                } else {
                    Activity::Idle
                };
            }
        }
        Ok(())
    }
    /// Demultiplex a suspend interrupt. Notify each matched client once,
    /// regardless of how many of its consumer endpoints signalled.
    pub fn wake_clients(&self, consumers: u32) -> u32 {
        let mut mask = 0;
        for (i, c) in self.clients.iter().enumerate() {
            if c.consumers & consumers != 0 {
                mask |= 1 << i;
            }
        }
        mask
    }
    /// Recompute the desired vote from the active participants.
    pub fn selection(&self) -> Selection {
        let mut active = 0;
        let mut holding = 0;
        let mut wake = 0;
        let mut values = [0; N];
        let mut seen = [false; 2];
        let mut n = 0;
        for (i, c) in self.clients.iter().enumerate() {
            if self.activity[i] == Activity::Idle {
                continue;
            }
            active |= 1 << i;
            if !c.passive {
                holding |= 1 << i;
                if c.group == Group::Apps {
                    wake |= 1 << i;
                }
            }
            let shared = match c.group {
                Group::Independent => None,
                Group::Apps => Some(0),
                Group::Modem => Some(1),
            };
            values[n] = if let Some(g) = shared {
                if seen[g] {
                    continue;
                }
                seen[g] = true;
                self.shared[g]
            } else {
                self.rates[i]
            };
            n += 1;
        }
        let throughput = aggregate(&mut values[..n]);
        let exception = self
            .plan
            .exceptions
            .iter()
            .position(|x| x.clients & active == x.clients);
        let thresholds =
            exception.map_or(self.plan.thresholds, |i| self.plan.exceptions[i].thresholds);
        let level = if holding == 0 {
            Level::Off
        } else {
            Level::select(throughput, thresholds)
        };
        Selection {
            active,
            holding,
            wake,
            throughput,
            exception,
            level,
        }
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::unwind(6)]
    fn matched_pair() {
        let mut pair: [u32; 2] = kani::any();
        let [a, b] = pair;
        let paid = aggregate(&mut pair);
        assert_eq!(paid, u64::from(a.min(b)));
        assert_eq!(pair[0], a.abs_diff(b));
        assert_eq!(2 * paid + u64::from(pair[0]), u64::from(a) + u64::from(b));
    }
    #[kani::proof]
    #[kani::unwind(6)]
    fn matching_bounds() {
        let mut v: [u32; 4] = kani::any();
        let peak = v[0].max(v[1]).max(v[2]).max(v[3]);
        let paid = aggregate(&mut v);
        assert!(v[0] <= peak);
        assert!(paid <= 3 * u64::from(u32::MAX));
    }
    #[kani::proof]
    #[kani::unwind(6)]
    fn trip_points() {
        let thresholds: [u32; 3] = kani::any();
        kani::assume(thresholds[0] <= thresholds[1] && thresholds[1] <= thresholds[2]);
        let n: u64 = kani::any();
        let level = Level::select(n, thresholds);
        if n >= u64::from(thresholds[2]) {
            assert_eq!(level, Level::Turbo);
        }
        if n < u64::from(thresholds[0]) {
            assert_eq!(level, Level::Svs2);
        }
        assert_ne!(level, Level::Off);
    }
    #[kani::proof]
    fn timer() {
        let mut state = Activity::Active;
        let now = Instant::from_nanos(kani::any());
        state.defer(now, DEFERRED);
        state.activate();
        assert!(!state.expire(Instant::from_nanos(kani::any()), DEFERRED));
        assert_ne!(state, Activity::Idle);
        assert!(!state.expire(Instant::from_nanos(u64::MAX), DEFERRED));
        assert_eq!(state, Activity::Active);
    }
}
