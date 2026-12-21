//! Common watchdog refresh operation and optional liveness barrier.
//! linux: include/linux/watchdog.h, qcom_wdt_ping_other_cpus and
//! qcom_wdt_kthread. Timers and CPU IPIs belong to the caller.
#![no_std]
#![forbid(unsafe_code)]
use hw::Barrier;
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "watchdog";
pub use hw::time::{elapsed_ticks as ticks, tick_duration as duration};
/// Refresh one running watchdog, including any paired pretimeout timer.
pub trait Watchdog {
    /// Hardware-specific failure.
    type Error: hw::error::BusError;
    /// Service once after the owner has decided to extend the deadline.
    fn ping(&mut self, b: &(impl Barrier + ?Sized)) -> Result<(), Self::Error>;
}
/// One round of CPU and optional userspace liveness checks. The caller
/// serializes replies and supplies a distinct token for each new round.
/// Consume only fresh replies. A successful ping retires the round.
#[derive(Debug)]
pub struct Round {
    token: u64,
    missing: u64,
    user: bool,
    serviced: bool,
}
impl Round {
    /// Include online CPUs except those allowed to remain in low power.
    pub const fn new(token: u64, online: u64, exempt: u64, user: bool) -> Self {
        Self {
            token,
            missing: online & !exempt,
            user,
            serviced: false,
        }
    }
    /// CPUs still awaiting a response.
    pub const fn missing(&self) -> u64 {
        self.missing
    }
    /// Userspace heartbeat still required.
    pub const fn needs_user(&self) -> bool {
        self.user
    }
    /// Accept replies tagged with this round's token.
    pub fn acknowledge(&mut self, token: u64, cpus: u64, user: bool) {
        if self.token == token {
            self.missing &= !cpus;
            self.user &= !user;
        }
    }
    /// All required responses received and the deadline still unserviced.
    pub const fn ready(&self) -> bool {
        self.missing == 0 && !self.user && !self.serviced
    }
    /// Return false without accessing the hardware on missing or stale
    /// responses. A transport error leaves the round available for retry.
    pub fn service<W: Watchdog>(
        &mut self,
        w: &mut W,
        b: &(impl Barrier + ?Sized),
    ) -> Result<bool, W::Error> {
        if !self.ready() {
            return Ok(false);
        }
        w.ping(b)?;
        self.serviced = true;
        Ok(true)
    }
}

/// External watchdog clock and reset routing. Keep the timer disabled
/// when switching these controls. The watchdog owner saves the original
/// values at handoff and can restore them on release.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Route {
    /// Allow the counter to run.
    pub count: bool,
    /// Propagate the reset output.
    pub reset: bool,
}
/// Platform-owned system controller serving one or more watchdogs.
/// Writes may cross a firmware boundary and must complete before return.
pub trait Router {
    /// Provider failure.
    type Error: hw::error::BusError;
    /// Was the last reset caused by this watchdog?
    fn reset_cause(&self, bank: u8) -> Result<bool, Self::Error>;
    /// Read the current routing.
    fn route(&self, bank: u8) -> Result<Route, Self::Error>;
    /// Apply and check a new routing. An error can leave part of the
    /// routing applied. Call again with the saved value to recover.
    fn set_route(&mut self, bank: u8, route: Route) -> Result<(), Self::Error>;
}
