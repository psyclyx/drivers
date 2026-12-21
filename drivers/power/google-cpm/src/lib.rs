//! Google charge path coordination.
//!
//! ## Layers
//!
//! [`battery::MultiStep`] selects pack limits from qualified charge tables.
//! [`battery::sensors`] and [`battery::ttf`] report thermal telemetry and
//! predict time to full independently of hardware protection.
//! [`Controller`] applies battery and source limits, thermal ceilings,
//! taper and overcurrent backoff. [`Hardware`] borrows a primary
//! charger, an external converter and up to two adjustable sources.
//! Their drivers enforce device protection, scheduling of negotiations,
//! readback, regulation and safe power sequencing.
//!
//! ## Who owns what
//!
//! The host supplies a valid battery model, pack samples, allowed
//! voltages, current limits, timing, cable identity, calibration,
//! cooling tables and fixed contracts. It decides when to request
//! charge, taper, stop or recharge. This driver selects one input,
//! isolates the load and verifies each handoff, including the return
//! to a fixed-output supply. All electrical quantities use micro-units.
//!
//! ## Concurrency contract
//!
//! Serialize port, receiver, converter, charger and gauge changes in a
//! single worker. Latch the number of COP warning edges and forward
//! them via [`Controller::warn`]. Use [`Hardware::cutoff`] immediately
//! on a protection trip. Apply new requests on cable, thermal, supply
//! or pack changes and by [`Update::next`], including during suspend.
//! Continue servicing earlier device-specific watchdogs, PD renewals
//! and IRQs. Reborrow the same devices between calls.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new`, `Hardware::start` | google_cpm_probe |
//! | report | `battery::ttf::History::estimate` | ttf_soc_estimate |
//! | limit | `battery::MultiStep::apply` | msc_logic |
//! | select | `Hardware::service` | gcpm_chg_select_logic |
//! | regulate | `Hardware::service` | gcpm_pps_work |
//! | throttle | `Controller::cooler` | gcpm_update_mdis_charge_cntl_limit |
//! | warn | `Controller::warn` | google_cpm_cop_warn_irq_handler |
//! | isolate | `Hardware::cutoff`, `Hardware::recover` | gcpm_dc_stop |
//! | stop | `Hardware::stop` | google_cpm_remove |
//!
//! ## Wiring it into a kernel
//!
//! Bind a quiescent converter, an initialized primary charger and
//! verified fixed supplies. Use [`charger::Projection`] for devices on
//! different buses. Supply the same fixed point while a programmable
//! agreement is active. A disappearing input must be reported even if
//! it returns before the next alarm. A powered receiver can be held
//! during startup. After an error or cancellation isolate both power
//! paths and verify the source state before attempting recovery.
//!
//! linux: `google_cpm.c` and `google_dc_pps.c`.
#![no_std]
#![forbid(unsafe_code)]
pub mod battery;
mod ctrl;
mod hardware;
mod limits;
#[cfg(kani)]
mod proofs;
mod throttle;

pub use ctrl::{Controller, Cooler, Reason, State, Update};
pub use hardware::{Hardware, Recovery};
pub use limits::{Config, Goal, Intent, Profile, Program, Reading, Request, Thresholds, Timeouts};
pub use throttle::{Backoff, Ceiling, Level, Taper};

/// Device diagnostic label.
pub const DEVICE: &str = "google-cpm";
hw::errors! {
    /// Invalid settings and lifecycle errors.
    pub enum Invalid {
        /// Inverted thresholds or invalid current limits.
        Profile=>"charge limits",
        /// A timer cannot be represented or would cause immediate retries.
        Intervals=>"charge intervals",
        /// Invalid mitigation table, step or level.
        Cooling=>"thermal or overcurrent limits",
        /// Charge request inconsistent with the offered source.
        Request=>"charge request",
        /// Unverified state after an interrupted handoff.
        State=>"charge state",
    }
    /// Lost protections or provider errors.
    pub enum Fault {
        /// The reported point differs from the approved one.
        Contract=>"unconfirmed source contract",
        /// A converter request exceeds negotiated limits.
        Limits=>"converter outside source envelope",
        /// Handoff exceeded its deadline or the gauge sample expired.
        Expired=>"stale measurement or late handoff",
        /// A primary path operation failed.
        Primary(hw::Kind)=>"primary charger ({:?})",
        /// A converter operation failed.
        Converter(hw::Kind)=>"direct converter ({:?})",
        /// A source operation failed.
        Supply(hw::Kind)=>"programmable source ({:?})",
        /// Invalid timing or a stalled ramp.
        Feedback=>"converter feedback",
        /// An alarm would overflow the clock.
        Clock=>"charge alarm",
    }
}
