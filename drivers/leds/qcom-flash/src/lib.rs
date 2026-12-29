//! # halos-qcom-flash
//!
//! Qualcomm PM6150L three-channel and PMH0101 four-channel camera flash,
//! torch and strobe.
//!
//! ## Layers
//!
//! [`wire`] encodes LED and strobe requests. [`power`] derives the input
//! budget. [`profile`] holds static trim and thermal settings. [`Controller`]
//! serializes shared converter and per-channel changes. [`quad`] is the
//! controller of the four-channel block.
//!
//! ## Who owns what
//!
//! Pass the flash page and per-source limits, supply the external regulator
//! vote and route external trigger pins before arming. The driver owns the
//! entire converter and its thermal, droop and mitigation settings. Supply
//! battery measurements for a planned exposure or an external current cap.
//!
//! ## Concurrency contract
//!
//! Keep external trigger signals inactive through setup and disarm. Run
//! `on_irq` after masking the parent interrupt. If an operation is canceled
//! while changing settings, remove external triggers and recover with `stop`.
//! If the bus is lost, cut the upstream supply before relying on outputs being off.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qpnp_flash_led_probe |
//! | handoff | `start` | qpnp_flash_led_init_settings |
//! | configure | `available` | qpnp_flash_led_get_max_avail_current |
//! | start | `apply` | qpnp_flash_led_switch_set |
//! | service | `on_irq` | qpnp_flash_led_irq_handler |
//! | stop | `off`, `stop` | qpnp_flash_led_switch_disable |
//! | recover | `stop`, `start` | reinitialize the converter |
//!
//! ## Wiring it into a kernel
//!
//! Each request gives the entire desired set of active sources. Unchanged
//! channels retain their timers. To fire the same pulse again, first disarm
//! it with `off` or process its timeout. Report parent IRQ latches to the
//! worker before acknowledging them. Wait for ramp completion when required.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod power;
pub mod profile;
#[cfg(kani)]
mod proofs;
pub mod quad;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use power::{Battery, Budget, Input, Power};
pub use profile::{Channel, Mitigation, Profile, Thermal};
pub use wire::{Current, Mode, Plan, Request, Resolution, Status, Strobe};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-flash";
