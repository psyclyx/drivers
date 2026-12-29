//! # halos-mdss-panel
//!
//! DSI panels with MDSS command sets, including NT36672C, ILI7807S and
//! the command-mode panels of the OnePlus 15. The caller supplies the command tables and electrical
//! settings of its particular glass and controller revision.
//!
//! ## Layers
//!
//! [`command`] decodes packet sets without allocating. [`ctrl`] owns
//! CABC, DSC uploads and ESD checks. [`backlight`] maps brightness
//! and applies connector gain. [`power`] orders supply votes and
//! bus-backed reset. The bus handles BTA and ECC.
//!
//! ## Who owns what
//!
//! The host keeps the panel description and command bytes available for
//! the selected mode. The controller tracks panel and brightness state.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | dsi_panel_parse_cmd_sets |
//! | power | `Power::pre_prepare`, `Power::prepare` or `handoff` | dsi_panel_pre_prepare |
//! | start | `enable_link`, `post_enable` | dsi_panel_enable |
//! | service | `check`, `cabc`, `apply` | dsi_panel_tx_cmd_set |
//! | backlight | `prepare_level`, `brightness` | sde_backlight_device_update_status, dsi_display_set_backlight |
//! | stop | `pre_disable`, `disable`, `Power::unprepare`, `Power::off` | dsi_panel_disable |
//!
//! ## Concurrency contract
//!
//! Own one controller per panel. Serialize commands and ESD checks
//! with link changes and panel reset. After cancellation or a failed
//! write, reset the bus as needed, then reset and reinitialize the
//! panel. The caller owns regulators, the video source, the physical
//! reset line, coordination with touch firmware and any external WLED.
//!
//! ## Wiring it into a kernel
//!
//! Use a powered DSI host to transmit the selected packet sets. Schedule
//! ESD reads in the display worker and coordinate any reset with the
//! touchscreen owner.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "mdss-panel";
pub mod backlight;
pub mod command;
pub mod ctrl;
pub mod error;
pub mod power;
#[cfg(kani)]
mod proofs;
pub use command::{Command, Dialect, Set};
pub use ctrl::{Cabc, Check, Config, Controller, State, Step};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
