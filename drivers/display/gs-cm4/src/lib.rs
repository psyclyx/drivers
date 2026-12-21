//! CM4 OLED panel with two DSC resolutions, manual and variable
//! refresh, always-on display, brightness and timing control.
//!
//! ## Layers
//!
//! [mode] derives DSI links and panel settings. [command] emits the
//! panel-specific register sequence. [Controller] handles reset, access
//! keys, timing, current settings and recovery.
//!
//! ## Who owns what
//!
//! The caller selects the virtual channel, supplies the DSI host and
//! reset GPIO, and sequences panel supplies. [power] describes the
//! required rail order and delays. The driver never owns a GPIO number,
//! power rail provider or display controller.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | cm4_panel_probe |
//! | reset | `reset`, `prepared`, `identify` | gs_panel_reset_helper |
//! | handoff | `adopt` | cm4_panel_init |
//! | start | `enable` | cm4_enable |
//! | run | `update`, `brightness`, `commit` | cm4_set_panel_feat, cm4_commit_done |
//! | temperature | [`Controller::service_temperature`] | cm4_normal_mode_work, cm4_update_disp_therm |
//! | synchronize | `brightness_at`, `update_on_te`, `settle` | gs_dsi_cmd_align, gs_panel_wait_for_cmd_tx_window |
//! | stop | `blank`, `disable` | cm4_disable |
//! | recover | `reset` | gs_panel_reset_helper |
//!
//! ## Concurrency contract
//!
//! Serialize changes with TE, vblank and host reconfiguration. The
//! display owner provides frame boundaries. Transitions requiring a
//! settling interval use the panel library's one-frame fallback. Finish
//! a pending FFC pair before updating the panel. Reset after an aborted
//! group of commands or a communication error.
//!
//! ## Wiring it into a kernel
//!
//! Bind the panel to the active DSI host and provide its supply and reset
//! lines. Pass frame times from the display interrupt handler to the
//! serialized command worker. Run the temperature update there with the
//! configured sensor provider.
//!
//! linux: display/panels/caimito/panel-gs-cm4.c,
//! display/common/gs_panel/gs_panel_funcs_defaults.c.
#![no_std]
#![forbid(unsafe_code)]
pub mod command;
pub mod ctrl;
pub mod error;
mod link;
pub mod mode;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod sync;
pub use ctrl::{Config, Controller, Identity, State, ThermalEvent, ThermalOutcome, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use mode::{
    Acl, Features, Hbm, Idle, Insertion, LaneRate, Mode, Operation, Rate, Resolution, Revision,
    Scan, Settings, Te, Te2,
};
/// Diagnostic name.
pub const DEVICE: &str = "gs-cm4";
