//! Google always-on clock and power management IPC.
//!
//! ## Layers
//!
//! [sram] interprets firmware offsets, [channel] implements queueing
//! and correlation, and [Controller] owns IRQ masks and discovery.
//! A four-word channel implements [ipc::Rpc] for the PMIC, DVFS and
//! thermal services. Use [framework] on the separate control channel.
//!
//! [power] reads firmware low-power counters and stable residency tables.
//! [log] decodes firmware trace records and copies crash regions.
//!
//! ## Who owns what
//!
//! Firmware populates the directory, offsets, channel IDs and sizes.
//! Supply powered register and SRAM mappings. The caller owns remote
//! reset, memory mappings and interrupt delivery.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | acpm_ipc_probe |
//! | handoff | `start`, `find` | channel_init, acpm_ipc_get_buffer |
//! | configure | `polling`, `channel` | acpm_ipc_set_ch_mode |
//! | run | `submit`, `take`, `request` | acpm_ipc_send_data, check_response |
//! | run | `read_log`, `log_text`, `ramdump` | acpm_log_print_buff, acpm_ramdump |
//! | stop | `flush`, `stop` | is_ipc_flushed, acpm_ipc_remove |
//! | recover | `after_reset`, `start` | acpm_ipc_probe |
//!
//! ## Concurrency contract
//!
//! Serialize discovery and mask changes. The IRQ handle can run
//! independently. Forward each captured [Irq] to [Controller::on_irq].
//! Reborrow an endpoint as needed. Outstanding tags belong to its slot.
//! A dedicated RPC endpoint can drain delayed replies on its next request.
//!
//! ## Wiring it into a kernel
//!
//! Use the firmware-provided directory offset within the SRAM mapping.
//! Bind channel IDs to the PMIC, clock and thermal services after discovery.
//! Route the mailbox interrupt to a single reader and deliver its snapshots
//! to the owner before releasing client slots.
//!
//! linux: drivers/soc/google/acpm/acpm_ipc.c and fw_header/framework.h.
#![no_std]
#![forbid(unsafe_code)]
pub mod channel;
pub mod ctrl;
pub mod error;
pub mod framework;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod sram;
pub use channel::{Channel, Message, Table, Tag};
pub use ctrl::log;
pub use ctrl::{Config, Controller, Irq, IrqHandle, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use sram::{Directory, Info, Kind, Region, Ring};
/// Diagnostic name.
pub const DEVICE: &str = "gs-acpm";
