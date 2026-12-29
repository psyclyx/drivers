//! # halos-ramoops
//!
//! Persistent console, user messages, crash dumps and raw trace records in retained RAM.
//!
//! ## Layers
//!
//! [`layout`] partitions the mapping. [`wire`] describes a persistent RAM
//! zone and [`kmsg`] frames the optional timestamp. [`ctrl`] reads and
//! publishes one zone through the caller's memory window.
//!
//! ## Who owns what
//!
//! The caller supplies the region and a cache policy that makes writes
//! survive a reset. Each controller owns one nonoverlapping zone. The
//! caller provides the destination for data recovered from an earlier boot.
//!
//! ## Concurrency contract
//!
//! Serialize writers, including panic-time writes, with all readers of one
//! zone. Distinct trace zones can be used by separate CPUs. A header recheck
//! detects changes but does not synchronize independent writers.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Layout::new`, `Controller::new` | ramoops_probe |
//! | handoff | `Controller::start` | persistent_ram_post_init |
//! | read | `Controller::read` | persistent_ram_save_old |
//! | reset | `Controller::clear` | persistent_ram_zap |
//! | write | `Controller::append`, `Controller::dump` | ramoops_pstore_write |
//! | stop | `Controller::stop` | release the mapping |
//!
//! ## Wiring it into a kernel
//!
//! Map retained RAM for little-endian word and byte access. Supply the
//! whole mapping to each controller, with offsets from [`Layout::zone`].
//! Read old data before calling [`Controller::clear`] on a console or pmsg
//! zone. Use `clear` explicitly on first use or after a bad signature.
//! Stopping releases the controller without erasing the record.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod kmsg;
pub mod layout;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use kmsg::Stamp;
pub use layout::{Config, Layout, Section, Sections};
pub use wire::Header;
/// Diagnostic name.
pub const DEVICE: &str = "ramoops";
