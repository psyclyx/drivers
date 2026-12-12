//! On-the-wire data, usable without the driver: the ACPI IVRS table, the
//! extended features and PCI capability, device table entries, commands,
//! event log entries, AMD v1 page-table entries, and the [`Flush`] a
//! table change owes. Pure encode/decode over integers and bytes.

pub mod cmd;
pub mod dte;
pub mod event;
pub mod features;
pub mod inv;
pub mod ivrs;
pub mod pte;

pub use cmd::Cmd;
pub use dte::Dte;
pub use event::{Event, EventKind};
pub use features::{CapHeader, Features, PciCaps};
pub use inv::{Flush, Pages};
pub use ivrs::{Bdf, Ivhd, Ivrs, devid};
pub use pte::{Perms, Pte};
