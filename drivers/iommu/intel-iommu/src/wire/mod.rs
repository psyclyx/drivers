//! On-the-wire data, usable without the driver: register-derived
//! capabilities, the remapping structures in memory (root and context
//! entries, second-level paging entries), invalidation descriptors, fault
//! records and the ACPI DMAR table. Pure encode/decode over integers and
//! bytes.

pub mod caps;
pub mod dmar;
pub mod entry;
pub mod fault;
pub mod inv;
pub mod pte;

pub use caps::{Agaw, Caps, SourceId};
pub use entry::{ContextEntry, RootEntry, TranslationType};
pub use fault::{Access, FaultClass, FaultRecord};
pub use inv::{ContextInv, Desc, Drain, Flush, IotlbInv};
pub use pte::{Perms, Pte};
