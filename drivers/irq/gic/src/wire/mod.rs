//! Pure encodings, usable without the driver: INTID ranges and bank
//! positions, affinity and SGI encodings, priorities.

pub mod affinity;
pub mod intid;
pub mod prio;

pub use affinity::{TargetLists, cpu_to_affinity, sgi1r, typer_affinity};
pub use intid::{Bank, Range, Trigger};
pub use prio::Priorities;
