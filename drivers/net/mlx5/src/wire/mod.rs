//! What crosses the bus, as pure codecs usable without the driver: the
//! PRM layout codec ([`prm`]), the `mlx5_ifc.h` fields ([`ifc`]), the
//! command queue entry and mailbox blocks ([`cmd`]), the firmware
//! commands ([`commands`]), receive steering ([`steering`]), register
//! access ([`reg`]), the capabilities ([`caps`]), event queue entries
//! ([`eqe`]), completion queue entries ([`cqe`]) and work queue segments
//! ([`wqe`]). Every multi-byte field is big-endian.

pub mod caps;
pub mod cmd;
pub mod commands;
pub mod cqe;
pub mod eqe;
pub mod ifc;
pub mod prm;
pub mod reg;
pub mod steering;
pub mod wqe;

pub use caps::{EthCaps, HcaCaps};
pub use commands::Command;
pub use cqe::Cqe;
pub use eqe::Event;
pub use prm::{Fld, Fld64, Prm};
