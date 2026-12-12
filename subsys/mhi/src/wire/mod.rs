//! Pure codecs of everything MHI puts in host memory or reads from it:
//! ring elements (commands, transfer descriptors, events), the context
//! structures and the BHIe vector table, plus the small enumerations
//! (`MhiState`, `Ee`, `EvCode`, ..). Usable alone: a trace decoder or a
//! device model wants these without the host.

pub mod context;
pub mod element;
pub mod types;

pub use context::{BhiVecEntry, CTX_SIZE, ChCfg, Context, Intmod, VEC_ENTRY_SIZE};
pub use element::{Command, ELEMENT_SIZE, Element, Event, Transfer, Tre, TreFlags};
pub use types::{ChState, CmdType, Ee, EvCode, MhiState, PktType};
