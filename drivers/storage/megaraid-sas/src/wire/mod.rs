//! On-the-wire MFI data: message frames and their scatter/gather lists
//! ([`frame`]), DCMD opcodes and the structures they return ([`dcmd`]).
//! Pure encode/decode over bytes, usable without the driver (a capture
//! decoder, a fuzzer, the model).

pub mod dcmd;
pub mod frame;

pub use dcmd::{CtrlInfo, TargetSet};
pub use frame::{
    Dcmd, FrameKind, Header, LdIo, MfiStatus, Outcome, QueueInfo, ScsiFrame, SgeFormat,
};
