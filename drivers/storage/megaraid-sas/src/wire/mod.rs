//! On-the-wire data: MFI message frames and their scatter/gather lists
//! ([`frame`]), DCMD opcodes and the structures they return ([`dcmd`]),
//! and the Fusion interface's MPT request and reply descriptors, request
//! frames and IOC INIT ([`mpt`]). Pure encode/decode over bytes, usable
//! without the driver (a capture decoder, a fuzzer, the model).

pub mod dcmd;
pub mod frame;
pub mod mpt;

pub use dcmd::{CtrlInfo, TargetSet};
pub use frame::{
    Dcmd, FrameKind, Header, LdIo, MfiStatus, Outcome, QueueInfo, ScsiFrame, SgeFormat,
};
