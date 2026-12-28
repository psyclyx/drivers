//! FastRPC messages for Qualcomm DSPs.
//!
//! The GLINK/RPMsg packet carries a small invocation or response. Buffer
//! and DMA handle arguments live in a separate page-aligned shared area.
//! [`Layout`] computes metadata offsets. [`Descriptor`] checks the three
//! noncontiguous records for one argument. [`service`] contains process
//! management and DSP utility payloads.
//!
//! Addresses in these records are integers in the peer address space.
//! Keep the caller's original buffer extents in private memory. A reply
//! never grants permission to follow a pointer or grow an output buffer.
//!
//! linux: drivers/char/adsprpc_shared.h, drivers/char/adsprpc.c and
//! drivers/misc/fastrpc.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod memory;
mod message;
#[cfg(kani)]
mod proofs;
pub mod service;
pub use memory::{
    ALIGN, Argument, COUNTERS, CRCS, Descriptor, Layout, Offsets, PAGE, Page, RELEASES, Space,
};
pub use message::{
    Context, EXTENDED, HEADER, Incoming, Invocation, LEGACY, NOTIFY, Process, Reply, SIGNAL,
    SIGNALS, Signal, signal,
};
/// FastRPC GLINK service name.
pub const CHANNEL: &[u8] = b"fastrpcglink-apps-dsp";
/// FastRPC SMD service name.
pub const SMD: &[u8] = b"fastrpcsmd-apps-dsp";
/// Maximum dynamic sequence value before recycling a context name.
pub const MAX_SEQUENCE: u64 = (1u64 << 48) - 1;
/// Secondary session bit in the downstream thread identifier.
pub const SESSION: u32 = 1 << 30;
/// Protocol and buffer validation errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Invalid record length or count.
    Length,
    /// Invalid or reserved field.
    Field,
    /// Malformed or exhausted context identifier.
    Context,
    /// Invalid, unaligned or wrapping address.
    Address,
    /// Inconsistent buffer or handle descriptor.
    Argument,
    /// Unknown response version.
    Version,
    /// Unknown service operation.
    Service,
}

/// Checked operation.
pub type Result<T> = core::result::Result<T, Error>;
/// Peer wire profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// Qualcomm downstream adsprpc, ten-bit context index and extended metadata.
    Downstream,
    /// Linux misc fastrpc, eight-bit context index.
    Mainline,
    /// Qualcomm dsp-kernel module of the SM8850. Contexts and metadata of
    /// `Downstream`, service calls close to `Mainline`, process states and
    /// signals.
    Modern,
}

impl Protocol {
    /// Number of slots encodable in the context index.
    pub const fn slots(self) -> u16 {
        match self {
            Self::Downstream | Self::Modern => 1024,
            Self::Mainline => 256,
        }
    }
    /// Value placed in shared memory to complete a polled call.
    pub const fn poll_word(self) -> u32 {
        match self {
            Self::Downstream | Self::Modern => 0xabbc_cdde,
            Self::Mainline => 0x000d_ecaf,
        }
    }
}
/// Protection domain in the low bits of the invocation context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Domain {
    /// Root process.
    Root = 0,
    /// User or static process.
    User = 1,
    /// Sensors process.
    Sensors = 2,
}

/// Argument order within shared memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// Input bytes.
    Input,
    /// Output bytes.
    Output,
    /// Input DMA handle.
    InputHandle,
    /// Output DMA handle.
    OutputHandle,
}

impl Class {
    /// A DMA handle rather than an ordinary buffer.
    pub const fn handle(self) -> bool {
        matches!(self, Self::InputHandle | Self::OutputHandle)
    }
    /// Peer can produce data in this argument.
    pub const fn output(self) -> bool {
        matches!(self, Self::Output | Self::OutputHandle)
    }
}
hw::bitfield! {
    /// FastRPC method, attributes and argument counts.
    pub struct Scalars(u32) {
        /// Output DMA handles.
        OUTPUT_HANDLES: [0..4],
        /// Input DMA handles.
        INPUT_HANDLES: [4..8],
        /// Output buffers.
        OUTPUTS: [8..16],
        /// Input buffers.
        INPUTS: [16..24],
        /// Interface method.
        METHOD: [24..29],
        /// Method attributes.
        ATTRIBUTES: [29..32],
    }
}

impl Scalars {
    /// Construct a method scalar without truncating a field.
    pub const fn new(
        attributes: u8,
        method: u8,
        inputs: u8,
        outputs: u8,
        input_handles: u8,
        output_handles: u8,
    ) -> Result<Self> {
        if attributes >= 8 || method >= 32 || input_handles >= 16 || output_handles >= 16 {
            return Err(Error::Field);
        }
        Ok(Self(0)
            .with(Self::ATTRIBUTES, attributes as u32)
            .with(Self::METHOD, method as u32)
            .with(Self::INPUTS, inputs as u32)
            .with(Self::OUTPUTS, outputs as u32)
            .with(Self::INPUT_HANDLES, input_handles as u32)
            .with(Self::OUTPUT_HANDLES, output_handles as u32))
    }
    /// Total ordinary buffers.
    pub const fn buffers(self) -> usize {
        (self.get(Self::INPUTS) + self.get(Self::OUTPUTS)) as usize
    }
    /// Total arguments, at most 540.
    pub const fn count(self) -> usize {
        self.buffers() + (self.get(Self::INPUT_HANDLES) + self.get(Self::OUTPUT_HANDLES)) as usize
    }
    /// Decode the role of an argument in the ordered records.
    pub const fn class(self, index: usize) -> Option<Class> {
        if index < self.get(Self::INPUTS) as usize {
            Some(Class::Input)
        } else if index < self.buffers() {
            Some(Class::Output)
        } else if index < self.buffers() + self.get(Self::INPUT_HANDLES) as usize {
            Some(Class::InputHandle)
        } else if index < self.count() {
            Some(Class::OutputHandle)
        } else {
            None
        }
    }
}
