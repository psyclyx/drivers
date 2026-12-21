//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Trace memory idle.
        Ready => "Trace memory idle",
        /// Formatter manual flush.
        Flush => "Formatter manual flush",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation outside the TMC lifecycle.
        State => "Operation outside the TMC lifecycle",
        /// Mode and storage do not match this TMC.
        Mode => "Mode and storage do not match this TMC",
        /// AXI burst length exceeds four bits.
        Burst => "AXI burst length exceeds four bits",
        /// Invalid buffer or table size.
        Size => "Invalid buffer or table size",
        /// Misaligned or unreachable DMA address.
        Address => "Misaligned or unreachable DMA address",
        /// Overlapping DMA regions.
        Overlap => "Overlapping DMA regions",
        /// Use a nonempty output of whole words.
        Output => "Use a nonempty output of whole words",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unrecognized trace memory controller.
        Identity => "Unrecognized trace memory controller",
        /// Unsupported memory interface width.
        Width => "Unsupported memory interface width",
        /// Nonsecure ETR access denied.
        Access => "Nonsecure ETR access denied",
        /// Native scatter gather unavailable.
        Scatter => "Native scatter gather unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Another capture is enabled.
        Busy => "Another capture is enabled",
        /// Trace memory interface error.
        Memory => "Trace memory interface error",
        /// Invalid trace ring pointer.
        Pointer => "Invalid trace ring pointer",
        /// The writer crossed an address boundary during a split read. Sample again.
        Moving => "Unstable trace write pointer",
        /// Capture configuration changed.
        Context => "Capture configuration changed",
    }
}
impl hw::AmbaVocab for Vocab {
    const NOT_PRIME_CELL: Unsupported = Unsupported::Identity;
}
pub(crate) fn access(e: coresight::Error) -> Error {
    if e == coresight::Error::Gone {
        Error::Gone
    } else {
        Fault::Component(e).into()
    }
}
