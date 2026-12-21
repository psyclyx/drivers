//! Errors in the wrapper, child handoff or offload setup.
use crate::Resource;

hw::errors! {
    /// Bounded waits.
    pub enum Wait {
        /// PIPE power down.
        P3 => "PIPE power state P3",
        /// UTMI low power.
        L2 => "UTMI low power L2",
        /// GSI bridge has drained its outstanding writes.
        GsiIdle => "GSI wrapper idle",
        /// Secondary failure while unwinding.
        Release => "MSM USB resource unwind",
    }
    /// Inputs and ordering.
    pub enum Invalid {
        /// Wrong lifecycle or role.
        State => "wrong USB wrapper state or role",
        /// Retention request does not describe this port.
        Link => "inconsistent USB link state",
        /// Missing or overlapping active wake interrupt bindings.
        Wake => "invalid USB wake IRQs",
        /// Invalid or overlapping QSCRATCH offsets.
        Layout => "invalid GSI register layout",
        /// Event slot, endpoint or transfer geometry is invalid.
        Channel => "invalid offload channel",
        /// Misaligned, short, aliased or unreachable DMA mapping.
        Dma => "invalid offload DMA mapping",
        /// The channel is already bound or still in use.
        Busy => "offload channel busy",
    }
    /// Absent facilities or silicon restrictions.
    pub enum Unsupported {
        /// DBM 1.5 channel seven only consumes.
        Producer => "DBM channel 7 cannot produce",
        /// Only DBM 1.5 endpoints zero through three have this feature.
        LowChannels => "operation requires a DBM endpoint below four",
    }
    /// Transport and provider failures.
    pub enum Fault {
        /// A resource operation failed without changing its state.
        Resource { resource:Resource, enable:bool } => "resource {resource:?} enable={enable} failed",
        /// A register did not latch its requested value.
        Readback { offset:usize, wanted:u32, got:u32 } => "register {offset:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
