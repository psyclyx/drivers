//! Driver errors and wait labels.
use crate::Code;
hw::errors! {
    /// What the driver waits for.
    pub enum Wait {
        /// Space in the queue to the other machine.
        Room => "room in the message queue",
        /// The answer of the resource manager.
        Reply => "the reply of the resource manager",
    }
    /// Request errors.
    pub enum Invalid {
        /// The pause between two looks is zero.
        Timing => "wait without a pause",
        /// Wrong lifecycle state.
        State => "resource manager client not running",
        /// A buffer for replies or events is shorter than one message.
        Buffer => "message buffer too short",
        /// The message is empty or longer than 240 bytes.
        Message(usize) => "message of {} bytes",
        /// The request fits neither its buffer nor the protocol.
        Request => "request too long",
        /// Lists that no machine can accept.
        Parcel => "invalid memory parcel",
        /// Accepted memory has more ranges than there is room for. It is
        /// released again.
        Ranges(usize) => "over {} memory ranges",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Another version of the hypervisor interface.
        Version(u16) => "Gunyah interface version {}",
        /// The hypervisor does not have this call.
        Call => "hypervisor call not implemented",
    }
    /// Failures of the other side.
    pub enum Fault {
        /// The hypervisor refused a call.
        Hypervisor(Code) => "hypervisor call failed: {}",
        /// The resource manager refused a request.
        Refused(u32) => "resource manager error {:#x}",
        /// A reply that does not fit its format.
        Reply => "malformed reply of the resource manager",
        /// The reply is longer than the buffer.
        Long => "reply of the resource manager too long",
        /// A request of the other machine that does not fit its format.
        Request => "malformed memory request",
        /// Only a part of the memory was given away, and taking it back
        /// failed. The memory of this handle must not be used again.
        Lost(u32) => "memory parcel {:#x} is lost",
    }
}
