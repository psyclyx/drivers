//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// HWKM boot and self test.
        Boot => "HWKM boot and self test",
        /// Command FIFO space.
        Space => "Command FIFO space",
        /// Response FIFO data.
        Data => "Response FIFO data",
        /// Command completion.
        Complete => "Command completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// HWKM state requires recovery.
        State => "HWKM state requires recovery",
        /// Invalid wrapped key length or padding.
        Blob => "Invalid wrapped key length or padding",
        /// Invalid host slot or data unit.
        Binding => "Invalid host slot or data unit",
        /// Logical slot outside the host table.
        Slot(u8) => "invalid logical slot {}",
    }
    /// Device faults.
    pub enum Fault {
        /// HWKM self test failure.
        SelfTest(u32) => "self test {:#x}",
        /// Command rejected.
        Status{op:u8,code:u32} => "operation {op} failed with status {code:#x}",
        /// Unexpected FIFO state.
        Fifo(u32) => "unexpected FIFO status {:#x}",
        /// Command port error.
        Syndrome(u32) => "command port {:#x}",
        /// Unexpected software child policy.
        Policy => "Unexpected software child policy",
        /// Register did not latch.
        Readback(usize) => "register {:#x} failed to latch",
    }
}
