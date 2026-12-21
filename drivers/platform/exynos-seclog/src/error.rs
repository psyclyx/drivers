//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation incompatible with buffer ownership.
        State => "Operation incompatible with buffer ownership",
        /// Wrong reserved region size.
        Size => "Wrong reserved region size",
        /// Reserved memory must be page aligned and fit SMC32.
        Address => "Reserved memory must be page aligned and fit SMC32",
        /// Zero hardware interrupt.
        Interrupt => "Zero hardware interrupt",
        /// CPU has no reserved slot.
        Cpu(u8) => "invalid log CPU {}",
        /// Output buffer too short.
        Output(usize) => "need {} log bytes",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Monitor echoed the request.
        Service => "Monitor echoed the request",
    }
    /// Device faults.
    pub enum Fault {
        /// Monitor exchange failed.
        Transport(hw::error::Kind) => "monitor transport {:?}",
        /// Firmware rejected the log length.
        Size => "Firmware rejected the log length",
        /// Firmware rejected the physical address.
        Address => "Firmware rejected the physical address",
        /// Firmware rejected the hardware interrupt number.
        Interrupt => "Firmware rejected the hardware interrupt number",
        /// Monitor already initialized.
        Duplicate => "Monitor already initialized",
        /// Unknown monitor reply.
        Status(u32) => "monitor reply {:#x}",
        /// Unaligned or out-of-bounds log pointer.
        Position => "Unaligned or out-of-bounds log pointer",
        /// Invalid record length.
        Length(u32) => "invalid log length {}",
        /// Inconsistent publication counters.
        Counts => "Inconsistent publication counters",
        /// Firmware changed the snapshot.
        Changed => "Firmware changed the snapshot",
    }
}
