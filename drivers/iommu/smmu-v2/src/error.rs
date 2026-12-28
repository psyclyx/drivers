//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Global TLB synchronization.
        Global => "Global TLB synchronization",
        /// Context TLB synchronization.
        Context(u8) => "context bank {} TLB synchronization",
        /// ATS translation completion.
        Translate => "ATS translation completion",
        /// Translation buffer halt.
        Halt => "Translation buffer halt",
        /// ECATS ownership.
        Lock => "ECATS ownership",
        /// ECATS completion.
        Ecats => "ECATS completion",
        /// Local halt before implementation defined writes.
        Halted => "local halt",
        /// Write access to the auxiliary control registers.
        Unlock => "auxiliary control unlock",
    }
    /// Request errors.
    pub enum Invalid {
        /// Incompatible lifecycle.
        State => "Incompatible lifecycle",
        /// Invalid stream ID or mask.
        Stream => "Invalid stream ID or mask",
        /// Intersecting stream match entries.
        Overlap => "Intersecting stream match entries",
        /// No matching stream.
        Missing => "No matching stream",
        /// Reserved by firmware.
        Firmware => "Reserved by firmware",
        /// Invalid stage-1 context bank.
        Bank => "Invalid stage-1 context bank",
        /// Incompatible configuration for shared bank.
        Policy => "Incompatible configuration for shared bank",
        /// Out of range IOVA.
        Address => "Out of range IOVA",
        /// Incompatible page table geometry or ASID.
        Geometry => "Incompatible page table geometry or ASID",
        /// Invalid mapping slot.
        Index => "Invalid mapping slot",
        /// No free stream match register.
        Full => "No free stream match register",
        /// Pending context fault.
        Pending => "Pending context fault",
        /// Stale fault snapshot.
        Stale => "Stale fault snapshot",
        /// Context bank already has an owner.
        InUse => "Context bank already in use",
        /// Table base belongs to an external writer.
        External => "Table base belongs to an external writer",
        /// ASID outside the configured width or static to another bank.
        Asid => "ASID outside the configured width or static to another bank",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// AArch64 stage-1 4 KiB translations unavailable.
        Translation => "AArch64 stage-1 4 KiB translations unavailable",
        /// Context bank layout.
        Banks => "Context bank layout",
        /// No stream match registers.
        Matching => "No stream match registers",
        /// Register mapping too small.
        Window => "Register mapping too small",
        /// Hardware address translation operation unavailable.
        Atos => "Hardware address translation operation unavailable",
        /// Changing the firmware stream format would alter live mappings.
        Format => "Changing the firmware stream format would alter live mappings",
        /// Implementation defined write outside its register pages.
        Setup => "Implementation defined write outside its register pages",
        /// Translation buffer that must not be halted.
        Halt => "Translation buffer that must not be halted",
    }
    /// Device faults.
    pub enum Fault {
        /// Write rejected.
        Readback(usize) => "readback failed at offset {:#x}",
        /// Invalid stream mapping in hardware.
        Mapping => "Invalid stream mapping in hardware",
        /// Hardware translation fault.
        Translation(u64) => "PAR {:#x}",
        /// Unexpectedly busy translation port.
        Active => "Unexpectedly busy translation port",
    }
}
