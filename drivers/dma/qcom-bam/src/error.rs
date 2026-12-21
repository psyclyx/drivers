//! Controller acquisition, descriptor and completion errors.
hw::errors! {
    /// Deadlines on hardware transitions.
    pub enum Wait{
        /// Global enable after local reset or remote handoff.
        Enabled=>"BAM controller enabled",
        /// Pipe enable or disable.
        Pipe=>"BAM pipe state",
        /// Halt control latched.
        Halt=>"BAM pipe pause",
        /// Outstanding descriptors returned.
        Drain=>"BAM pipe drain",
    }
    /// Invalid host inputs.
    pub enum Invalid{
        /// Repeated or out of order control operation.
        State=>"BAM lifecycle",
        /// IRQ captured for a previous acquisition or a different pipe pair.
        Stale=>"retired BAM interrupt",
        /// EE, pipe number, group or assignment.
        Pipe=>"BAM channel selection",
        /// Invalid thresholds or bound.
        Config=>"BAM timing or threshold",
        /// FIFO shadow, length, alignment or alias.
        Ring=>"BAM descriptor ring",
        /// Descriptor count exceeds free entries.
        Capacity=>"BAM ring full",
        /// Unsupported or malformed descriptor.
        Descriptor=>"BAM descriptor",
        /// DMA segment exceeds the configured width or overlaps a ring.
        Address=>"BAM DMA address",
        /// Unbalanced lock group.
        Lock=>"BAM command lock",
    }
    /// Missing hardware features.
    pub enum Unsupported{
        /// Unknown revision.
        Revision(u8)=>"BAM version {:#x}",
        /// Commands disabled by hardware.
        Command=>"BAM command descriptor",
        /// Incompatible host width.
        Width=>"BAM 36-bit addressing",
    }
    /// Hardware responses.
    pub enum Fault{
        /// Pipe outside the per-EE grant.
        Denied=>"BAM pipe grant",
        /// Another owner is active.
        Busy=>"BAM pipe already enabled",
        /// Controller interrupt status.
        Global(u32)=>"BAM global fault {:#x}",
        /// Pipe error. High byte gives pipe index.
        Pipe(u32)=>"BAM pipe fault {:#x}",
        /// Invalid, unaligned or impossible completion pointer.
        Cursor(u32)=>"BAM completion cursor {:#x}",
        /// Controller returned an invalid writeback.
        Completion=>"BAM descriptor writeback",
        /// Pipe failed to accept a programmed value.
        Configuration=>"BAM configuration readback",
    }
}
