//! Dispatcher and request failures.
hw::errors! {
    /// Owner-polled waits.
    pub enum Wait{
        /// Pause acknowledgment of a 2.2 core. Never returned: the reset
        /// goes on without it.
        Pause=>"CDM pause",
        /// Reset acknowledgment from all four contexts.
        Reset=>"CDM reset",
        /// Retirement of an inline completion tag.
        Ticket=>"CDM ticket",
        /// All published lists retired.
        Idle=>"CDM queues idle",
        /// Space in a command FIFO.
        Space=>"CDM FIFO space",
    }
    /// Invalid configuration, input or lifecycle.
    pub enum Invalid{
        /// State does not accept the operation.
        State=>"invalid CDM state",
        /// Timed polls need a nonzero interval.
        Interval=>"invalid CDM poll interval",
        /// No FIFOs active or a FIFO depth cannot be encoded.
        Depth=>"invalid CDM FIFO depths",
        /// Bytes per command slot.
        Slot=>"invalid CDM slot size",
        /// Arena or upload range is too small, unaligned or not addressable.
        Buffer=>"invalid CDM DMA range",
        /// A FIFO with no allocation was selected.
        Disabled(u8)=>"CDM FIFO {} disabled",
        /// Backpressure. Poll or wait before retrying.
        Full(u8)=>"CDM FIFO {} full",
        /// Bad instruction or list length.
        Command=>"invalid CDM command list",
        /// Missing, aliased or mismatched external input.
        Reference=>"invalid CDM input reference",
        /// Ticket belongs to another arena or reset generation.
        Ticket=>"invalidated CDM ticket",
        /// Software serial number exhausted.
        Exhausted=>"CDM sequence exhausted",
    }
    /// Hardware restrictions.
    pub enum Unsupported{
        /// Expected a 2.1 or 2.2 hardware revision.
        Version(u32)=>"unsupported CDM version {:#x}",
        /// The controller owns the inline IRQ byte.
        Inline=>"client CDM interrupt",
        /// Subprograms must contain only inline data.
        Nested=>"nested CDM DMA reference",
    }
    /// Device faults require recovery.
    pub enum Fault{
        /// Hardware stopped execution.
        Interrupt{fifo:u8,status:u32}=>"CDM FIFO {fifo} IRQ {status:#x}",
        /// Completion outside the outstanding interval.
        Tag{fifo:u8,tag:u8}=>"unexpected CDM FIFO {fifo} tag {tag}",
        /// More queued entries than hardware capacity.
        Pending(u16)=>"CDM invalid pending count {}",
        /// Configured field failed to latch.
        Readback(usize)=>"CDM readback failure at {:#x}",
    }
}
