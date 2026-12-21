//! Request, controller and hardware errors.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Debug command port readiness.
        Debug=>"PL330 debug idle",
        /// Wait for a transitioning thread to accept a kill.
        Stable=>"PL330 fault completion",
        /// Manager or channel quiescence.
        Stopped=>"PL330 thread stop",
        /// A finite transfer or cyclic period.
        Event=>"PL330 event",
    }
    /// Invalid requests.
    pub enum Invalid{
        /// Operation requires a different controller or channel state.
        State=>"invalid PL330 state",
        /// Captured during a previous power epoch or program.
        Stale=>"retired PL330 interrupt",
        /// Incorrect token or channel index.
        Channel=>"invalid PL330 channel",
        /// Invalid or unavailable event or peripheral request.
        Binding=>"invalid PL330 event or request line",
        /// Resource already in use.
        Busy=>"PL330 resource busy",
        /// Program buffer alignment, size or slot geometry.
        Program=>"invalid PL330 program storage",
        /// DMAengine request geometry.
        Transfer(dma::Invalid)=>"invalid DMA request {:?}",
        /// The transfer could access a live channel program.
        Alias=>"DMA payload aliases PL330 instructions",
        /// Bus address cannot be represented.
        Address=>"invalid PL330 bus address",
        /// Zero polling interval.
        Poll=>"invalid PL330 poll interval",
    }
    /// Hardware or encoding limits.
    pub enum Unsupported{
        /// Not an Arm PL330.
        Identity=>"not a PL330 PrimeCell",
        /// Unavailable channel, event or request line.
        Mask=>"unavailable PL330 resource",
        /// FIFO width or burst exceeds available buffering.
        Burst=>"unsupported PL330 request width or burst",
        /// A single channel program cannot switch upper address words.
        Window=>"PL330 transfer crosses an address window",
        /// The instruction stream exceeds the selected slot.
        Capacity=>"PL330 program exceeds capacity",
        /// A loop body or cyclic period count does not fit the ISA.
        Loop=>"PL330 loop exceeds encoding limits",
    }
    /// Hardware failures.
    pub enum Fault{
        /// Manager fault type.
        Manager(u32)=>"PL330 manager fault {:#x}",
        /// Channel fault type.
        Channel {id:u8,kind:u32}=>"PL330 channel {id} fault {kind:#x}",
        /// Unexpected state encoding.
        Thread(u32)=>"invalid PL330 thread state {:#x}",
        /// A control register failed to latch.
        Readback {offset:usize,wanted:u32,got:u32}=>"PL330 register {offset:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
impl hw::amba::AmbaVocab for Vocab {
    const NOT_PRIME_CELL: Unsupported = Unsupported::Identity;
}
