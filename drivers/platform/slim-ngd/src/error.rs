//! SLIMbus satellite failures.
hw::errors! {
    /// Bounded remote and hardware operations.
    pub enum Wait{
        /// Select instance, vote, query framer or check deferred status.
        Qmi=>"SLIMbus QMI service",
        /// First master capability.
        Capability=>"SLIMbus master capability",
        /// Satellite enumerated.
        Address=>"SLIMbus logical address",
        /// Message transmitted.
        Transmit=>"SLIMbus transmit",
        /// Correlated core or satellite reply.
        Reply=>"SLIMbus response",
    }
    /// Caller errors.
    pub enum Invalid{
        /// Operation incompatible with controller state.
        State=>"NGD lifecycle",
        /// Snapshot belongs to an earlier vote or manager session.
        Stale=>"retired NGD interrupt",
        /// Queue geometry, deadlines or selected instance.
        Config=>"NGD configuration",
        /// Message size, type or group.
        Message=>"SLIMbus request",
        /// Invalid BAM queue storage.
        Buffer=>"NGD queue memory",
        /// Mismatched or invalid pipe assignment.
        Pipes=>"NGD BAM pipe selection",
        /// Outstanding request. Drain or stop before retrying.
        Pending=>"NGD pending transaction",
    }
    /// Hardware or firmware cannot represent the requested operation.
    pub enum Unsupported{
        /// No message queue support.
        Queues=>"NGD message queues",
    }
    /// Hardware or service faults.
    pub enum Fault{
        /// QMI channel or packet failure.
        Service(hw::Kind)=>"SLIMbus QMI transport ({:?})",
        /// Remote result with service error.
        Status(u16)=>"SLIMbus QMI error {:#x}",
        /// Malformed QMI status.
        Malformed=>"SLIMbus QMI response",
        /// BAM engine failure.
        Dma(hw::Kind)=>"NGD BAM ({:?})",
        /// Invalid descriptor, length, or ownership returned.
        Completion=>"NGD BAM completion",
        /// Hardware interrupt error bits.
        Interrupt(u32)=>"NGD interrupt {:#x}",
        /// Manager rejected the request.
        Nack(u8)=>"NGD satellite NACK {:#x}",
        /// Unexpected element length or address reply.
        Reply=>"NGD response",
        /// Truncated message or invalid remaining length.
        Frame=>"NGD message length",
        /// Satellite configuration did not latch.
        Configuration=>"NGD configuration readback",
        /// Controller lost its address. Reinitialize and enumerate again.
        Restart=>"NGD lost enumeration",
    }
}
