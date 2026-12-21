//! Power service, port and timing failures.
hw::errors! {
    /// Caller configuration or lifecycle error.
    pub enum Invalid{
        /// No such port in this domain.
        Port(usize)=>"invalid CSI PHY port {}",
        /// A domain needs one to 32 receivers.
        Count=>"invalid receiver count",
        /// A reset bit exceeds the register or belongs to two channels.
        Reset(u8)=>"invalid or reused reset bit {}",
        /// Port in the wrong stage.
        State=>"invalid CSI PHY stage",
        /// This layout requires consecutive lanes in native order.
        Lanes=>"invalid receiver lanes",
        /// Requested line rate outside the selected table.
        Rate=>"invalid receiver rate",
        /// Tuning would affect another slice or a reserved register.
        Trim=>"invalid CSI analog trim",
        /// Companion lock must have a positive, representable settling period.
        Interval=>"invalid CSI companion settling interval",
        /// A different bias mode is in use.
        Busy=>"incompatible active CSI bias",
    }
    /// Hardware-specific constraints.
    pub enum Unsupported{
        /// This revision does not expose the requested mode.
        Mode=>"unsupported CSI PHY mode",
        /// Unknown 5.2 stepping.
        Revision(u8)=>"unsupported CSI PHY revision {}",
    }
    /// Hardware or isolation provider errors.
    pub enum Fault{
        /// Caller-supplied service rejected a gate vote.
        Power(i32)=>"CSI isolation service returned {}",
        /// Requested reset state did not latch.
        Reset(u32)=>"CSI reset register {:#x}",
        /// Lane configuration readback mismatch.
        Slice(u32)=>"CSI slice readback {:#x}",
        /// Bias readback mismatch.
        Bias(u32)=>"CSI bias readback {:#x}",
    }
}
