//! Pablo queue errors.
hw::errors! {
    /// Bounded hardware transitions.
    pub enum Wait{
        /// Command pop and preload engines quiescing.
        Locked=>"Pablo command pop lock",
        /// Soft reset request clearing.
        Reset=>"Pablo software reset",
        /// Last frame of a burst.
        Frame=>"Pablo frame completion",
    }
    /// Rejected configuration or caller action.
    pub enum Invalid{
        /// Wrong controller phase.
        State=>"Pablo state",
        /// An earlier image is still owned by hardware.
        Busy=>"Pablo image still active",
        /// No pending frame or unrelated IRQ.
        Identity=>"Pablo frame identity",
        /// Invalid mask, address interpretation or IP selection.
        Config=>"Pablo configuration",
        /// Fast readout count exceeds the hardware profile.
        Count=>"Pablo burst length",
        /// Command data cannot reach the specified register.
        Register(usize)=>"Pablo register offset {:#x}",
        /// Empty command image.
        Empty=>"Pablo empty register image",
        /// Loader storage is too small or unreachable.
        Mapping=>"Pablo loader mapping",
        /// Image needs more C-loader headers.
        Space=>"Pablo loader capacity",
        /// Invalid C-loader header or mode.
        Header=>"Pablo C-loader header",
    }
    /// Incompatible silicon.
    pub enum Unsupported{
        /// Unexpected IP version. No programming is attempted.
        Version(u32)=>"Pablo IP version {:#x}",
    }
    /// Hardware failure.
    pub enum Fault{
        /// Register readback disagreed with the requested setup.
        Readback(usize)=>"Pablo register readback at {:#x}",
        /// Unexpected command queue occupancy.
        Occupancy(u8)=>"Pablo active entries {}",
        /// Device reported completion under the wrong frame ID.
        Frame(u16)=>"Pablo hardware frame {}",
        /// Fatal hardware source, with all latched bank bits.
        Interrupt(crate::Masks)=>"Pablo fault {:?}",
    }
}
