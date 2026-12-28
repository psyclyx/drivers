//! Transport, firmware and charging errors.
hw::errors! {
    /// Bounded waits and discarded messages.
    pub enum Wait{
        /// Space in the packet channel.
        Send=>"PMIC GLINK transmit space",
        /// Battery manager property.
        Property=>"PMIC GLINK property response",
        /// Telemetry or adapter object buffer.
        Buffer=>"PMIC GLINK buffer response",
        /// UCSI mailbox access.
        Ucsi=>"PMIC GLINK UCSI response",
        /// Alternate mode acknowledgement.
        Altmode=>"PMIC GLINK altmode response",
        /// ADC conversion.
        Adc=>"PMIC GLINK ADC response",
        /// Charger log.
        Log=>"PMIC GLINK log response",
        /// UFCS handshake with the adapter.
        Handshake=>"UFCS handshake",
        /// UFCS adapter objects.
        Offers=>"UFCS adapter objects",
        /// UFCS adapter ready for a new request.
        Ready=>"UFCS power ready",
        /// UFCS protocol exit.
        Exit=>"UFCS exit",
        /// Message that matches no request or service.
        Unexpected=>"Unexpected PMIC GLINK message",
        /// Late reply to an earlier request.
        Late=>"late PMIC GLINK reply",
        /// Fast charge shutdown step.
        Shutdown=>"Fast charge shutdown",
    }
    /// Caller errors.
    pub enum Invalid{
        /// Receive storage smaller than the largest message.
        Storage=>"PMIC GLINK receive storage is too small",
        /// Not started, or on the other channel.
        State=>"PMIC GLINK is not ready",
        /// Impossible electrical limits.
        Limits=>"invalid charging limits",
        /// Not the voltage of one cell. It can be a pack voltage.
        CellVoltage(u32)=>"{} uV is not a cell voltage",
        /// Setpoint above the configured limits.
        Setpoint{mv:u32,ma:u32}=>"setpoint {mv} mV {ma} mA is outside the limits",
        /// Setpoint not offered by the adapter.
        Offer=>"adapter does not offer the setpoint",
        /// Property that changes a power path. Use its checked function.
        Guarded(u32)=>"property {} has a checked function",
        /// The fast charge session must be ended first.
        Session=>"fast charge session is not in the required phase",
        /// Port above the four supported ones.
        Port(u8)=>"invalid Type-C port {}",
    }
    /// Missing firmware features.
    pub enum Unsupported{
        /// UCSI revision without a known mailbox layout.
        Ucsi(u16)=>"unsupported UCSI version {:#06x}",
        /// The adapter lists no programmable output.
        Adapter=>"adapter has no programmable output",
    }
    /// Firmware, transport and protection failures.
    pub enum Fault{
        /// Channel failure.
        Transport(hw::Kind)=>"PMIC GLINK transport {:?}",
        /// Response with the wrong length or fields.
        Response=>"malformed PMIC GLINK response",
        /// An earlier reply to the same request is still owed, so a new
        /// one could not be told from it. Retry later or restart the
        /// channel.
        Unsynchronised=>"an earlier PMIC GLINK reply is still owed",
        /// Nonzero firmware result.
        Status(u32)=>"PMIC GLINK firmware status {:#x}",
        /// Written value did not read back.
        Verify(u32)=>"property {} readback differs",
        /// Charging stopped by a limit. The path is confirmed open.
        Tripped(crate::Trip)=>"fast charge stopped by {:?}",
        /// Charging stopped, but the path could not be confirmed open.
        /// Cut VBUS or the battery path by other means.
        Unconfirmed=>"fast charge path is not confirmed open",
    }
}
