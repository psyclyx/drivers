//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// AoC request acknowledgment.
        Power => "AoC request acknowledgment",
        /// Firmware service directory.
        Boot => "Firmware service directory",
        /// Trusted management channel transmit.
        Send => "Trusted management channel transmit",
        /// Trusted management channel receive.
        Reply => "Trusted management channel receive",
        /// Room for a control command.
        ControlSend => "AoC control transmit",
        /// Matching control acknowledgment.
        ControlReply => "AoC control acknowledgment",
        /// Old ACPM reset notifications.
        Drain => "AoC reset notification drain",
        /// PCU watchdog reset completed through ACPM.
        Reset => "AoC watchdog reset",
    }
    /// Request errors.
    pub enum Invalid {
        /// AoC lifecycle.
        State => "AoC lifecycle",
        /// IPC offset or memory geometry.
        Memory => "IPC offset or memory geometry",
        /// Missing polling interval or clock divider.
        Timing => "Missing polling interval or clock divider",
        /// Invalid signed firmware layout.
        Image => "Invalid signed firmware layout",
        /// Invalid boot parameter area.
        Parameters => "Invalid boot parameter area",
        /// Invalid service index or unknown name.
        Index => "Invalid service index or unknown name",
        /// Invalid route.
        Channel => "Invalid route",
        /// Message or buffer length.
        Length => "Message or buffer length",
        /// No free heap range, allocation slot or handle.
        Capacity => "AoC allocation capacity",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown authentication header.
        Generation(u32) => "AoC image header {}",
        /// Unknown service type.
        Service(u8) => "AoC service type {}",
        /// Service lacks the requested direction.
        Direction => "Service lacks the requested direction",
        /// Wrong endpoint protocol.
        Protocol => "Wrong endpoint protocol",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware failed or restarted.
        Boot => "Firmware failed or restarted",
        /// Invalid service table layout.
        Directory => "Invalid service table layout",
        /// Empty, duplicate or unterminated service name.
        Name => "Empty, duplicate or unterminated service name",
        /// Malformed IPC region.
        Region => "Malformed IPC region",
        /// Inconsistent clock samples or a counter outside this epoch.
        Clock => "Invalid AoC clock correlation",
        /// Invalid queue count or local pointer.
        Counter => "Invalid queue count or local pointer",
        /// Malformed queue packet length.
        Length => "Malformed queue packet length",
        /// Input overwritten during ring read.
        Overwrite => "Input overwritten during ring read",
        /// Malformed hardware manager reply or unexpected state.
        Manager => "Malformed hardware manager reply or unexpected state",
        /// Manager rejection.
        Status(u32) => "AoC management error {:#x}",
        /// Control channel failure.
        Bus(hw::Kind) => "AoC control channel {:?}",
        /// Malformed control command acknowledgment.
        Control => "AoC control acknowledgment",
        /// Signed firmware refusal on the control service.
        Refused(i16) => "AoC control refusal {}",
        /// PCU watchdog rejected normal key sequence.
        Watchdog => "AoC watchdog configuration",
        /// A sensor rail did not reach the requested state.
        Sensor(u8) => "AoC sensor regulator {}",
    }
}
pub(crate) fn bus(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
