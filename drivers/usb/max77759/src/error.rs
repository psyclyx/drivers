//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// TCPCI initialization.
        Ready => "TCPCI initialization",
        /// MAXQ reply interrupt.
        Maxq => "connector classification",
        /// packet transmission.
        Transmit => "packet transmission",
    }
    /// Request errors.
    pub enum Invalid {
        /// port not running.
        State => "port not running",
        /// Connector measurement needs an isolated, idle port.
        Powered => "port in use",
        /// transmission in progress.
        Busy => "transmission in progress",
        /// unserviced receive or transmit alert.
        Receive => "unserviced receive or transmit alert",
        /// invalid voltage threshold.
        Threshold => "invalid voltage threshold",
        /// no stable termination on the selected line.
        Orientation => "no stable termination on the selected line",
        /// orientation cannot change while supplying VCONN.
        Vconn => "orientation cannot change while supplying VCONN",
        /// Conflicting discharge and source paths.
        Sourcing => "incompatible power path",
        /// Invalid AUX power level or aliased external control lines.
        Aux => "invalid AUX configuration",
        /// Detection mask or state.
        Detection => "invalid detector configuration",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// FRS and automatic discharge unavailable on this silicon.
        Power => "extended power control unavailable",
        /// Unknown port product.
        Product(u8) => "unknown product {:#04x}",
    }
    /// Device faults.
    pub enum Fault {
        /// The external inhibit or GPIO operation failed.
        Switch(hw::Kind) => "external path ({:?})",
        /// Failed readback of the external booster control.
        Boost(u8) => "unexpected EXTBST_CTRL {:#04x}",
        /// Failed readback of the sideband switch control.
        Sbu(u8) => "unexpected SBUSW_CTRL {:#04x}",
        /// MAXQ response opcode, channel set or result was invalid.
        Reply => "unexpected MAXQ response",
        /// I²C adapter failure.
        Bus(i2c::ErrorKind) => "I²C {:?}",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
