//! Service rejection, delivery failure and protocol diagnostics.
hw::errors! {
    /// Service wait labels.
    pub enum Wait{
        /// Queue one packet.
        Send=>"GSA transmit",
        /// Receive its response.
        Reply=>"GSA reply",
    }
    /// Local request failures.
    pub enum Invalid{
        /// Wrong phase or a request is already outstanding.
        State=>"GSA transaction phase",
        /// Command is not supported by this target.
        Command=>"GSA service command",
        /// Missing polling interval.
        Timing=>"GSA polling interval",
    }
    /// Errors reported by the remote or its transport.
    pub enum Fault{
        /// Bad length, response direction, command or target state.
        Reply=>"GSA response",
        /// Nonzero remote status, preserved as returned.
        Status(u32)=>"GSA status {:#x}",
        /// Endpoint rejected access.
        Transport(hw::Kind)=>"GSA transport {:?}",
    }
}

pub(crate) fn transport(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Transport(k).into(),
    }
}
