//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// The processor to answer our link state.
        Link => "the AOSS to acknowledge the link",
        /// The processor to open its side of the channel.
        Remote => "the AOSS to open the channel",
        /// The processor to answer our channel state.
        Channel => "the AOSS to acknowledge the channel",
        /// The processor to take a message.
        Message => "the AOSS to take the message",
    }
    /// Request errors.
    pub enum Invalid {
        /// The channel is not open.
        State => "channel not open",
        /// Empty, too long, or with a zero byte inside.
        Message => "message",
        /// The debug clock has no rate.
        Rate => "the debug clock has no rate",
    }
    /// Unknown firmware.
    pub enum Unsupported {
        /// Not a mailbox descriptor.
        Magic(u32) => "descriptor magic {:#x}",
        /// Protocol version.
        Version(u32) => "protocol version {}",
        /// The message area does not fit the message RAM.
        Layout => "message area",
    }
    /// Device faults.
    pub enum Fault {
        /// The channel failed underneath a client.
        Aoss(hw::Kind) => "AOSS channel {:?}",
    }
}
pub(crate) fn fault(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Aoss(k)),
    }
}
