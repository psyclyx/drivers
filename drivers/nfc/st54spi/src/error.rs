//! Controller errors and wait labels.
hw::errors! {
    /// Bounded protocol waits.
    pub enum Wait {
        /// Secure-element node address.
        Block => "T=1 block",
    }
    /// Request errors.
    pub enum Invalid {
        /// Secure element requires a different state.
        State => "Secure element requires a different state",
        /// Conflicting shared-package ownership.
        Package(nfc::Error) => "package {:?}",
        /// Invalid command APDU.
        Apdu(iso7816::Error) => "APDU {:?}",
        /// Required response buffer length.
        Response(usize) => "APDU needs {} bytes",
        /// Missing or aliased GPIO outputs.
        Pins => "invalid control or select lines",
        /// Invalid SPI speed or message limit.
        Client => "Invalid SPI speed or message limit",
        /// Invalid or oversized SPI message.
        Length => "Invalid or oversized SPI message",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Control line unavailable on this variant.
        Line => "Control line unavailable on this variant",
    }
    /// Device faults.
    pub enum Fault {
        /// Invalid ISO 7816 response block.
        Frame(iso7816::Error) => "ISO 7816 {:?}",
        /// Inconsistent acknowledgment, control or sequence number.
        Sequence => "unexpected T=1 block",
        /// Waiting-time extension budget consumed.
        Extensions => "T=1 extension budget",
        /// Peer requested resynchronization. The link is ready again,
        /// but the outcome of the APDU is unknown.
        Resynchronized => "peer resynchronized",
        /// Peer requested an abort.
        Aborted => "T=1 abort",
        /// SPI transfer failed.
        Bus(hw::Kind) => "SPI {:?}",
        /// Pin operation failed.
        Pin(hw::Kind) => "pin {:?}",
    }
}
pub(crate) fn bus(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
pub(crate) fn pin(e: impl spi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Pin(k)),
    }
}
