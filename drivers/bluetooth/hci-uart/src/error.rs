//! H:4 serial, firmware and power failures.
use crate::{qca::Carried, wire::peri::Subsystem};
use bt_hci::XportError;
use hw::{Kind, error::BusError};
hw::errors! {
    /// Bounded serial operations.
    pub enum Wait {
        /// One UART transfer.
        Output=>"transmit H:4 frame",
        /// FIFO and final stop bit.
        Drain=>"serial transmitter idle",
        /// HCI command complete event.
        Command=>"HCI command completion",
        /// Expected vendor event.
        Vendor=>"HCI vendor event",
        /// Receive an event after changing the local baud.
        Speed=>"controller baud acknowledgement",
        /// Complete pending traffic before closing.
        Close=>"transport close",
        /// Wait for in-band sleep in both directions.
        Suspend=>"controller entering sleep",
        /// Answer to a WCN786x setup wake byte.
        Rouse=>"radio waking up",
        /// Answer of the WCN786x peripheral core.
        Peripheral=>"peripheral core answer",
        /// Notification that a WCN786x core runs its firmware.
        Firmware=>"peripheral firmware start",
        /// Notification that Bluetooth was started or stopped.
        Activate=>"Bluetooth subsystem change",
        /// Power indication after the wake pulse.
        Power=>"controller ready",
    }
    /// Invalid requests.
    pub enum Invalid {
        /// Incompatible protocol or lifecycle.
        State=>"H:4 lifecycle or protocol",
        /// One buffer would be too short for the fixed control path.
        Buffers=>"H:4 staging capacity",
        /// Invalid HCI header, length or packet direction.
        Frame=>"HCI frame",
        /// Caller supplied a malformed or truncated file.
        Firmware=>"Bluetooth firmware structure",
        /// Incompatible image and detected silicon.
        Version=>"Bluetooth patch version",
        /// No usable address.
        Address=>"Bluetooth address",
        /// Unsupported clock request.
        Baud=>"UART rate",
        /// Missing manual wake or invalid GPIO configuration.
        Wake=>"Bluetooth wake wiring",
        /// Invalid timeout or retry configuration.
        Policy=>"power management timing",
    }
    /// Unsupported silicon features.
    pub enum Unsupported {
        /// This image needs a different vendor loader.
        Image(u8)=>"firmware image type {:#x}",
        /// Download event mode outside the supported set.
        Mode(u8)=>"patch event mode {:#x}",
        /// The core has no firmware yet and the caller supplied none.
        Unpatched(Subsystem)=>"no firmware for the unpatched {:?} core",
        /// The caller did not grant steps carried over from WCN7850.
        Carried(Carried)=>"steps carried over from WCN7850, not granted: {:?}",
        /// SoC ID outside the published ones.
        Version(u32)=>"radio SoC ID {:#x}",
        /// No NVM for this board and no default.
        Board(u16)=>"no NVM for board {:#x}",
    }
    /// Peripheral failure.
    pub enum Fault {
        /// Serial provider failure.
        Serial(Kind)=>"UART failure {:?}",
        /// Count exceeds the submitted prefix.
        Count=>"invalid UART count",
        /// Invalid H:4 packet indicator.
        Indicator(u8)=>"H:4 indicator {:#x}",
        /// Declared packet does not fit. The body will be discarded.
        Length(usize)=>"H:4 packet length {}",
        /// Invalid HCI reply.
        Reply=>"malformed controller response",
        /// An HCI command or firmware chunk failed.
        Status(u8)=>"controller status {:#x}",
        /// HCI hardware error event.
        Hardware(u8)=>"controller hardware error {:#x}",
        /// Wake retransmissions exhausted.
        Wake=>"in-band wake unanswered",
        /// The platform refused a resource transition.
        Power=>"radio power request",
        /// GPIO operation failed.
        Gpio=>"Bluetooth GPIO request",
        /// Controller failed to retain the requested address.
        Address=>"controller address mismatch",
    }
}

pub(crate) fn serial(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        other => Fault::Serial(other).into(),
    }
}
pub(crate) fn gpio(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        _ => Fault::Gpio.into(),
    }
}
pub(crate) const fn transport(e: Error) -> XportError {
    match e {
        Error::Gone => XportError::Gone,
        Error::Timeout { .. } | Error::Device(Fault::Wake | Fault::Serial(Kind::Timeout)) => {
            XportError::Timeout
        }
        Error::Invalid(Invalid::State) => XportError::NotOpen,
        Error::Invalid(Invalid::Frame | Invalid::Buffers)
        | Error::Device(Fault::Indicator(_) | Fault::Length(_) | Fault::Reply | Fault::Count) => {
            XportError::Corrupt
        }
        Error::Unsupported(_) => XportError::NoEndpoint,
        _ => XportError::Io,
    }
}
