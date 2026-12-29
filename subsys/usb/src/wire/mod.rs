//! On-the-wire data: the chapter 9 SETUP packet and standard descriptors,
//! the BOS descriptor set, string descriptors, the hub class (chapter 11)
//! descriptors, status words and requests, HID over USB (feature `hid`:
//! the class requests' setup packets; the codecs are `halos-hid`'s), and
//! the mass-storage Bulk-Only wrappers.
//!
//! Everything here is a pure encode/decode over bytes, usable without the
//! rest of the crate (a packet-capture reader, a fuzzer or a device model
//! wants only this). Layouts cite the USB 2.0 / 3.2 section and the Linux
//! definition (`include/uapi/linux/usb/ch9.h`, `ch11.h`, `include/linux/hid.h`).
//!
//! Byte order: USB descriptors are little-endian; every multi-byte field is
//! converted at the byte boundary.

pub mod bos;
pub mod bot;
pub mod ch9;
#[cfg(feature = "hid")]
pub mod hid;
pub mod hub;
pub mod string;

pub use bos::{BosDescriptor, BosSet, DeviceCapability, SsCapability, Usb2Extension};
pub use bot::{Cbw, Csw, CswStatus};
pub use ch9::{
    ConfigDescriptor, DescriptorHeader, DescriptorHeaders, DescriptorIter, DeviceDescriptor,
    EndpointDescriptor, InterfaceAssociation, InterfaceDescriptor, SetupPacket, Speed,
    SsEndpointCompanion, TransferKind, descriptor, feature, request,
};
#[cfg(feature = "hid")]
pub use hid::{HidDescriptor, KeyEvent, KeyEvents, KeyboardReport, MouseReport};
pub use hub::{HubCharacteristics, HubDescriptor, HubStatus, PortChange, PortStatus, port_feature};
pub use string::StringDescriptor;
