//! On-the-wire data of USB Attached SCSI (UAS 1.0, T10/2095-D;
//! `include/linux/usb/uas.h`): the Information Units carried on the
//! command and status pipes, and the Pipe Usage class descriptor that
//! names the four bulk endpoints. Pure encode/decode over bytes, usable
//! without the driver (a packet-capture reader, a fuzzer, the model).
//!
//! Every multi-byte field of an IU is big-endian (SAM byte order), unlike
//! the USB descriptors around them.

pub mod desc;
pub mod iu;

pub use desc::{PipeId, PipeUsage};
pub use iu::{
    CommandIu, HostIu, IuError, ResponseCode, ResponseIu, SenseIu, StatusIu, TaskAttribute,
    TaskManagementIu, TmFunction,
};

/// Interface class/subclass/protocol triple of a UAS altsetting
/// (`USB_CLASS_MASS_STORAGE`, `USB_SC_SCSI`, `USB_PR_UAS`).
pub mod class {
    /// `USB_CLASS_MASS_STORAGE`.
    pub const MASS_STORAGE: u8 = 0x08;
    /// `USB_SC_SCSI`.
    pub const SUBCLASS_SCSI: u8 = 0x06;
    /// `USB_PR_BULK`: the Bulk-Only altsetting a UAS device also offers.
    pub const PROTOCOL_BULK: u8 = 0x50;
    /// `USB_PR_UAS`.
    pub const PROTOCOL_UAS: u8 = 0x62;
}

/// IU identifiers (`IU_ID_*`).
pub mod iu_id {
    /// Command IU (host to device, command pipe).
    pub const COMMAND: u8 = 0x01;
    /// Sense IU (device to host, status pipe). Linux calls it `IU_ID_STATUS`.
    pub const STATUS: u8 = 0x03;
    /// Response IU (device to host, status pipe).
    pub const RESPONSE: u8 = 0x04;
    /// Task Management IU (host to device, command pipe).
    pub const TASK_MGMT: u8 = 0x05;
    /// Read Ready IU (device to host, status pipe; USB 2 only).
    pub const READ_READY: u8 = 0x06;
    /// Write Ready IU (device to host, status pipe; USB 2 only).
    pub const WRITE_READY: u8 = 0x07;
}

/// `MAX_CMNDS`: the stream count Linux asks for and the size of its tag
/// table (`uas.c`).
pub const MAX_CMNDS: u16 = 256;

/// `SCSI_SENSE_BUFFERSIZE`: sense bytes Linux keeps (and the size of the
/// sense array in `struct sense_iu`).
pub const SENSE_BUFFERSIZE: usize = 96;
