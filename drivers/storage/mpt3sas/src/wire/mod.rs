//! MPI 2.x messages as pure codecs over bytes (`mpi/mpi2*.h`): request
//! and reply descriptors, the doorbell-handshake messages (IOC Facts, Port
//! Facts, IOC Init), the SCSI IO and task management messages, scatter
//! gather lists, configuration pages and events. Nothing here touches a
//! register or waits; a reader of a capture or a fuzzer uses it alone.
//!
//! Every multi-byte field is little-endian, as the IOC sees it.

pub mod config;
pub mod desc;
pub mod event;
pub mod ioc;
pub mod scsi_io;
pub mod sgl;

use core::fmt;

use hw::ByteSource;

pub use desc::{ReplyDescriptor, RequestDescriptor};
pub use scsi_io::Outcome;
pub use sgl::SgeFormat;

/// `MPI2_FUNCTION_*` (`mpi2.h`).
pub mod function {
    /// `MPI2_FUNCTION_SCSI_IO_REQUEST`.
    pub const SCSI_IO_REQUEST: u8 = 0x00;
    /// `MPI2_FUNCTION_SCSI_TASK_MGMT`.
    pub const SCSI_TASK_MGMT: u8 = 0x01;
    /// `MPI2_FUNCTION_IOC_INIT`.
    pub const IOC_INIT: u8 = 0x02;
    /// `MPI2_FUNCTION_IOC_FACTS`.
    pub const IOC_FACTS: u8 = 0x03;
    /// `MPI2_FUNCTION_CONFIG`.
    pub const CONFIG: u8 = 0x04;
    /// `MPI2_FUNCTION_PORT_FACTS`.
    pub const PORT_FACTS: u8 = 0x05;
    /// `MPI2_FUNCTION_PORT_ENABLE`.
    pub const PORT_ENABLE: u8 = 0x06;
    /// `MPI2_FUNCTION_EVENT_NOTIFICATION`.
    pub const EVENT_NOTIFICATION: u8 = 0x07;
    /// `MPI2_FUNCTION_EVENT_ACK`.
    pub const EVENT_ACK: u8 = 0x08;
    /// `MPI2_FUNCTION_RAID_SCSI_IO_PASSTHROUGH`.
    pub const RAID_SCSI_IO_PASSTHROUGH: u8 = 0x16;
    /// `MPI2_FUNCTION_SAS_IO_UNIT_CONTROL`.
    pub const SAS_IO_UNIT_CONTROL: u8 = 0x1b;
    /// `MPI2_FUNCTION_IOC_MESSAGE_UNIT_RESET` (a doorbell function).
    pub const IOC_MESSAGE_UNIT_RESET: u8 = 0x40;
    /// `MPI2_FUNCTION_HANDSHAKE` (a doorbell function).
    pub const HANDSHAKE: u8 = 0x42;
}

/// Offsets every request and reply shares (`MPI2_REQUEST_HEADER`,
/// `MPI2_DEFAULT_REPLY`).
pub mod hdr {
    /// `ChainOffset` (requests) / `MsgLength` (replies), in dwords.
    pub const CHAIN_OFFSET: usize = 0x02;
    /// `MsgLength` of a reply: its length in dwords.
    pub const MSG_LENGTH: usize = 0x02;
    /// `Function`.
    pub const FUNCTION: usize = 0x03;
    /// `MsgFlags`.
    pub const MSG_FLAGS: usize = 0x07;
    /// `VP_ID`.
    pub const VP_ID: usize = 0x08;
    /// `VF_ID`.
    pub const VF_ID: usize = 0x09;
    /// `IOCStatus` of a reply.
    pub const IOC_STATUS: usize = 0x0e;
    /// `IOCLogInfo` of a reply.
    pub const IOC_LOG_INFO: usize = 0x10;
}

/// An `IOCStatus` (`MPI2_IOCSTATUS_*`), with the log-info flag.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct IocStatus(pub u16);

impl IocStatus {
    /// `MPI2_IOCSTATUS_SUCCESS`.
    pub const SUCCESS: Self = Self(0x0000);
    /// `MPI2_IOCSTATUS_INVALID_FUNCTION`.
    pub const INVALID_FUNCTION: Self = Self(0x0001);
    /// `MPI2_IOCSTATUS_BUSY`.
    pub const BUSY: Self = Self(0x0002);
    /// `MPI2_IOCSTATUS_INVALID_SGL`.
    pub const INVALID_SGL: Self = Self(0x0003);
    /// `MPI2_IOCSTATUS_INTERNAL_ERROR`.
    pub const INTERNAL_ERROR: Self = Self(0x0004);
    /// `MPI2_IOCSTATUS_INSUFFICIENT_RESOURCES`.
    pub const INSUFFICIENT_RESOURCES: Self = Self(0x0006);
    /// `MPI2_IOCSTATUS_INVALID_FIELD`.
    pub const INVALID_FIELD: Self = Self(0x0007);
    /// `MPI2_IOCSTATUS_INVALID_STATE`.
    pub const INVALID_STATE: Self = Self(0x0008);
    /// `MPI2_IOCSTATUS_CONFIG_INVALID_ACTION`.
    pub const CONFIG_INVALID_ACTION: Self = Self(0x0020);
    /// `MPI2_IOCSTATUS_CONFIG_INVALID_TYPE`.
    pub const CONFIG_INVALID_TYPE: Self = Self(0x0021);
    /// `MPI2_IOCSTATUS_CONFIG_INVALID_PAGE`.
    pub const CONFIG_INVALID_PAGE: Self = Self(0x0022);
    /// `MPI2_IOCSTATUS_CONFIG_INVALID_DATA`.
    pub const CONFIG_INVALID_DATA: Self = Self(0x0023);
    /// `MPI2_IOCSTATUS_SCSI_RECOVERED_ERROR`.
    pub const SCSI_RECOVERED_ERROR: Self = Self(0x0040);
    /// `MPI2_IOCSTATUS_SCSI_INVALID_DEVHANDLE`.
    pub const SCSI_INVALID_DEVHANDLE: Self = Self(0x0042);
    /// `MPI2_IOCSTATUS_SCSI_DEVICE_NOT_THERE`.
    pub const SCSI_DEVICE_NOT_THERE: Self = Self(0x0043);
    /// `MPI2_IOCSTATUS_SCSI_DATA_OVERRUN`.
    pub const SCSI_DATA_OVERRUN: Self = Self(0x0044);
    /// `MPI2_IOCSTATUS_SCSI_DATA_UNDERRUN`.
    pub const SCSI_DATA_UNDERRUN: Self = Self(0x0045);
    /// `MPI2_IOCSTATUS_SCSI_IO_DATA_ERROR`.
    pub const SCSI_IO_DATA_ERROR: Self = Self(0x0046);
    /// `MPI2_IOCSTATUS_SCSI_PROTOCOL_ERROR`.
    pub const SCSI_PROTOCOL_ERROR: Self = Self(0x0047);
    /// `MPI2_IOCSTATUS_SCSI_TASK_TERMINATED`.
    pub const SCSI_TASK_TERMINATED: Self = Self(0x0048);
    /// `MPI2_IOCSTATUS_SCSI_RESIDUAL_MISMATCH`.
    pub const SCSI_RESIDUAL_MISMATCH: Self = Self(0x0049);
    /// `MPI2_IOCSTATUS_SCSI_TASK_MGMT_FAILED`.
    pub const SCSI_TASK_MGMT_FAILED: Self = Self(0x004a);
    /// `MPI2_IOCSTATUS_SCSI_IOC_TERMINATED`.
    pub const SCSI_IOC_TERMINATED: Self = Self(0x004b);
    /// `MPI2_IOCSTATUS_SCSI_EXT_TERMINATED`.
    pub const SCSI_EXT_TERMINATED: Self = Self(0x004c);
    /// `MPI2_IOCSTATUS_FLAG_LOG_INFO_AVAILABLE`.
    pub const FLAG_LOG_INFO_AVAILABLE: u16 = 0x8000;
    /// `MPI2_IOCSTATUS_MASK`.
    pub const MASK: u16 = 0x7fff;

    /// The status without the log-info flag.
    #[inline]
    #[must_use]
    pub const fn code(self) -> Self {
        Self(self.0 & Self::MASK)
    }
    /// `IOCLogInfo` carries something.
    #[inline]
    #[must_use]
    pub const fn log_info_available(self) -> bool {
        self.0 & Self::FLAG_LOG_INFO_AVAILABLE != 0
    }
    /// `MPI2_IOCSTATUS_SUCCESS` (ignoring the log-info flag).
    #[inline]
    #[must_use]
    pub const fn is_success(self) -> bool {
        self.0 & Self::MASK == 0
    }
    /// The Linux name, when it has one this crate uses.
    #[must_use]
    pub const fn name(self) -> Option<&'static str> {
        Some(match self.0 & Self::MASK {
            0x0000 => "SUCCESS",
            0x0001 => "INVALID_FUNCTION",
            0x0002 => "BUSY",
            0x0003 => "INVALID_SGL",
            0x0004 => "INTERNAL_ERROR",
            0x0006 => "INSUFFICIENT_RESOURCES",
            0x0007 => "INVALID_FIELD",
            0x0008 => "INVALID_STATE",
            0x0020 => "CONFIG_INVALID_ACTION",
            0x0021 => "CONFIG_INVALID_TYPE",
            0x0022 => "CONFIG_INVALID_PAGE",
            0x0023 => "CONFIG_INVALID_DATA",
            0x0040 => "SCSI_RECOVERED_ERROR",
            0x0042 => "SCSI_INVALID_DEVHANDLE",
            0x0043 => "SCSI_DEVICE_NOT_THERE",
            0x0044 => "SCSI_DATA_OVERRUN",
            0x0045 => "SCSI_DATA_UNDERRUN",
            0x0046 => "SCSI_IO_DATA_ERROR",
            0x0047 => "SCSI_PROTOCOL_ERROR",
            0x0048 => "SCSI_TASK_TERMINATED",
            0x0049 => "SCSI_RESIDUAL_MISMATCH",
            0x004a => "SCSI_TASK_MGMT_FAILED",
            0x004b => "SCSI_IOC_TERMINATED",
            0x004c => "SCSI_EXT_TERMINATED",
            _ => return None,
        })
    }
}

impl fmt::Debug for IocStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl fmt::Display for IocStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.name() {
            Some(n) => write!(f, "{n} ({:#06x})", self.0),
            None => write!(f, "IOCStatus {:#06x}", self.0),
        }
    }
}

/// The fields every reply has (`MPI2_DEFAULT_REPLY`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReplyHeader {
    /// `Function`.
    pub function: u8,
    /// `MsgLength`, in dwords.
    pub msg_length: u8,
    /// `IOCStatus`.
    pub ioc_status: IocStatus,
    /// `IOCLogInfo`.
    pub log_info: u32,
}

impl ReplyHeader {
    /// Bytes of a default reply.
    pub const SIZE: usize = 0x14;

    /// Decode the header of a reply frame (zeros past the end of `b`).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            function: get8(b, hdr::FUNCTION),
            msg_length: get8(b, hdr::MSG_LENGTH),
            ioc_status: IocStatus(get16(b, hdr::IOC_STATUS)),
            log_info: get32(b, hdr::IOC_LOG_INFO),
        }
    }
}

/// A byte, or zero past the end.
#[inline]
pub(crate) fn get8<B: ByteSource + ?Sized>(b: &B, at: usize) -> u8 {
    if at < b.len() { b.u8_at(at) } else { 0 }
}
/// A little-endian `u16`, or zero past the end.
#[inline]
pub(crate) fn get16<B: ByteSource + ?Sized>(b: &B, at: usize) -> u16 {
    if at + 2 <= b.len() { b.u16_at(at) } else { 0 }
}
/// A little-endian `u32`, or zero past the end.
#[inline]
pub(crate) fn get32<B: ByteSource + ?Sized>(b: &B, at: usize) -> u32 {
    if at + 4 <= b.len() { b.u32_at(at) } else { 0 }
}
/// A little-endian `u64`, or zero past the end.
#[inline]
pub(crate) fn get64<B: ByteSource + ?Sized>(b: &B, at: usize) -> u64 {
    if at + 8 <= b.len() { b.u64_at(at) } else { 0 }
}
#[inline]
pub(crate) fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}
#[inline]
pub(crate) fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
#[inline]
pub(crate) fn put64(b: &mut [u8], at: usize, v: u64) {
    b[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ioc_status_bits() {
        let s = IocStatus(0x8045);
        assert!(s.log_info_available());
        assert_eq!(s.code(), IocStatus::SCSI_DATA_UNDERRUN);
        assert!(!s.is_success());
        assert!(IocStatus(0x8000).is_success());
        assert_eq!(
            std::format!("{}", IocStatus::SCSI_DEVICE_NOT_THERE),
            "SCSI_DEVICE_NOT_THERE (0x0043)"
        );
        assert_eq!(std::format!("{}", IocStatus(0x77)), "IOCStatus 0x0077");
    }

    #[test]
    fn reply_header() {
        let mut b = [0u8; 20];
        b[2] = 5;
        b[3] = function::CONFIG;
        put16(&mut b, 0x0e, 0x22);
        put32(&mut b, 0x10, 0xdead_beef);
        let h = ReplyHeader::parse(&b[..]);
        assert_eq!(h.function, function::CONFIG);
        assert_eq!(h.msg_length, 5);
        assert_eq!(h.ioc_status, IocStatus::CONFIG_INVALID_PAGE);
        assert_eq!(h.log_info, 0xdead_beef);
        // Short buffers read as zeros.
        assert_eq!(ReplyHeader::parse(&b[..4]).ioc_status, IocStatus::SUCCESS);
    }
}
