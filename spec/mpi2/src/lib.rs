//! # halos-mpi2
//!
//! The parts of the LSI/Broadcom Message Passing Interface 2.x (MPI 2.0,
//! 2.5, 2.6) that every MPI host encodes, whatever it puts behind them:
//! the 64-bit request and reply descriptors, the IOC Init request, the
//! MPI and IEEE scatter/gather elements and the SCSI IO request header.
//! The SAS HBA driver (`halos-mpt3sas`) speaks MPI natively; the MegaRAID
//! Fusion transport (`halos-megaraid-sas`) wraps its own RAID context and
//! MFI frames in the same descriptors, IOC Init and IEEE elements; a
//! device model or a capture decoder reads them with the same code.
//!
//! Names and values follow `drivers/scsi/mpt3sas/mpi/mpi2.h`,
//! `mpi2_ioc.h` and `mpi2_init.h`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`function`], [`hdr`] | `MPI2_FUNCTION_*` and the offsets every request and reply header shares |
//! | [`desc`] | request and reply descriptors: the raw word ([`desc::RequestWord`]) and the typed views |
//! | [`ioc_init`] | `MPI2_IOC_INIT_REQUEST` |
//! | [`sge`] | MPI simple/chain and IEEE simple/chain elements |
//! | [`scsi_io`] | `MPI2_SCSI_IO_REQUEST` header offsets and `Control` / `IoFlags` values |
//!
//! What is **not** here: how many elements a frame holds and how a list
//! is chained (Linux's `_base_build_sg_scmd*()` and
//! `megasas_make_sgl_fusion()` differ), IOC Facts, configuration pages,
//! events and the SCSI IO reply (one consumer, `halos-mpt3sas`), and
//! MegaRAID's RAID context, request types and MFI frames
//! (`halos-megaraid-sas`).
//!
//! ## Who owns what
//!
//! Nothing here owns anything: every type is `Copy` data and every
//! function is pure; decoders read through [`hw::ByteSource`].
//!
//! ## Concurrency contract
//!
//! No state, no locks, no atomics, no interior mutability.
//!
//! ## Waiting
//!
//! Nothing waits.
//!
//! ## Lifecycle
//!
//! Not a device driver; see `halos-mpt3sas` and `halos-megaraid-sas`.
//!
//! Every multi-byte field is little-endian, as the IOC sees it.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod desc;
pub mod ioc_init;
pub mod scsi_io;
pub mod sge;

#[cfg(kani)]
mod proofs;

pub use desc::{ReplyDescriptor, RequestDescriptor, RequestWord};
pub use ioc_init::IocInit;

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

/// Little-endian field access; reads past the end are zero.
pub(crate) mod le {
    use hw::ByteSource;

    #[inline]
    pub(crate) fn get8<B: ByteSource + ?Sized>(b: &B, at: usize) -> u8 {
        if at < b.len() { b.u8_at(at) } else { 0 }
    }
    #[inline]
    pub(crate) fn get16<B: ByteSource + ?Sized>(b: &B, at: usize) -> u16 {
        if at + 2 <= b.len() { b.u16_at(at) } else { 0 }
    }
    #[inline]
    pub(crate) fn get32<B: ByteSource + ?Sized>(b: &B, at: usize) -> u32 {
        if at + 4 <= b.len() { b.u32_at(at) } else { 0 }
    }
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
}
