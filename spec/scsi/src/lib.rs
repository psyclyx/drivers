//! # halos-scsi
//!
//! The SCSI block-command subset a transport driver in this workspace needs
//! (USB Bulk-Only Transport and UAS now; AHCI ATAPI and RAID HBAs later),
//! as pure codecs: command descriptor blocks are built into a 16-byte
//! array, responses are decoded field by field through
//! [`hw::ByteSource`], so the same accessor runs over a `DmaBuffer`
//! the device wrote and over a `&[u8]` in a test.
//!
//! Names follow `include/scsi/scsi_proto.h`, `include/scsi/scsi_common.h`
//! and `drivers/scsi/scsi_common.c`; every rule that is Linux's rather than
//! the standard's (sense normalisation, descriptor search, the LUN
//! encoding of `int_to_scsilun`) cites the function.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`cdb`] | Opcodes and CDB builders: TEST UNIT READY, INQUIRY, REQUEST SENSE, READ CAPACITY (10)/(16), READ/WRITE (10)/(16), SYNCHRONIZE CACHE (10), MODE SENSE (6)/(10), START STOP UNIT, PREVENT ALLOW MEDIUM REMOVAL, REPORT LUNS, UNMAP and SECURITY PROTOCOL IN/OUT; each with its data direction and length |
//! | [`sense`] | Sense keys, `scsi_normalize_sense`, `scsi_sense_desc_find`, fixed-format sense construction |
//! | [`inquiry`] | Standard INQUIRY data |
//! | [`vpd`] | Supported pages, Block Limits and Logical Block Provisioning |
//! | [`transfer`] | Capacity and length checked READ/WRITE sequences |
//! | [`unmap`] | Checked UNMAP lists and per-command limits |
//! | [`capacity`] | READ CAPACITY (10) and (16) parameter data |
//! | [`mode`] | MODE SENSE (6)/(10) headers, the write-protect bit, the Caching page |
//! | [`status`] | SAM status codes |
//! | [`lun`] | The 8-byte LUN field (`int_to_scsilun`/`scsilun_to_int`) |
//!
//! ## Who owns what
//!
//! All codecs operate on values. A transfer plan owns a cursor, with no
//! data buffer or transport. A transport builds a [`cdb::Command`], moves its bytes into
//! whatever wrapper its protocol wants, and hands the device's reply to the
//! decoders.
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
//! Not a device driver; see the `storage` feature of `halos-usb` for the transport that
//! carries these commands and the disk probe sequence built from them.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod capacity;
pub mod cdb;
pub mod inquiry;
pub mod lun;
pub mod mode;
pub mod sense;
pub mod status;
pub mod transfer;
pub mod unmap;
pub mod vpd;

#[cfg(kani)]
mod proofs;

pub use capacity::{Capacity, ReadCapacity10, ReadCapacity16};
pub use cdb::{Cdb, Command, Direction, opcode};
pub use inquiry::{Inquiry, PeripheralType};
pub use lun::Lun;
pub use mode::{CachingPage, ModeHeader};
pub use sense::{Sense, SenseKey, fixed_sense};
pub use status::Status;
