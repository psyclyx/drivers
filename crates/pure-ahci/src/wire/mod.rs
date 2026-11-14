//! On-the-wire data: what the host and the HBA exchange through memory
//! and what the HBA and the device exchange as FISes.
//!
//! Everything here is pure encode/decode over bytes and usable without the
//! rest of the driver: a device model, a fuzzer or a tool reading a memory
//! dump of a command list can decode it with the same code the driver uses
//! to build it. Nothing here touches hardware, allocates or waits.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`taskfile`] | the ATA task file, status/error decoding, LBA28/48 encoding, signature classification |
//! | [`fis`] | Register H2D/D2H, PIO Setup and Set Device Bits FISes; the received-FIS area |
//! | [`cmd`] | command header (32 B), command table layout, PRDT entries |
//! | [`ata`] | ATA command builders (IDENTIFY, READ/WRITE DMA EXT, FPDMA QUEUED, FLUSH, SET FEATURES, READ LOG EXT, TRIM, SMART), the TRIM payload and the NCQ error log |
//! | [`identify`] | IDENTIFY DEVICE field accessors over `ByteSource`, `DeviceIdentity`, a builder for models |
//!
//! All multi-byte fields in HBA structures are little-endian (AHCI 1.3.1
//! §4.2); FIS bytes are in SATA's byte order, which is the same thing.

pub mod ata;
pub mod cmd;
pub mod fis;
pub mod identify;
pub mod taskfile;

pub use ata::{Command, NcqErrorLog, Protocol, TrimRange};
pub use cmd::{CmdHeader, CmdHeaderFields, PrdtEntry, PrdtError};
pub use fis::{D2hFis, H2dFis, PioSetupFis, SdbFis};
pub use identify::{DeviceIdentity, Identify, IdentifyBuilder};
pub use pure_hw::{ByteSource, DmaBytes};
pub use taskfile::{AtaError, DeviceClass, NcqPrio, Ready, Status, Taskfile};
