//! # halos-spi-nor
//!
//! What every SPI NOR flash says about itself and how a host talks to it,
//! as pure functions: the JEDEC JESD216 Serial Flash Discoverable
//! Parameters (SFDP) of Linux `drivers/mtd/spi-nor/sfdp.c`, the command
//! set of `include/linux/mtd/spi-nor.h`, and the read, page program and
//! erase command selection of `drivers/mtd/spi-nor/core.c`. No registers,
//! no waiting, no allocation: a `spec` crate (one external specification)
//! that any SPI controller driver uses to drive the flash behind it
//! (`halos-intel-spi` is the first).
//!
//! | Module | Contents | Linux |
//! |--------|----------|-------|
//! | [`opcode`] | `SPINOR_OP_*`, the status register bits, the 3-byte → 4-byte opcode tables | `spi-nor.h`, `spi_nor_convert_3to4_*` |
//! | [`proto`] | protocols, `SNOR_HWCAPS_*`, read/program command descriptions, best-command selection | `spi_nor_select_read`, `spi_nor_select_pp` |
//! | [`sfdp`] | the SFDP header and parameter headers, the BFPT decoded into [`sfdp::Params`], the 4BAIT, [`sfdp::parse`] over an image | `spi_nor_parse_sfdp`, `spi_nor_parse_bfpt`, `spi_nor_parse_4bait` |
//! | [`smpt`] | the Sector Map table: detection commands, the map in use, its regions | `spi_nor_parse_smpt`, `spi_nor_get_map_in_use`, `spi_nor_init_non_uniform_erase_map` |
//! | [`erase`] | erase types, the erase map, uniform selection, the erase planner | `spi_nor_select_uniform_erase`, `spi_nor_find_best_erase_type`, `spi_nor_init_erase_cmd_list` |
//!
//! ## Using it from a controller driver
//!
//! ```
//! use spi_nor::{proto::{Hwcaps, select_read}, sfdp};
//!
//! # let mut image = [0u8; 16 + 36];
//! # image[..8].copy_from_slice(&[b'S', b'F', b'D', b'P', 0, 1, 0, 0xff]);
//! # let bfpt = sfdp::ParamHeader { id: 0xff00, minor: 0, major: 1, length: 9, pointer: 16 };
//! # image[8..16].copy_from_slice(&bfpt.encode());
//! # for (i, d) in [(1, 0xfff0_20e5u32), (2, 0x07ff_ffff), (8, 0xd810_200c)] {
//! #     image[12 + 4 * i..16 + 4 * i].copy_from_slice(&d.to_le_bytes());
//! # }
//! // `image`: RDSFDP from address 0 (the controller's job)
//! let parsed = sfdp::parse(&image).unwrap();  // header → latest BFPT → 4BAIT
//! let mut p = parsed.params;
//! let ctrl = Hwcaps::READ | Hwcaps::READ_FAST | Hwcaps::PP;
//! let read = select_read(Hwcaps(p.hwcaps.0 & ctrl.0)).and_then(|b| p.read(b)).unwrap();
//! assert_eq!(read.opcode, 0x0b);
//! p.erase.retain(|t| t.opcode == 0x20 || t.opcode == 0xd8); // what the controller can issue
//! let erase = p.erase.select_uniform(true).unwrap();         // MTD_SPI_NOR_USE_4K_SECTORS
//! assert_eq!(erase.size, 4096);
//! for step in p.erase.plan(0x1000, 0x3000) {
//!     let step = step.unwrap();                // one erase command: opcode, addr, size
//!     assert_eq!(step.opcode, 0x20);
//! }
//! ```
//!
//! ## Verification
//!
//! Unit tests, proptests against independent encoders (`tests/prop.rs`)
//! and Kani harnesses (`src/proofs.rs`); see the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod erase;
pub mod opcode;
pub mod proto;
pub mod sfdp;
pub mod smpt;

#[cfg(kani)]
mod proofs;

pub use erase::{EraseMap, EraseType, Plan, PlanError, Region, Step};
pub use proto::{Hwcaps, PpCmd, Proto, ReadCmd};
pub use sfdp::{Params, Parsed, SfdpError};
