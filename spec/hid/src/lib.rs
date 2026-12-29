//! # halos-hid
//!
//! The parts of the HID class specification (USB "Device Class Definition
//! for HID" 1.11, and the "HID Usage Tables") that do not depend on the
//! transport: a report descriptor means the same over USB, I2C, Bluetooth
//! or a virtio-input device, and so do report types, the class requests,
//! the boot-protocol reports and the usage pages. Pure codecs over bytes;
//! no device, no waiting, no `Hal`.
//!
//! A transport driver (`halos-i2c-hid`, `halos-usb`'s `hid` feature) moves
//! the bytes; this crate says what they mean.
//!
//! | Module | Contents | Spec | Linux |
//! |--------|----------|------|-------|
//! | [`item`] | the report-descriptor item tokenizer: [`Item`], [`Items`], the item tags | HID 1.11 §6.2.2 | `hid_fetch_item` |
//! | [`report`] | [`ReportType`], [`Report`], [`ReportSizes`]: every report a descriptor defines and its length | HID 1.11 §6.2.2.4–7 | `hid_parser_global`/`hid_add_field` sizes, `hid_report_len` |
//! | [`class`] | [`Request`] (GET/SET_REPORT, IDLE, PROTOCOL), [`Protocol`], descriptor types, [`HidDescriptor`] | HID 1.11 §6.2.1, §7.1–7.2 | `HID_REQ_*`, `struct hid_descriptor` |
//! | [`usage`] | usage pages and the common usages | HID Usage Tables 1.5 | `HID_UP_*`, `HID_GD_*` |
//! | [`boot`] | the boot keyboard and mouse reports, LED bits, key-transition diffing, the keyboard usage → Linux keycode table | HID 1.11 Appendix B | `usbkbd.c`, `usbmouse.c` |
//!
//! ## Verification
//!
//! Every codec has a proptest against a model (`tests/prop.rs`) and the
//! bounded ones a Kani harness (`src/proofs.rs`): the tokenizer tiles any
//! input, the size scan is total, report types and boot reports round-trip.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod boot;
pub mod class;
pub mod item;
pub mod report;
pub mod usage;

#[cfg(kani)]
mod proofs;

pub use boot::{KeyEvent, KeyEvents, KeyboardReport, MouseReport};
pub use class::{HidDescriptor, Protocol, Request};
pub use item::{Item, ItemType, Items, Truncated};
pub use report::{HID_MIN_BUFFER_SIZE, Report, ReportSizes, ReportType, ScanError};
pub use usage::Usage;
