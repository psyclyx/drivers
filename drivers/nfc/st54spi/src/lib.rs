//! # halos-st54spi
//!
//! ST54 secure-element SPI transport and power sequencing.
//!
//! ## Layers
//!
//! [`pins`] abstracts logical GPIO and pin-mux operations. [`wire`]
//! checks independent message limits. [`GpioPins::selected`] joins
//! GPIO chip select and MOSI control on a single pin bank.
//! [`Controller`] submits byte-wide
//! messages to an existing [`spi::Spi`] master. [`shared`] binds shared
//! power and reset claims. [`t1::Card`] adds GTO framing, size negotiation,
//! block retries and one command APDU at a time.
//!
//! ## Who owns what
//!
//! Supply the client, power variant, optional enable pin, pin mux,
//! adapter and clock configuration. The host owns applications, command
//! authorization, logical channels, APDU routing and secure erasure
//! of staging and result buffers. The controller retains sequence
//! counters and reset metadata without storing APDUs.
//!
//! ## Concurrency contract
//!
//! Serialize all operations on the element, including any reset shared
//! with NFC. Use [`Release::Retain`] when the other client still needs
//! power. Reset and chip-enable transitions require exclusive ownership.
//! Do not record production SPI traffic.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | st54spi_probe, st54spi_parse_dt |
//! | handoff | handoff | already powered by another user |
//! | start | start | st54spi_open |
//! | reset | power_on, pulse_enable | st54spi_power_on, ST54SPI_CHIP_EN_PULSE_RESET |
//! | run | message, read, write | st54spi_message, st54spi_sync_read, st54spi_sync_write |
//! | session | t1::Link::start, exchange | AOSP se_gto_open, se_gto_apdu_transmit |
//! | stop | stop | st54spi_release |
//! | recover | recover | release and reopen |
//!
//! ## Wiring it into a kernel
//!
//! Select the GPIO polarity and pin modes outside the driver. Leave
//! the ST54L MOSI line parked between writes. Use one message for phases
//! sharing a CS assertion. On a failed or cancelled message, recover the
//! adapter and call [`Controller::recover`] before sending new data.
//! For a GTO client call [`t1::Link::recover`] instead. On a shared
//! module use one [`nfc::Package`], claim [`nfc::Endpoint::Element`]
//! and use [`Controller::shared`] or [`t1::Card::shared`] throughout.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod pins;
#[cfg(kani)]
mod proofs;
pub mod shared;
pub mod t1;
pub mod wire;
pub use ctrl::{Config, Controller, Power, Release, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use pins::{GpioPins, Pins, Signal};
pub use wire::Counts;
/// Diagnostic name.
pub const DEVICE: &str = "st54spi";
