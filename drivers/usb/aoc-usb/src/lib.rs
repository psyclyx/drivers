//! Google always-on compute (AoC) USB offload control service.
//!
//! ## Layers
//!
//! [`wire`] encodes the packed USB commands over [`aoc_command`] and
//! recognizes audio configurations from [`usb`]. [`ctrl`] coordinates
//! [`ipc::Packet`] queue operations with [`usb::host::IsochOffload`].
//! [`Session`] persists across temporary USB control-channel leases.
//! [`memory::Pools`] reserves the coherent xHCI SRAM and DRAM pages.
//!
//! ## Who owns what
//!
//! The USB host owns the DCBAA, contexts, ring segments and their DMA
//! mappings. The caller supplies a reusable [`Scratch`] buffer, ensuring
//! even the 2071-byte setup message fits outside the command futures.
//! The audio owner negotiates formats and coordinates stream start and
//! stop separately on the AoC audio service.
//!
//! ## Concurrency contract
//!
//! One owner serializes notifications and offload transitions. Pin the
//! shared mappings, flush newly written descriptors for both DMA masters
//! and give exclusive access to each handed-off transfer ring to AoC.
//! Keep the service awake during a command. The IPC provider owns IRQ
//! acknowledgement and may wake the owner on space or replies.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Session::new`] then [`Session::bind`], or [`Controller::new`] on a dedicated channel |
//! | handoff | [`Controller::connect`] reports the active host |
//! | reset | [`Controller::after_reset`] after both peers are quiescent |
//! | configure | [`Controller::setup`], or [`Controller::start`] for both steps |
//! | start / stop | [`Controller::notify`], [`Controller::offload`], [`Controller::lend`], [`Controller::reclaim`], [`Controller::stop`] |
//! | recover | after an ambiguous reply or cancellation use [`Controller::stop`] or reset the service |
//!
//! ## Wiring it into a kernel
//!
//! Bind to the [`SERVICE`] queue and use [`wire::compatible`] for each
//! parsed configuration. Notify device attach and detach with the host's
//! slot identifiers. Hand off an empty isochronous ring for each stream
//! before starting audio. Explicit feedback uses the opposite direction.
//! Stop streams before disabling offload. Reclaim every loan before
//! closing the audio interface and tearing down the device. Keep the
//! session, HCD and all mappings alive across cancellation. If the
//! controller also resets, rebuild both sides with fresh state.
//! A session binds the first transport generation. After a watchdog,
//! check [`Controller::current`], isolate the old DMA producers and
//! confirm [`Session::after_reset`] before lending to the new service.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
pub mod memory;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{Config, Controller, HostSleep, Loan, Session, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Device, Direction, Ring, Scratch};

/// Device name for diagnostics.
pub const DEVICE: &str = "aoc-usb";
/// AoC service queue. linux: aoc_usb_service_names.
pub const SERVICE: &str = "usb_control";
