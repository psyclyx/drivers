//! Google Wonder v1 virtual soft-MAC for an independent basic service set.
//!
//! ## Layers
//!
//! [`profile`] validates the host's channel and rate settings against a
//! vendor's advertised capabilities. [`Controller`] coordinates a
//! [`Provider`] across cancellation and firmware restarts. [`data`]
//! prepares QoS data for a provider and validates received MPDUs.
//!
//! ## Who owns what
//!
//! The host chooses a permitted channel, country, fresh local address,
//! BSSID, peers and security policy. The vendor driver owns the physical
//! radio, firmware commands, virtual interface index and DMA queues. A
//! [`Controller`] owns one binding and its per-TID sequence numbers.
//!
//! ## Concurrency contract
//!
//! Serialize control operations with data submission. Quiesce scans
//! and any conflicting users before opening. Keep a runtime power
//! reference through successful close. After cancellation or a transport
//! timeout, retain both objects and use [`Controller::resume`] with the
//! same provider. Report a firmware reset only after isolating DMA.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | wonder_mac80211_init, vendor commands |
//! | handoff | [`Capabilities::select`] | wonder_match_version, wonder_start |
//! | start | [`Controller::start`] | wondertap_init |
//! | run | [`Controller::transmit`], [`Receiver::push`], [`Controller::change`] | wonder_tx, wonder_rx_adhoc_handler |
//! | stop | [`Controller::stop`] | wondertap_deinit |
//! | recover | [`Controller::after_reset`] | component_unbind_all |
//!
//! ## Wiring it into a kernel
//!
//! Register a logical IBSS interface on a matched provider. Use
//! [`wlan::frame::snap`] for Ethernet II payloads and
//! [`wlan::frame::AggregateBuilder`] for A-MSDUs. Keep the corresponding
//! mapped bytes stable through the real TX completion. Pass firmware
//! radiotap packets in order, using a separate [`Receiver`] per binding.
//! Apply peer authorization, decryption and replay checks before network
//! delivery. Drain all queues before closing or releasing any mappings.
//!
//! linux: `wlan/wonder/{main,wondertap,mac80211,nl80211_ven_cmd}.c`,
//! `include/wonder/wondertap.h`.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod data;
pub mod profile;
#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Binding, Change, Config, Controller, Provider, Reply, Request, Retries, State, Timeouts,
};
pub use data::{Batch, Fragment, Received, Receiver, Tx};
pub use profile::{Capabilities, Features, Fixed, Guard, Preamble, Profile};

/// Diagnostic device name.
pub const DEVICE: &str = "wondertap";

hw::errors! {
    /// Rejected input.
    pub enum Invalid {
        /// Channel outside the supported families or inconsistent bandwidth.
        Channel => "Wonder channel",
        /// Expected two uppercase country letters.
        Country => "country identifier",
        /// Invalid local address, BSSID or destination.
        Address => "IBSS address",
        /// Incompatible preamble, bandwidth, stream count, MCS or guard.
        Rate => "TX rate",
        /// TID is wider than the QoS field.
        Tid => "QoS TID",
        /// Invalid size or insufficient storage.
        Length => "frame length",
        /// Incorrect aggregate addresses or subframe.
        Aggregate => "A-MSDU contents",
        /// The virtual link is in another lifecycle state.
        State => "Wondertap state",
        /// Lost ownership or generation mismatch.
        Binding => "Wondertap binding",
    }
    /// Unsupported interface.
    pub enum Unsupported {
        /// Version absent from the compatible provider table.
        Version(u8) => "Wondertap version {}",
        /// Unknown capability bitmap layout.
        Layout(u32) => "capability layout {}",
        /// Missing negotiated feature.
        Feature => "Wondertap feature",
        /// Excess transmit streams.
        Streams => "spatial streams",
    }
    /// Device or inbound frame failure.
    pub enum Fault {
        /// Provider transport error.
        Provider(hw::Kind) => "Wondertap transport ({:?})",
        /// Definitive rejection.
        Rejected(i32) => "Wondertap status {}",
        /// Reply disagrees with the outstanding operation.
        Protocol => "Wondertap response",
        /// Truncated, unsupported or malformed radiotap or data frame.
        Packet => "invalid IBSS data",
        /// Indicated or computed integrity error.
        Integrity => "IBSS frame integrity",
        /// Outside the active IBSS, channel or destination.
        Filtered => "IBSS filter",
        /// Incomplete fragment chain or incorrect order.
        Fragment => "IBSS RX fragments",
    }
}
