//! Samsung CPIF packet processor shared queues.
//!
//! ## Layers
//!
//! [`wire`] projects host-provided shared regions onto queue records,
//! descriptor arrays and fixed slots. [`ctrl`] negotiates the modem
//! quota and publishes receive buffers. [`tx`] and [`rx`] implement
//! the two data paths. [`port`] provides raw IP over [`ipc::Datagram`].
//! [`pages`] supports dynamic IOMMU-backed socket buffers.
//!
//! ## Who owns what
//!
//! The caller owns an IOMMU mapping and lends a single [`hw::DmaBuffer`]
//! for the whole shared queue window. The modem sees this window at
//! [`Config::base`]. Slot bytes are part of the queues. The driver
//! never owns a network stack buffer. It also accepts already-filled
//! transmit slots and exposes receive segments during consumption.
//! For [`pages::Paged`] supply only a descriptor window, table domain,
//! [`pages::Entry`] storage and caller-synchronized page segments.
//!
//! ## Concurrency contract
//!
//! One owner serializes access to each controller. MSI allocation, line
//! masking and peer power are external. [`Controller::irq_handle`] routes
//! dedicated queue vectors or the shared CPIF raw-data indication.
//! Receive queue cursors carry
//! ownership. Drain the signalled queue, recycle it and unmask its IRQ.
//! Send one raw IPC notification after publishing a batch. Keep all
//! mappings live through peer quiescence.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | pktproc_create, pktproc_create_ul |
//! | configure | [`Controller::prepare`] | queue information setup |
//! | handoff | [`Controller::arm`] | pktproc_init |
//! | start | [`Controller::start`] | pktproc_init_ul |
//! | transmit | [`Controller::stage`], [`Controller::publish`] | pktproc_send_pkt_to_cp, pktproc_ul_update_fore_ptr |
//! | receive | [`Controller::receive`] | pktproc_get_pkt_from_sktbuf_mode, pktproc_get_pkt_from_ringbuf_mode |
//! | stop | [`Controller::stop`] | deactivate queues |
//! | recover | [`Controller::prepare`] | initialize a new modem epoch |
//!
//! ## Wiring it into a kernel
//!
//! Map queue information with coherent or uncached semantics. Each
//! record contains adjacent words written by different processors.
//! Prepare the region before the CP reads the queue counts. Arm
//! downlink slots on INIT_START before the initial handshake. Start
//! after receiving CP capabilities on PHONE_START.
//! Dispatch [`Controller::notification`] through the CPIF IPC owner.
//! Clear the notification only when that owner has accepted it.
//!
//! linux: `radio/samsung/s5400/link_{rx,tx}_pktproc.{c,h}`.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod irq;
pub mod pages;
pub mod port;
#[cfg(kani)]
mod proofs;
pub mod rx;
pub mod tx;
pub mod wire;
pub use ctrl::{Controller, State};
pub use irq::{Irq, IrqHandle};
pub use port::{Port, Splitter};
pub use rx::View;
pub use wire::{Config, Downlink, Geometry, Layout, Region, Regions, Uplink, Version};
/// Diagnostics name.
pub const DEVICE: &str = "exynos-pktproc";

hw::errors! {
    /// Invalid caller input or ordering.
    pub enum Invalid{
        /// Operation outside the allowed state.
        State=>"packet processor state",
        /// Invalid region geometry or number of queues.
        Layout=>"packet processor layout",
        /// Memory window too small or unaligned.
        Window=>"packet processor window",
        /// Queue unavailable.
        Queue(u8)=>"packet processor queue {}",
        /// Wrong number, alignment or duplicate MSI messages.
        Route=>"packet processor MSI route",
        /// Channel outside configured packet range.
        Channel(u8)=>"packet processor channel {}",
        /// Invalid payload or copy size.
        Length(usize)=>"packet processor length {}",
        /// Segment does not refer to the current slot.
        Segment=>"packet processor slot",
        /// More destination storage needed.
        Buffer(usize)=>"packet processor needs {} bytes",
        /// Page size or backing storage violates domain geometry.
        Page=>"packet processor page",
        /// IOMMU change requires a completed invalidation.
        Pending=>"packet processor pending invalidation",
        /// Hardware aggregate needs caller header storage.
        Splitter=>"packet processor aggregate",
    }
    /// Peer or queue failures.
    pub enum Fault{
        /// Peer rejected the advertised layout or quota.
        Negotiation=>"packet processor negotiation",
        /// Cursor outside the outstanding window.
        Cursor(u32)=>"packet processor cursor {}",
        /// Invalid descriptor or field.
        Wire(cpif::Error)=>"packet processor descriptor {:?}",
        /// Buffer outside the posted slot.
        Address(u64)=>"packet processor address {:#x}",
        /// Zero or excessive length.
        Length(u16)=>"packet processor receive length {}",
        /// Not a packet channel.
        Channel(u8)=>"packet processor receive channel {}",
        /// Aggregate continuation mismatch.
        Sequence=>"packet processor aggregate order",
        /// Aggregate with incomplete or failed hardware checks.
        Checksum(u8)=>"packet processor checksum status {:#x}",
        /// Page-table update refused.
        Mapping(hw::Kind)=>"packet processor mapping {:?}",
        /// IOMMU invalidation incomplete.
        Invalidate(hw::Kind)=>"packet processor invalidation {:?}",
        /// IP headers could not be reconstructed.
        Header(raw_ip::Error)=>"packet processor raw IP {:?}",
    }
}
