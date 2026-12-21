//! Broadcom 4390 and 4394 PCIe fullmac.
//!
//! ## Layers
//!
//! [`quirks`] selects the silicon. [`signals`] handles optional GPIOs.
//! [`regs`] describes the PCIe, chipcommon and TCM windows. [`wire`]
//! decodes NCI, firmware and shared structures and builds message
//! descriptors. [`wire::wl`] covers channels, events, scan and join
//! parameters, key envelopes, virtual interfaces and power offloads.
//! [`Controller`] owns chip and firmware lifetime. [`Device`] owns a
//! running set of queues. [`Control`] offers higher-level commands.
//! [`wire::post`] negotiates the checksum and ART work items, and
//! [`device::station::art`] implements the Wondertap v1.4 provider.
//! [`wire::wl::pfn`] and [`device::station::pfn`] handle scheduled
//! discovery and full preferred-network scan reports.
//! [`device::station::apf`] manages the packet-filter transfer and
//! counter snapshot protocol for host-supplied filters.
//! [`wire::wl::nan`] and [`device::station::nan`] handle Wi-Fi Aware
//! batches, service discovery, data paths and asynchronous events.
//!
//! ## Who owns what
//!
//! The caller supplies PCI configuration access, BAR mappings, DMA
//! isolation, authorized firmware, calibration, regulatory policy,
//! fresh entropy and packet buffers. It also owns authentication and
//! network policy. Supply a contiguous DMA arena and ordinary [`Flow`]
//! and [`Slot`] storage after discovery. Synchronize packet mappings
//! for device access before posting and for CPU access after completion.
//! The driver handles synchronization for its own descriptors, indices
//! and control buffers.
//!
//! ## Concurrency contract
//!
//! A single owner serializes configuration, BAR window changes, control
//! transactions and packet work. Only [`IrqHandle`] is for interrupt
//! context. Deliver snapshots through [`Device::on_irq`]. Mask and
//! synchronize interrupts before disabling BAR access. A live [`Session`]
//! owns control completions while it waits. Drain interrupted commands
//! using [`Session::finish`] or shut down. On cancellation of a chip or
//! PCI power transition, stop and reprobe before continuing.
//!
//! ## Lifecycle
//!
//! | Phase | Operation |
//! |---|---|
//! | attach | [`Config::for_pci`] and [`Controller::new`] validate without I/O |
//! | reset | [`Controller::prepare`] discovers cores and holds the CPU |
//! | configure | [`Controller::boot`], [`Controller::shared`] and [`Arena::new`] |
//! | start | [`Device::new`] and [`Device::start`] publish host memory |
//! | run | [`Device::post`], [`Control::session`], [`Device::transmit`] and [`Device::poll`] |
//! | sleep | [`Device::suspend`] and [`Device::resume`] around PCI D3 |
//! | stop | [`Device::stop`], drain external DMA, then [`Device::into_buffers`] |
//! | recovery | After isolated shutdown, [`Control::reset_stopped`], [`Device::drain_stopped`], [`Device::reload`] and [`Device::start`] |
//! | removal | Isolate DMA before [`Device::release_removed`] |
//!
//! ## Wiring it into a kernel
//!
//! Use [`combo::Coordinator`] on modules with shared Bluetooth reset.
//! Enable supplies and [`Signals`] when present. Train the root port,
//! enumerate the PCI function and map BAR0 and the second memory BAR.
//! Use ordered native 16- and 32-bit MMIO. Optional IPC9 work-item
//! aggregation also needs ordered byte writes to shared memory. Route the interrupt before
//! starting the queues. Submit event and RX buffers before bringing
//! the MAC up. Check event status and parse [`wire::wl::event::Event`]
//! only on the firmware event path. Use [`Completion::receive_kind`]
//! to separate radio data from Ethernet. Establish each outbound flow and
//! wait for its reply before transmitting. Poll all three completion
//! rings and the optional shared mailbox. Keep every posted mapping
//! live through completion or external DMA quiescence.
#![no_std]
#![forbid(unsafe_code)]

pub mod combo;
pub mod ctrl;
pub mod device;
pub mod error;
mod loader;
#[cfg(kani)]
mod proofs;
pub mod quirks;
pub mod regs;
pub mod signals;
pub mod wire;

pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use device::station::{Control, Session};
pub use device::{
    Buffer, Completion, Device, Flow, FlowState, Irq, IrqHandle, Mailbox, Packet, Poll, Power,
    Ring, Slot,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use quirks::Quirks;
pub use signals::{Signals, Timing};
pub use wire::aggregate::{Aggregation, Limits as AggregateLimits};
pub use wire::firmware::{Download, Image};
pub use wire::ipc::{Arena, Depths, Features, Shared, Wake};
pub use wire::message::{Command, FlowKey};
pub use wire::post::{Checksum, HostFrame, Offloads, TxTags};
/// Component name for diagnostics.
pub const DEVICE: &str = "brcmfmac";
