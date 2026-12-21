//! Samsung CPIF shared modem memory and legacy rings.
//!
//! ## Layers
//!
//! [`map`] validates the IPC window and its indirect tables. [`boot`]
//! loads caller-provided images and observes the modem ROM. [`ctrl`]
//! and [`status`] handle control messages and link epochs. [`legacy`]
//! implements byte rings. [`port`] multiplexes messages into
//! [`ipc::Packet`] and [`ipc::Datagram`] endpoints.
//!
//! ## Who owns what
//!
//! The host owns power, PCIe, IOMMU mappings, interrupt routing and
//! image authentication. It lends coherent or uncached [`Buffers`].
//! Adjacent control words have independent writers. Each side owns
//! one cursor per ring. While loading a ROM image the host has
//! exclusive use of ring storage. Quiesce the peer before giving it
//! back to the allocator.
//!
//! ## Concurrency contract
//!
//! One owner serializes operations. Mask an MSI, record its source
//! and sample [`Controller::take_irq`] before re-enabling it. Hand the
//! snapshot to [`Controller::on_irq`]. Publish one notification at a
//! time. Preserve its ticket while the link wakes and acknowledge
//! only a successful doorbell. The next batch accumulates separately.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | link_device_create |
//! | configure | [`Controller::prepare`] | init_control_messages |
//! | load | [`Controller::begin_image`], [`Controller::offer`] | link_load_cp_image, set_cp_rom_boot_img |
//! | boot | [`Controller::finish_image`], [`Controller::start`] | check_boot_status, start_normal_boot |
//! | setup | [`Controller::ack_init`], [`Controller::activate`] | cmd_init_start_handler, cmd_phone_start_handler |
//! | serve | [`Controller::announce`], [`Controller::port`] | link_init_comm, ipc_write |
//! | reset | [`Controller::stop`], [`Controller::prepare`] | link_prepare_normal_boot |
//!
//! ## Wiring it into a kernel
//!
//! Prepare the packet processor separately before power-up. For
//! PCIe boot, send the image notice, finish the stage and re-establish
//! the link before [`Controller::start`]. At INIT_START arm packet RX
//! before [`Controller::ack_init`]. At PHONE_START accept the uplink
//! quota before [`Controller::activate`]. Issue INIT_END after opening
//! the required radio clients. Merge raw packet notifications using
//! [`Controller::notify`]. A crash ends the epoch. Drain diagnostic
//! data and quiesce the CP before preparing normal or dump mode.
//!
//! linux: `radio/samsung/s5400/{link_device,link_device_memory_legacy,modem_ctrl_s5100,ipc_io_device}.c`.
#![no_std]
#![forbid(unsafe_code)]

pub mod boot;
pub mod ctrl;
pub mod legacy;
pub mod map;
pub mod port;
#[cfg(kani)]
mod proofs;
pub mod status;

pub use ctrl::{
    Buffers, Config, Controller, Event, Irq, Notice, Retries, Signal, Source, State, Timeouts,
};
pub use legacy::{Lane, Occupancy, Transfer};
pub use map::{Map, Pair, Pointer, Region, Words};
pub use port::{Channel, Inbox, Port, Slot};
pub use status::{ApFields, Capabilities, CpFields, Field, Status, TimeWords};

/// Driver name for diagnostics.
pub const DEVICE: &str = "exynos-cpif";

hw::errors! {
    /// Bounded transitions.
    pub enum Wait{
        /// ROM acknowledgement.
        Image=>"CPIF ROM boot stage",
        /// Space in the boot or dump queue.
        Space=>"CPIF boot transmit space",
        /// Initialization completion.
        Init=>"CPIF phone start",
    }
    /// Invalid caller input.
    pub enum Invalid{
        /// Incorrect transition order.
        State=>"CPIF state",
        /// Invalid or aliased memory window.
        Window=>"CPIF window",
        /// Misaligned, overlapping or invalid layout.
        Layout=>"CPIF layout",
        /// Invalid field or value.
        Field=>"CPIF field",
        /// Invalid wait configuration.
        Timing=>"CPIF timing",
        /// Disabled resource.
        Missing=>"CPIF resource",
        /// Invalid length or range.
        Length(usize)=>"CPIF length {}",
        /// Insufficient caller storage.
        Buffer(usize)=>"CPIF needs {} bytes",
        /// Invalid channel in this epoch.
        Channel(u8)=>"CPIF channel {}",
        /// Invalid outbound frame.
        Frame(cpif::Error)=>"CPIF frame {:?}",
        /// Stale ticket or epoch.
        Stale=>"CPIF ticket",
        /// Another operation is outstanding.
        Pending=>"CPIF busy",
    }
    /// Peer, bus or protocol failure.
    pub enum Fault{
        /// Failed shared control word readback.
        Control(u32)=>"CPIF control offset {:#x}",
        /// Unsupported capabilities at PHONE_START.
        Capability(u8,u32)=>"CPIF capabilities part {} missing {:#x}",
        /// Invalid mailbox payload.
        Mailbox(u32)=>"CPIF IRQ {:#x}",
        /// Unexpected peer command.
        Command(cpif::Command)=>"CPIF command {:?}",
        /// Excessive PHONE_START indications.
        Repeated=>"CPIF repeated PHONE_START",
        /// Peer crash during initialization.
        Crash=>"CPIF peer crash",
        /// Bad peer cursor.
        Cursor(u32)=>"CPIF cursor {}",
        /// Bad received frame.
        Wire(cpif::Error)=>"CPIF wire {:?}",
        /// Unexpected channel in this epoch.
        Channel(u8)=>"CPIF peer channel {}",
        /// Invalid log size.
        Log(u32)=>"CPIF boot log {}",
        /// Peer or doorbell backend failed.
        Transport(hw::Kind)=>"CPIF transport {:?}",
    }
}

fn transport(kind: hw::Kind) -> Error {
    match kind {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Transport(k).into(),
    }
}
