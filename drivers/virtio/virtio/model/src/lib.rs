//! # halos-virtio-model
//!
//! A software virtio device implementing [`sim::Device`], for
//! exercising `halos-virtio` against something that behaves like QEMU's
//! `virtio-*-pci` and `virtio-*-device` (virtio-mmio) models:
//!
//! * the **modern transport**: common configuration, ISR, device
//!   configuration and notification structures at QEMU's offsets in one
//!   BAR (`0x0000`, `0x1000`, `0x2000`, `0x3000`, notify multiplier 4),
//!   feature select registers, the status handshake (`FEATURES_OK` refused
//!   when the driver asks for bits the device did not offer), queue
//!   select/size/enable/address/vector/notify-offset registers, queue
//!   reset, configuration generation; plus a PCI configuration space with
//!   the vendor capability list ([`VirtioModel::pci_config`]);
//! * the **legacy transport** ([`TransportKind::Legacy`]): the I/O
//!   register block with 32-bit features, PFN queue addresses and the
//!   MSI-X vector registers;
//! * the **virtio-mmio transport** ([`TransportKind::Mmio`], versions 1
//!   and 2, [`ModelConfig::mmio`]): QEMU `virtio-mmio.c`'s 32-bit register
//!   block (narrower accesses counted in [`VirtioModel::mmio_bad_width`]
//!   and ignored), `GuestPageSize`/`QueuePFN` for version 1, the 64-bit
//!   queue addresses and `QueueReady` for version 2;
//! * the device side of **split and packed rings**: chain walking with
//!   indirect tables, used-entry writing, interrupt suppression by
//!   `avail.flags`/`used_event` or the packed event structure, and the
//!   device's own kick suppression per [`KickPolicy`];
//! * **MSI-X**: per-queue and configuration vectors, tracked in
//!   [`VirtioModel::asserted_vectors`]; INTx through the ISR byte;
//! * a **net backend**: frame injection into receive queues (small/big or
//!   mergeable, splitting a frame over as many buffers as it needs),
//!   transmitted frames collected (optionally looped back), the control
//!   queue (rx mode, MAC table and address, VLAN, announce ack, MQ, guest
//!   offloads), link status and announce in the configuration;
//! * a **blk backend**: a `Vec<u8>` disk with IN, OUT, FLUSH, GET_ID,
//!   DISCARD, WRITE_ZEROES (and UNSUPP for the rest), read-only mode,
//!   resize;
//! * the other device classes, one module each: [`scsi`] (the virtio-scsi
//!   framing around `halos-scsi-model`'s target as one `scsi-hd` at a
//!   target/LUN; TMF and AN; event injection), [`console`] (multiport
//!   control protocol, port input/output, resize, emergency write),
//!   [`rng`] (a seeded generator), [`input`] (keyboard and tablet
//!   configuration space, event injection, status events), [`gpu`] (2D
//!   resources, backing, scanouts with a framebuffer, cursor, fences,
//!   EDID, display events) and [`balloon`] (target, inflate/deflate PFN
//!   sets, statistics);
//! * **fault injection** ([`Fault`]): status never clearing on reset,
//!   `FEATURES_OK` refused, used entries with bad ids or lying lengths,
//!   configuration-generation storms, vectors refused, I/O errors, control
//!   commands rejected, dropped kicks, `NEEDS_RESET`; and
//!   [`VirtioModel::vanish`].
//!
//! The model decodes with `virtio::ring::wire`, the device classes'
//! `wire` modules and `scsi` (pure data code shared with the driver);
//! its behaviour is written here independently so the two check each
//! other. The SCSI disk is the shared `halos-scsi-model` target.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

pub mod balloon;
pub mod console;
pub mod gpu;
pub mod input;
mod mmio;
pub mod rng;
pub mod scsi;
pub mod tipc;

pub use balloon::{BalloonConfig, BalloonState};
pub use console::{ConsoleConfig, ConsoleState, PortConfig};
pub use gpu::{GpuConfig, GpuState, Resource, Scanout};
pub use input::{InputConfig, InputState};
pub use mmio::QEMU_VENDOR_ID;
pub use rng::RngState;
pub use scsi::{ScsiConfig, ScsiState};

use std::collections::{BTreeSet, VecDeque};
use std::time::Duration;

use hw::pci::vendor::REDHAT_QUMRANET as VENDOR_REDHAT_QUMRANET;
use hw::pci::{PCI_CAP_ID_VNDR, PCI_COMMAND, PciConfig};
use hw::{BusAddr, Instant, PciId};
use sim::Ctx;
use sim::pci::ConfigBytes;
use sim::{Bus, Device, Presence, Width};
use virtio::blk::BlkFeatures;
use virtio::blk::wire as blkw;
use virtio::features::Features;
use virtio::net::NetFeatures;
use virtio::net::wire as netw;
use virtio::pci::cap;
use virtio::pci::legacy::regs as lregs;
use virtio::pci::{DeviceStatus, Isr, MSI_NO_VECTOR};
use virtio::quirks::{DEVICE_ID_MODERN_MIN, DEVICE_ID_TRANSITIONAL_MIN};
use virtio::ring::layout::{LEGACY_ALIGN, SplitLayout};
use virtio::ring::need_event;
use virtio::ring::wire::{
    AVAIL_F_NO_INTERRUPT, DESC_SIZE, Desc, PACKED_EVENT_FLAG_DESC, PACKED_EVENT_FLAG_DISABLE,
    PackedDesc, USED_F_NO_NOTIFY, UsedElem, off_wrap_counter, off_wrap_idx, packed_is_avail,
    packed_used_flags,
};

/// The driver's `regs!` offsets as `usize` constants a `match` can use:
/// the model names every register the way the driver does and types none
/// as a literal.
macro_rules! offsets {
    ($regs:ident: $($name:ident),* $(,)?) => {
        $( pub(crate) const $name: usize = $regs::$name.offset; )*
    };
}
pub(crate) use offsets;

/// The PCI register offsets (common configuration and the legacy block),
/// from the driver's maps.
mod off {
    use virtio::pci::legacy::regs as l;
    use virtio::pci::modern::regs as c;
    crate::offsets!(c:
        VIRTIO_PCI_COMMON_DFSELECT, VIRTIO_PCI_COMMON_DF, VIRTIO_PCI_COMMON_GFSELECT,
        VIRTIO_PCI_COMMON_GF, VIRTIO_PCI_COMMON_MSIX, VIRTIO_PCI_COMMON_NUMQ,
        VIRTIO_PCI_COMMON_STATUS, VIRTIO_PCI_COMMON_CFGGENERATION, VIRTIO_PCI_COMMON_Q_SELECT,
        VIRTIO_PCI_COMMON_Q_SIZE, VIRTIO_PCI_COMMON_Q_MSIX, VIRTIO_PCI_COMMON_Q_ENABLE,
        VIRTIO_PCI_COMMON_Q_NOFF, VIRTIO_PCI_COMMON_Q_DESCLO, VIRTIO_PCI_COMMON_Q_DESCHI,
        VIRTIO_PCI_COMMON_Q_AVAILLO, VIRTIO_PCI_COMMON_Q_AVAILHI, VIRTIO_PCI_COMMON_Q_USEDLO,
        VIRTIO_PCI_COMMON_Q_USEDHI, VIRTIO_PCI_COMMON_Q_RESET,
    );
    crate::offsets!(l:
        VIRTIO_PCI_HOST_FEATURES, VIRTIO_PCI_GUEST_FEATURES, VIRTIO_PCI_QUEUE_PFN,
        VIRTIO_PCI_QUEUE_NUM, VIRTIO_PCI_QUEUE_SEL, VIRTIO_PCI_QUEUE_NOTIFY, VIRTIO_PCI_STATUS,
        VIRTIO_PCI_ISR, VIRTIO_MSI_CONFIG_VECTOR, VIRTIO_MSI_QUEUE_VECTOR,
    );
}
#[allow(clippy::wildcard_imports)] // the offsets are the register names
use off::*;

/// Offset of the common configuration in the BAR (QEMU).
pub const COMMON_OFF: usize = 0x0000;
/// Offset of the ISR byte.
pub const ISR_OFF: usize = 0x1000;
/// Offset of the device configuration.
pub const DEVICE_OFF: usize = 0x2000;
/// Offset of the notification area.
pub const NOTIFY_OFF: usize = 0x3000;
/// Length of each structure's region.
pub const REGION_LEN: usize = 0x1000;
/// `notify_off_multiplier` (QEMU).
pub const NOTIFY_MULT: u32 = 4;
/// BAR size.
pub const BAR_SIZE: usize = 0x4000;
/// The BAR QEMU puts the modern structures in.
pub const MODERN_BAR: u8 = 4;
/// Common configuration length advertised (covers `queue_reset`).
pub const COMMON_LEN: u32 = 64;
/// The serial `GET_ID` returns.
pub const SERIAL: &[u8; 20] = b"halos-virtio-model\0\0";

/// Which device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Backend {
    /// virtio-net.
    Net,
    /// virtio-blk.
    Blk,
    /// virtio-gpu (2D).
    Gpu,
    /// virtio-input.
    Input,
    /// virtio-console (multiport).
    Console,
    /// virtio-scsi.
    Scsi,
    /// virtio-rng.
    Rng,
    /// virtio-balloon.
    Balloon,
}

impl Backend {
    /// `VIRTIO_ID_*`.
    #[must_use]
    pub const fn device_type_id(self) -> u16 {
        match self {
            Self::Net => 1,
            Self::Blk => 2,
            Self::Console => 3,
            Self::Rng => 4,
            Self::Balloon => 5,
            Self::Scsi => 8,
            Self::Gpu => 16,
            Self::Input => 18,
        }
    }
}

/// Which register interface the model presents.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransportKind {
    /// Capabilities and the modern structures.
    Modern,
    /// The legacy I/O block in BAR0 (and no vendor capabilities).
    Legacy,
    /// The virtio-mmio register block at offset 0 (`Version` 1 or 2).
    Mmio {
        /// `VIRTIO_MMIO_VERSION`.
        version: u32,
    },
}

/// How the device wants to be kicked (what it writes into the driver-read
/// suppression fields) and when it looks at the rings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KickPolicy {
    /// Process only when notified; ask for every kick (`avail_event =
    /// last_avail_idx`, `used.flags = 0`). QEMU with ioeventfd.
    Notify,
    /// A polling device: `VRING_USED_F_NO_NOTIFY` (or an `avail_event`
    /// that never matches) and processing on every tick.
    Poll,
    /// `EVENT_IDX` batching: ask for a kick every `n` new chains
    /// (`avail_event = last_avail_idx + n - 1`), process on notify and on
    /// tick.
    Batch(u16),
}

/// Static model properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Net or blk.
    pub backend: Backend,
    /// Modern or legacy registers.
    pub transport: TransportKind,
    /// Features the device offers (transport and device-type bits).
    pub device_features: Features,
    /// Maximum size of every queue (a power of two).
    pub queue_size: u16,
    /// Kick suppression and processing policy.
    pub kick_policy: KickPolicy,
    /// Delay between a notification and the device looking at the ring.
    pub process_latency: Duration,
    /// Legacy only: MSI-X enabled on the function (moves the device
    /// configuration to offset 24).
    pub legacy_msix: bool,
    /// Net: MAC.
    pub mac: [u8; 6],
    /// Net: MTU (`VIRTIO_NET_F_MTU`).
    pub mtu: u16,
    /// Net: `max_virtqueue_pairs`.
    pub max_queue_pairs: u16,
    /// Net: link up at start.
    pub link_up: bool,
    /// Net: speed in Mb/s.
    pub speed: u32,
    /// Net: duplex.
    pub duplex: u8,
    /// Net: transmitted frames come straight back as received frames.
    pub loopback: bool,
    /// Blk: capacity in 512-byte sectors.
    pub capacity: u64,
    /// Blk: logical block size.
    pub blk_size: u32,
    /// Blk: `seg_max`.
    pub seg_max: u32,
    /// Blk: `num_queues`.
    pub num_queues: u16,
    /// Blk: read-only.
    pub read_only: bool,
    /// Blk: writeback cache (`wce`).
    pub writeback: bool,
    /// Gpu: scanouts and their mode.
    pub gpu: GpuConfig,
    /// Input: what the configuration window answers.
    pub input: InputConfig,
    /// Console: ports and size.
    pub console: ConsoleConfig,
    /// Scsi: the host's limits and its one disk.
    pub scsi: ScsiConfig,
    /// Balloon: the initial target.
    pub balloon: BalloonConfig,
}

impl ModelConfig {
    /// A model of `backend` with the transport bits, a 256-entry queue and
    /// every backend's defaults; `device_features` holds `features`.
    fn base(backend: Backend, features: Features) -> Self {
        Self {
            backend,
            transport: TransportKind::Modern,
            device_features: features | Self::TRANSPORT_FEATURES,
            queue_size: 256,
            kick_policy: KickPolicy::Notify,
            process_latency: Duration::ZERO,
            legacy_msix: true,
            mac: [0; 6],
            mtu: 0,
            max_queue_pairs: 0,
            link_up: false,
            speed: 0,
            duplex: 0,
            loopback: false,
            capacity: 0,
            blk_size: 512,
            seg_max: 0,
            num_queues: 0,
            read_only: false,
            writeback: false,
            gpu: GpuConfig::default(),
            input: InputConfig::default(),
            console: ConsoleConfig::default(),
            scsi: ScsiConfig::default(),
            balloon: BalloonConfig::default(),
        }
    }
    /// A virtio-gpu like QEMU's `virtio-gpu-pci`: one 1024×768 scanout,
    /// `EDID`.
    #[must_use]
    pub fn gpu() -> Self {
        Self::base(Backend::Gpu, virtio::gpu::GpuFeatures::EDID.into())
    }
    /// A virtio-keyboard.
    #[must_use]
    pub fn keyboard() -> Self {
        Self::base(Backend::Input, Features::NONE)
    }
    /// A virtio-tablet (absolute axes, `INPUT_PROP_DIRECT`).
    #[must_use]
    pub fn tablet() -> Self {
        let mut c = Self::base(Backend::Input, Features::NONE);
        c.input = InputConfig::tablet();
        c
    }
    /// A virtio-serial with `MULTIPORT`, `SIZE` and `EMERG_WRITE`, a
    /// console on port 0 and a named port 1.
    #[must_use]
    pub fn console() -> Self {
        Self::base(
            Backend::Console,
            virtio::console::ConsoleFeatures::SUPPORTED.into(),
        )
    }
    /// A virtio-scsi with `HOTPLUG` and `CHANGE` and one 16 MiB disk at
    /// target 0, LUN 0.
    #[must_use]
    pub fn scsi() -> Self {
        Self::base(Backend::Scsi, virtio::scsi::ScsiFeatures::SUPPORTED.into())
    }
    /// A virtio-rng.
    #[must_use]
    pub fn rng() -> Self {
        Self::base(Backend::Rng, Features::NONE)
    }
    /// A virtio-balloon with `MUST_TELL_HOST`, `STATS_VQ`,
    /// `DEFLATE_ON_OOM`.
    #[must_use]
    pub fn balloon() -> Self {
        Self::base(
            Backend::Balloon,
            virtio::balloon::BalloonFeatures::SUPPORTED.into(),
        )
    }
    /// The same device behind a virtio-mmio register block of `version`
    /// (1 keeps only the low 32 feature bits and `ANY_LAYOUT`, as a legacy
    /// device would).
    #[must_use]
    pub fn mmio(mut self, version: u32) -> Self {
        self.transport = TransportKind::Mmio { version };
        if version == 1 {
            self.device_features = Features(u64::from(self.device_features.low32()));
        }
        self
    }
    /// Transport bits every model offers.
    pub const TRANSPORT_FEATURES: Features = Features(
        Features::RING_INDIRECT_DESC.0
            | Features::RING_EVENT_IDX.0
            | Features::VERSION_1.0
            | Features::RING_PACKED.0
            | Features::RING_RESET.0
            | Features::NOTIFICATION_DATA.0
            | Features::ANY_LAYOUT.0,
    );
    /// A virtio-net device like QEMU's defaults: mergeable buffers,
    /// status, control queue with everything, MQ with `max_queue_pairs`.
    #[must_use]
    pub fn net() -> Self {
        let f = NetFeatures::CSUM
            | NetFeatures::GUEST_CSUM
            | NetFeatures::CTRL_GUEST_OFFLOADS
            | NetFeatures::MTU
            | NetFeatures::MAC
            | NetFeatures::GUEST_TSO4
            | NetFeatures::GUEST_TSO6
            | NetFeatures::GUEST_ECN
            | NetFeatures::GUEST_UFO
            | NetFeatures::HOST_TSO4
            | NetFeatures::HOST_TSO6
            | NetFeatures::HOST_ECN
            | NetFeatures::HOST_UFO
            | NetFeatures::MRG_RXBUF
            | NetFeatures::STATUS
            | NetFeatures::CTRL_VQ
            | NetFeatures::CTRL_RX
            | NetFeatures::CTRL_VLAN
            | NetFeatures::GUEST_ANNOUNCE
            | NetFeatures::MQ
            | NetFeatures::CTRL_MAC_ADDR
            | NetFeatures::SPEED_DUPLEX
            | NetFeatures::RSS;
        Self {
            backend: Backend::Net,
            transport: TransportKind::Modern,
            device_features: Features::from(f) | Self::TRANSPORT_FEATURES,
            queue_size: 256,
            kick_policy: KickPolicy::Notify,
            process_latency: Duration::ZERO,
            legacy_msix: true,
            mac: [0x52, 0x54, 0x00, 0x12, 0x34, 0x56],
            mtu: 1500,
            max_queue_pairs: 2,
            link_up: true,
            speed: 1000,
            duplex: netw::DUPLEX_FULL,
            loopback: false,
            capacity: 0,
            blk_size: 512,
            seg_max: 0,
            num_queues: 0,
            read_only: false,
            writeback: false,
            gpu: GpuConfig::default(),
            input: InputConfig::default(),
            console: ConsoleConfig::default(),
            scsi: ScsiConfig::default(),
            balloon: BalloonConfig::default(),
        }
    }
    /// A virtio-blk device like QEMU's: 32 MiB, 512-byte blocks,
    /// `seg_max` = queue size - 2, flush, discard, write zeroes, two queues.
    #[must_use]
    pub fn blk() -> Self {
        let f = BlkFeatures::SIZE_MAX
            | BlkFeatures::SEG_MAX
            | BlkFeatures::GEOMETRY
            | BlkFeatures::BLK_SIZE
            | BlkFeatures::FLUSH
            | BlkFeatures::TOPOLOGY
            | BlkFeatures::CONFIG_WCE
            | BlkFeatures::MQ
            | BlkFeatures::DISCARD
            | BlkFeatures::WRITE_ZEROES;
        Self {
            backend: Backend::Blk,
            transport: TransportKind::Modern,
            device_features: Features::from(f) | Self::TRANSPORT_FEATURES,
            queue_size: 256,
            kick_policy: KickPolicy::Notify,
            process_latency: Duration::ZERO,
            legacy_msix: true,
            mac: [0; 6],
            mtu: 0,
            max_queue_pairs: 0,
            link_up: false,
            speed: 0,
            duplex: 0,
            loopback: false,
            capacity: (32 << 20) >> 9,
            blk_size: 512,
            seg_max: 254,
            num_queues: 2,
            read_only: false,
            writeback: true,
            gpu: GpuConfig::default(),
            input: InputConfig::default(),
            console: ConsoleConfig::default(),
            scsi: ScsiConfig::default(),
            balloon: BalloonConfig::default(),
        }
    }
    /// The same device on the legacy transport (32-bit features only).
    #[must_use]
    pub fn legacy(mut self) -> Self {
        self.transport = TransportKind::Legacy;
        self.device_features = Features(u64::from(self.device_features.low32()));
        self
    }
    /// Number of virtqueues the device has.
    #[must_use]
    pub fn vq_count(&self) -> u16 {
        match self.backend {
            Backend::Net => 2 * self.max_queue_pairs + 1,
            Backend::Blk => self.num_queues.max(1),
            Backend::Gpu | Backend::Input => 2,
            Backend::Console => (self.console.max_nr_ports as u16 + 1) * 2,
            Backend::Scsi => 2 + self.scsi.num_queues.max(1) as u16,
            Backend::Rng => 1,
            // inflate, deflate, stats (QEMU creates the stats queue regardless).
            Backend::Balloon => 3,
        }
    }
    /// The PCI device id (`0x1040 + type` modern, `0x1000 + type - 1`
    /// transitional; a virtio-mmio model reports the modern id).
    #[must_use]
    pub fn pci_device_id(&self) -> u16 {
        let t = self.backend.device_type_id();
        match self.transport {
            TransportKind::Modern | TransportKind::Mmio { .. } => DEVICE_ID_MODERN_MIN + t,
            TransportKind::Legacy => DEVICE_ID_TRANSITIONAL_MIN + t - 1,
        }
    }
}

/// Something the device does wrong, once or until cleared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `device_status` keeps its value after a write of 0 (sticky).
    StatusStuckOnReset,
    /// `FEATURES_OK` is cleared when the driver sets it (sticky).
    RejectFeaturesOk,
    /// The next used entry carries an id beyond the ring.
    UsedBadId,
    /// The next used entry carries an id that is not a head in flight.
    UsedNotAHead,
    /// The next used entry claims `u32::MAX` bytes written.
    UsedLenLie,
    /// The configuration generation changes on each of the next `n` reads.
    ConfigChangeStorm(u32),
    /// Queue vector writes read back `VIRTIO_MSI_NO_VECTOR` (sticky).
    RejectQueueVector,
    /// The configuration vector write reads back `NO_VECTOR` (sticky).
    RejectConfigVector,
    /// The next blk request fails with `VIRTIO_BLK_S_IOERR`.
    IoError,
    /// The next control command is answered `VIRTIO_NET_ERR`.
    CtrlReject,
    /// The next notification is ignored.
    DropKick,
    /// Set `DEVICE_NEEDS_RESET` and raise a configuration interrupt.
    NeedsReset,
    /// Gpu: the next control command is answered `RESP_ERR_UNSPEC`.
    GpuError,
    /// Scsi: the next request completes with `VIRTIO_SCSI_S_FAILURE`.
    ScsiFailure,
    /// Rng: the next request is answered with only `n` bytes.
    RngShort(u32),
}

/// What the model knows about one virtqueue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct QueueInfo {
    /// `queue_size` as the driver set it.
    pub size: u16,
    /// `queue_enable`.
    pub enabled: bool,
    /// The three addresses.
    pub desc: u64,
    /// Driver area.
    pub driver: u64,
    /// Device area.
    pub device: u64,
    /// MSI-X vector.
    pub vector: u16,
    /// Notifications received.
    pub kicks: u64,
    /// Chains completed.
    pub completed: u64,
}

#[derive(Debug, Clone, Default)]
struct QueueState {
    info: QueueInfo,
    reset: bool,
    pending: bool,
    // split
    last_avail_idx: u16,
    used_idx: u16,
    // packed
    avail_idx: u16,
    avail_wrap: bool,
    used_pos: u16,
    used_wrap: bool,
    in_flight: BTreeSet<u16>,
}

impl QueueState {
    fn reset_ring(&mut self, size: u16) {
        self.info = QueueInfo {
            size,
            vector: MSI_NO_VECTOR,
            ..QueueInfo::default()
        };
        self.reset = false;
        self.pending = false;
        self.last_avail_idx = 0;
        self.used_idx = 0;
        self.avail_idx = 0;
        self.avail_wrap = true;
        self.used_pos = 0;
        self.used_wrap = true;
        self.in_flight.clear();
    }
}

/// A chain the device fetched: `(addr, len, device_writes)` per
/// descriptor, the id to echo and the ring slots it occupied.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Chain {
    id: u16,
    count: u16,
    bufs: Vec<(u64, u32, bool)>,
    head_flags: u16,
}

impl Chain {
    fn out_bytes(&self, bus: &Bus) -> Vec<u8> {
        let mut v = Vec::new();
        for (a, l, w) in &self.bufs {
            if !w {
                let mut b = vec![0u8; *l as usize];
                bus.read(BusAddr(*a), &mut b);
                v.extend_from_slice(&b);
            }
        }
        v
    }
    fn in_capacity(&self) -> u64 {
        self.bufs
            .iter()
            .filter(|b| b.2)
            .map(|b| u64::from(b.1))
            .sum()
    }
    /// Write `data` into the in-buffers in order; returns bytes written.
    fn write_in(&self, bus: &mut Bus, data: &[u8]) -> u32 {
        let mut off = 0usize;
        for (a, l, w) in &self.bufs {
            if !w || off >= data.len() {
                continue;
            }
            let n = (*l as usize).min(data.len() - off);
            bus.write(BusAddr(*a), &data[off..off + n]);
            off += n;
        }
        off as u32
    }
    /// Write `byte` into the last byte of the last in-buffer.
    fn write_last_in_byte(&self, bus: &mut Bus, byte: u8) {
        if let Some((a, l, _)) = self.bufs.iter().rev().find(|b| b.2)
            && *l > 0
        {
            bus.write(BusAddr(a + u64::from(*l) - 1), &[byte]);
        }
    }
}

/// Net backend state the control queue changes.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct NetState {
    /// `VIRTIO_NET_CTRL_RX_PROMISC`.
    pub promisc: bool,
    /// `VIRTIO_NET_CTRL_RX_ALLMULTI`.
    pub allmulti: bool,
    /// Unicast MAC table from `MAC_TABLE_SET`.
    pub uc_table: Vec<[u8; 6]>,
    /// Multicast MAC table.
    pub mc_table: Vec<[u8; 6]>,
    /// VLANs added.
    pub vlans: BTreeSet<u16>,
    /// `curr_queue_pairs` from `MQ_VQ_PAIRS_SET`.
    pub queue_pairs: u16,
    /// `GUEST_OFFLOADS_SET`.
    pub guest_offloads: u64,
    /// Control commands handled.
    pub commands: u64,
    /// `VIRTIO_NET_S_ANNOUNCE` pending.
    pub announce: bool,
}

/// The software virtio device.
pub struct VirtioModel {
    cfg: ModelConfig,
    presence: Presence,
    status: u8,
    dev_feat_sel: u32,
    drv_feat_sel: u32,
    driver_features: u64,
    msix_config: u16,
    queue_select: u16,
    generation: u8,
    isr: u8,
    vectors: BTreeSet<u16>,
    queues: Vec<QueueState>,
    faults: Vec<Fault>,
    stuck_status: bool,
    reject_features_ok: bool,
    reject_queue_vector: bool,
    reject_config_vector: bool,
    generation_storm: u32,
    now: Instant,
    process_at: Option<Instant>,
    // net
    mac: [u8; 6],
    link_up: bool,
    net: NetState,
    pending_rx: VecDeque<Vec<u8>>,
    transmitted: VecDeque<Vec<u8>>,
    dropped_rx: u64,
    // blk
    store: Vec<u8>,
    capacity: u64,
    io_errors: u64,
    // the other backends
    gpu: GpuState,
    input: InputState,
    console: ConsoleState,
    scsi: ScsiState,
    rng: RngState,
    balloon: BalloonState,
    /// Device-to-driver bytes waiting for a buffer, per held queue.
    pending: Vec<VecDeque<Vec<u8>>>,
    // mmio
    mmio_guest_page_size: u32,
    mmio_queue_align: u32,
    mmio_bad_width: u64,
}

impl VirtioModel {
    /// A model from `cfg`, in the reset state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let n = cfg.vq_count() as usize;
        let mut queues = vec![QueueState::default(); n];
        for q in &mut queues {
            q.reset_ring(cfg.queue_size);
        }
        let store = vec![0u8; (cfg.capacity << blkw::SECTOR_SHIFT) as usize];
        Self {
            mac: cfg.mac,
            link_up: cfg.link_up,
            capacity: cfg.capacity,
            net: NetState {
                queue_pairs: cfg.max_queue_pairs,
                ..NetState::default()
            },
            gpu: GpuState::new(&cfg.gpu),
            input: InputState::default(),
            console: ConsoleState::default(),
            scsi: ScsiState::new(&cfg.scsi),
            rng: RngState::default(),
            balloon: BalloonState::new(&cfg.balloon),
            pending: vec![VecDeque::new(); n],
            mmio_guest_page_size: 4096,
            mmio_queue_align: 4096,
            mmio_bad_width: 0,
            cfg,
            presence: Presence::new(BAR_SIZE),
            status: 0,
            dev_feat_sel: 0,
            drv_feat_sel: 0,
            driver_features: 0,
            msix_config: MSI_NO_VECTOR,
            queue_select: 0,
            generation: 0,
            isr: 0,
            vectors: BTreeSet::new(),
            queues,
            faults: Vec::new(),
            stuck_status: false,
            reject_features_ok: false,
            reject_queue_vector: false,
            reject_config_vector: false,
            generation_storm: 0,
            now: Instant::ZERO,
            process_at: None,
            pending_rx: VecDeque::new(),
            transmitted: VecDeque::new(),
            dropped_rx: 0,
            store,
            io_errors: 0,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// The function's PCI configuration space: ids, revision and (modern)
    /// the vendor capability list at QEMU's offsets.
    #[must_use]
    pub fn pci_config(&self) -> PciConfigModel {
        PciConfigModel::new(&self.cfg)
    }

    // ------------------------------------------------------------------
    // Faults and hotplug
    // ------------------------------------------------------------------

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::StatusStuckOnReset => self.stuck_status = true,
            Fault::RejectFeaturesOk => self.reject_features_ok = true,
            Fault::RejectQueueVector => self.reject_queue_vector = true,
            Fault::RejectConfigVector => self.reject_config_vector = true,
            Fault::ConfigChangeStorm(n) => self.generation_storm = n,
            Fault::NeedsReset => {
                self.status |= DeviceStatus(0).with(DeviceStatus::NEEDS_RESET, 1).0;
                self.config_changed();
            }
            other => self.faults.push(other),
        }
    }
    /// The device leaves the bus: reads return all ones, writes are ignored.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Clear every sticky fault (a vanished device stays gone).
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        self.stuck_status = false;
        self.reject_features_ok = false;
        self.reject_queue_vector = false;
        self.reject_config_vector = false;
        self.generation_storm = 0;
    }
    fn take_fault(&mut self, f: Fault) -> bool {
        if let Some(i) = self.faults.iter().position(|x| *x == f) {
            self.faults.remove(i);
            true
        } else {
            false
        }
    }

    // ------------------------------------------------------------------
    // Observers
    // ------------------------------------------------------------------

    /// `device_status`.
    #[must_use]
    pub fn status(&self) -> DeviceStatus {
        DeviceStatus(self.status)
    }
    /// The features the driver wrote.
    #[must_use]
    pub fn driver_features(&self) -> Features {
        Features(self.driver_features)
    }
    /// Is `VIRTIO_F_RING_PACKED` negotiated?
    #[must_use]
    pub fn packed(&self) -> bool {
        Features(self.driver_features).contains(Features::RING_PACKED)
    }
    /// What the model knows about queue `i`.
    #[must_use]
    pub fn queue(&self, i: u16) -> QueueInfo {
        self.queues[i as usize].info
    }
    /// The caller's interrupt handler ran: forget the asserted vectors
    /// (MSI-X is edge triggered).
    pub fn clear_vectors(&mut self) {
        self.vectors.clear();
    }
    /// The configuration MSI-X vector.
    #[must_use]
    pub fn config_vector(&self) -> u16 {
        self.msix_config
    }
    /// The ISR byte without clearing it.
    #[must_use]
    pub fn isr(&self) -> Isr {
        Isr(self.isr)
    }
    /// Net: control-queue state.
    #[must_use]
    pub fn net(&self) -> &NetState {
        &self.net
    }
    /// Net: the MAC (after any `MAC_ADDR_SET` / legacy config write).
    #[must_use]
    pub fn mac(&self) -> [u8; 6] {
        self.mac
    }
    /// Net: frames the driver transmitted, oldest first.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<Vec<u8>> {
        &self.transmitted
    }
    /// Net: pop the oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<Vec<u8>> {
        self.transmitted.pop_front()
    }
    /// Net: frames queued for reception but not yet delivered.
    #[must_use]
    pub fn pending_rx(&self) -> usize {
        self.pending_rx.len()
    }
    /// Net: frames dropped for want of buffers.
    #[must_use]
    pub fn dropped_rx(&self) -> u64 {
        self.dropped_rx
    }
    /// Blk: the disk contents.
    #[must_use]
    pub fn store(&self) -> &[u8] {
        &self.store
    }
    /// Blk: the disk contents, mutably.
    pub fn store_mut(&mut self) -> &mut Vec<u8> {
        &mut self.store
    }
    /// Blk: requests that failed.
    #[must_use]
    pub fn io_errors(&self) -> u64 {
        self.io_errors
    }
    /// The configuration generation.
    #[must_use]
    pub fn generation(&self) -> u8 {
        self.generation
    }
    /// Gpu: resources, scanouts, cursor, events.
    #[must_use]
    pub fn gpu(&self) -> &GpuState {
        &self.gpu
    }
    /// Input: the select window and the statuses received.
    #[must_use]
    pub fn input(&self) -> &InputState {
        &self.input
    }
    /// Console: output per port, control messages, emergency bytes.
    #[must_use]
    pub fn console(&self) -> &ConsoleState {
        &self.console
    }
    /// Scsi: the disk and the requests seen.
    #[must_use]
    pub fn scsi(&self) -> &ScsiState {
        &self.scsi
    }
    /// Scsi: the disk, mutably.
    pub fn scsi_mut(&mut self) -> &mut ScsiState {
        &mut self.scsi
    }
    /// Rng: bytes served.
    #[must_use]
    pub fn rng(&self) -> &RngState {
        &self.rng
    }
    /// Balloon: target, actual, inflated PFNs, statistics.
    #[must_use]
    pub fn balloon(&self) -> &BalloonState {
        &self.balloon
    }
    /// Mmio: register accesses narrower than 32 bits (a guest error QEMU
    /// logs and ignores).
    #[must_use]
    pub fn mmio_bad_width(&self) -> u64 {
        self.mmio_bad_width
    }
    /// The virtio-mmio identification registers of this model, for
    /// `Config::for_mmio`.
    #[must_use]
    pub fn mmio_info(&self) -> virtio::mmio::MmioInfo {
        virtio::mmio::MmioInfo {
            magic: virtio::mmio::MAGIC,
            version: match self.cfg.transport {
                TransportKind::Mmio { version } => version,
                _ => 2,
            },
            device_id: u32::from(self.cfg.backend.device_type_id()),
            vendor_id: QEMU_VENDOR_ID,
        }
    }

    // ------------------------------------------------------------------
    // Stimuli
    // ------------------------------------------------------------------

    /// Net: plug or unplug the cable (`VIRTIO_NET_F_STATUS`), raising a
    /// configuration interrupt.
    pub fn set_link(&mut self, up: bool) {
        if self.link_up != up {
            self.link_up = up;
            self.config_changed();
        }
    }
    /// Net: ask the driver to announce itself (`VIRTIO_NET_S_ANNOUNCE`).
    pub fn announce(&mut self) {
        self.net.announce = true;
        self.config_changed();
    }
    /// Blk: resize the disk (sectors), raising a configuration interrupt.
    pub fn resize(&mut self, sectors: u64) {
        self.capacity = sectors;
        self.store
            .resize((sectors << blkw::SECTOR_SHIFT) as usize, 0);
        self.config_changed();
    }
    /// Change the kick policy on the fly (takes effect at the next
    /// completion).
    pub fn set_kick_policy(&mut self, p: KickPolicy) {
        self.cfg.kick_policy = p;
    }
    /// Net: queue a frame for reception; delivered on the next tick or
    /// notification (or now with [`inject_frame`](Self::inject_frame)).
    pub fn queue_frame(&mut self, frame: &[u8]) {
        self.pending_rx.push_back(frame.to_vec());
    }
    /// Net: deliver `frame` into receive queue 0 now. Returns whether it
    /// was delivered (false: not live, or no buffers; the frame is dropped).
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        if !self.live() {
            self.dropped_rx += 1;
            return false;
        }
        if self.deliver(bus, 0, frame) {
            true
        } else {
            self.dropped_rx += 1;
            false
        }
    }
    /// Net: deliver `frame` into receive queue of pair `pair` now.
    pub fn inject_frame_on(&mut self, bus: &mut Bus, pair: u16, frame: &[u8]) -> bool {
        if !self.live() || self.deliver(bus, pair, frame) {
            return self.live();
        }
        self.dropped_rx += 1;
        false
    }
    /// Gpu: a display changed (`VIRTIO_GPU_EVENT_DISPLAY`): set
    /// `events_read` and raise a configuration interrupt.
    pub fn gpu_display_event(&mut self) {
        self.gpu.display_event();
        self.config_changed();
    }
    /// Input: deliver `event` on the event queue (queued until the driver
    /// has a buffer posted). Returns whether it went out now.
    pub fn inject_input_event(&mut self, bus: &mut Bus, event: virtio::input::wire::Event) -> bool {
        self.queue_bytes(
            bus,
            usize::from(virtio::input::EVENT_QUEUE),
            event.encode().to_vec(),
        )
    }
    /// Console: deliver `bytes` on `port`'s receive queue (queued until a
    /// buffer is posted). Returns whether they went out now.
    pub fn console_inject(&mut self, bus: &mut Bus, port: u32, bytes: &[u8]) -> bool {
        let qi = usize::from(virtio::console::rx_queue_index(port));
        self.queue_bytes(bus, qi, bytes.to_vec())
    }
    /// Console: the host side of `port` connected or disconnected
    /// (`PORT_OPEN` on the control receive queue).
    pub fn console_host_open(&mut self, bus: &mut Bus, port: u32, open: bool) {
        self.console.send_control(
            virtio::console::wire::Control::new(
                port,
                virtio::console::wire::PORT_OPEN,
                u16::from(open),
            ),
            &[],
        );
        self.flush_console_control(bus);
    }
    /// Console: resize console `port` (`RESIZE` on the control receive
    /// queue).
    pub fn console_resize(&mut self, bus: &mut Bus, port: u32, cols: u16, rows: u16) {
        self.console.resize(port, cols, rows);
        self.flush_console_control(bus);
    }
    /// Scsi: deliver `event` on the event queue (queued until a buffer is
    /// posted).
    pub fn scsi_inject_event(&mut self, bus: &mut Bus, event: virtio::scsi::wire::Event) -> bool {
        self.queue_bytes(
            bus,
            usize::from(virtio::scsi::EVENT_QUEUE),
            event.encode().to_vec(),
        )
    }
    /// Balloon: the host wants `pages` in the balloon (`num_pages`),
    /// raising a configuration interrupt.
    pub fn set_balloon_target(&mut self, pages: u32) {
        self.balloon.num_pages = pages;
        self.config_changed();
    }
    /// Balloon: the host asks for statistics: consume the buffer the
    /// driver keeps posted on the stats queue. Returns whether one was
    /// there.
    pub fn request_balloon_stats(&mut self, bus: &mut Bus) -> bool {
        let qi = usize::from(virtio::balloon::STATS_QUEUE);
        if !self.live() || qi >= self.queues.len() || !self.queues[qi].info.enabled {
            return false;
        }
        let mut skip = (0, 0, false);
        let Some(chain) = self.peek_chain(bus, qi, &mut skip) else {
            return false;
        };
        self.consume(&chain, qi);
        let len = self.balloon.collect_stats(bus, &chain);
        self.complete(bus, qi, &chain, len);
        true
    }

    /// Queue `bytes` for held queue `qi` and deliver what can be delivered.
    fn queue_bytes(&mut self, bus: &mut Bus, qi: usize, bytes: Vec<u8>) -> bool {
        if qi >= self.pending.len() {
            return false;
        }
        self.pending[qi].push_back(bytes);
        let before = self.pending[qi].len();
        self.deliver_pending(bus, qi);
        self.pending[qi].len() < before
    }

    fn flush_console_control(&mut self, bus: &mut Bus) {
        let qi = usize::from(virtio::console::CTRL_RX_QUEUE);
        if qi < self.pending.len() {
            while let Some(b) = self.console.pending_control.pop_front() {
                self.pending[qi].push_back(b);
            }
            self.deliver_pending(bus, qi);
        }
    }

    // ------------------------------------------------------------------
    // Internals: status and interrupts
    // ------------------------------------------------------------------

    fn live(&self) -> bool {
        DeviceStatus(self.status).is_set(DeviceStatus::DRIVER_OK) && self.presence.is_present()
    }

    fn reset(&mut self) {
        if self.stuck_status {
            return;
        }
        self.status = 0;
        self.driver_features = 0;
        self.dev_feat_sel = 0;
        self.drv_feat_sel = 0;
        self.msix_config = MSI_NO_VECTOR;
        self.queue_select = 0;
        self.isr = 0;
        self.vectors.clear();
        for q in &mut self.queues {
            q.reset_ring(self.cfg.queue_size);
        }
        self.net = NetState {
            queue_pairs: self.cfg.max_queue_pairs,
            ..NetState::default()
        };
        self.gpu.reset(&self.cfg.gpu);
        self.input.reset();
        self.console.reset();
        self.scsi.reset();
        self.balloon.reset(&self.cfg.balloon);
        for p in &mut self.pending {
            p.clear();
        }
        self.process_at = None;
    }

    fn config_changed(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        if self.msix_config == MSI_NO_VECTOR {
            self.isr |= Isr(0).with(Isr::CONFIG, 1).0;
        } else {
            self.vectors.insert(self.msix_config);
        }
    }

    fn raise_queue_irq(&mut self, qi: usize) {
        let v = self.queues[qi].info.vector;
        if v == MSI_NO_VECTOR {
            self.isr |= Isr(0).with(Isr::QUEUE, 1).0;
        } else {
            self.vectors.insert(v);
        }
    }

    fn set_status(&mut self, v: u8) {
        if v == 0 {
            self.reset();
            return;
        }
        let mut s = DeviceStatus(v);
        if s.is_set(DeviceStatus::FEATURES_OK)
            && !DeviceStatus(self.status).is_set(DeviceStatus::FEATURES_OK)
        {
            // The device refuses what it did not offer, or what we were told to refuse.
            let unoffered = self.driver_features & !self.cfg.device_features.0 != 0;
            if self.reject_features_ok || unoffered {
                s = s.without(DeviceStatus::FEATURES_OK);
            }
        }
        // NEEDS_RESET is the device's bit; the driver cannot clear it.
        let needs = DeviceStatus(self.status).is_set(DeviceStatus::NEEDS_RESET);
        self.status = s.0
            | if needs {
                DeviceStatus(0).with(DeviceStatus::NEEDS_RESET, 1).0
            } else {
                0
            };
    }

    fn hdr_len(&self) -> usize {
        let f = Features(self.driver_features);
        if f.contains(NetFeatures::MRG_RXBUF.into()) || f.contains(Features::VERSION_1) {
            netw::HDR_LEN_V1
        } else {
            netw::HDR_LEN_LEGACY
        }
    }

    fn event_idx(&self) -> bool {
        Features(self.driver_features).contains(Features::RING_EVENT_IDX)
    }

    // ------------------------------------------------------------------
    // Internals: register files
    // ------------------------------------------------------------------

    fn device_config_image(&self) -> Vec<u8> {
        match self.cfg.backend {
            Backend::Net => {
                let mut b = vec![0u8; netw::config::LEN];
                b[0..6].copy_from_slice(&self.mac);
                let status = u16::from(self.link_up)
                    | if self.net.announce {
                        netw::S_ANNOUNCE
                    } else {
                        0
                    };
                b[6..8].copy_from_slice(&status.to_le_bytes());
                b[8..10].copy_from_slice(&self.cfg.max_queue_pairs.to_le_bytes());
                b[10..12].copy_from_slice(&self.cfg.mtu.to_le_bytes());
                b[12..16].copy_from_slice(&self.cfg.speed.to_le_bytes());
                b[16] = self.cfg.duplex;
                b[17] = 40;
                b[18..20].copy_from_slice(&128u16.to_le_bytes());
                b[20..24].copy_from_slice(&0x3fu32.to_le_bytes());
                b
            }
            Backend::Blk => {
                let mut b = vec![0u8; blkw::config::LEN];
                b[0..8].copy_from_slice(&self.capacity.to_le_bytes());
                b[8..12].copy_from_slice(&0x0010_0000u32.to_le_bytes()); // size_max 1 MiB
                b[12..16].copy_from_slice(&self.cfg.seg_max.to_le_bytes());
                b[16..18].copy_from_slice(&1024u16.to_le_bytes()); // cylinders
                b[18] = 16; // heads
                b[19] = 63; // sectors
                b[20..24].copy_from_slice(&self.cfg.blk_size.to_le_bytes());
                b[24] = 0; // physical_block_exp
                b[25] = 0;
                b[26..28].copy_from_slice(&8u16.to_le_bytes()); // min_io_size
                b[28..32].copy_from_slice(&64u32.to_le_bytes()); // opt_io_size
                b[32] = u8::from(self.cfg.writeback);
                b[34..36].copy_from_slice(&self.cfg.num_queues.max(1).to_le_bytes());
                b[36..40].copy_from_slice(&0x3fff_ffffu32.to_le_bytes()); // max_discard_sectors
                b[40..44].copy_from_slice(&1u32.to_le_bytes()); // max_discard_seg
                b[44..48].copy_from_slice(&1u32.to_le_bytes()); // discard_sector_alignment
                b[48..52].copy_from_slice(&0x3fff_ffffu32.to_le_bytes()); // max_write_zeroes_sectors
                b[52..56].copy_from_slice(&1u32.to_le_bytes());
                b[56] = 1; // write_zeroes_may_unmap
                b
            }
            Backend::Gpu => self.gpu.config_image(&self.cfg.gpu),
            Backend::Input => self.input.config_image(&self.cfg.input),
            Backend::Console => ConsoleState::config_image(&self.cfg.console),
            Backend::Scsi => self.scsi.config_image(&self.cfg.scsi),
            Backend::Rng => Vec::new(),
            Backend::Balloon => self.balloon.config_image(),
        }
    }

    fn read_bytes_image(image: &[u8], off: usize, width: Width) -> u64 {
        let mut b = [0u8; 8];
        for (i, slot) in b.iter_mut().enumerate().take(width.bytes()) {
            *slot = image.get(off + i).copied().unwrap_or(0);
        }
        u64::from_le_bytes(b)
    }

    fn device_config_write(&mut self, off: usize, width: Width, value: u64) {
        // Only the legacy MAC write (virtnet_set_mac_address without
        // CTRL_MAC_ADDR) is meaningful; byte-wise.
        if self.cfg.backend == Backend::Net {
            let bytes = value.to_le_bytes();
            for i in 0..width.bytes() {
                if off + i < 6 {
                    self.mac[off + i] = bytes[i];
                }
            }
        }
        if self.cfg.backend == Backend::Blk && off == blkw::config::WCE {
            self.cfg.writeback = value & 0xff != 0;
        }
        match self.cfg.backend {
            Backend::Gpu => self.gpu.config_write(off, value),
            Backend::Input => {
                // Bytewise registers: a wider write lands byte by byte.
                let bytes = value.to_le_bytes();
                for (i, b) in bytes.iter().enumerate().take(width.bytes()) {
                    self.input.config_write(off + i, u64::from(*b));
                }
            }
            Backend::Console => self.console.config_write(off, value),
            Backend::Scsi => self.scsi.config_write(off, value),
            Backend::Balloon => self.balloon.config_write(off, value),
            Backend::Net | Backend::Blk | Backend::Rng => {}
        }
    }

    fn common_read(&mut self, off: usize, width: Width) -> u64 {
        let q = &self.queues[self.queue_select as usize % self.queues.len().max(1)];
        let sel_ok = (self.queue_select as usize) < self.queues.len();
        let v: u64 = match off {
            VIRTIO_PCI_COMMON_DFSELECT => u64::from(self.dev_feat_sel),
            VIRTIO_PCI_COMMON_DF => u64::from(if self.dev_feat_sel < 2 {
                (self.cfg.device_features.0 >> (32 * self.dev_feat_sel)) as u32
            } else {
                0
            }),
            VIRTIO_PCI_COMMON_GFSELECT => u64::from(self.drv_feat_sel),
            VIRTIO_PCI_COMMON_GF => u64::from(if self.drv_feat_sel < 2 {
                (self.driver_features >> (32 * self.drv_feat_sel)) as u32
            } else {
                0
            }),
            VIRTIO_PCI_COMMON_MSIX => u64::from(self.msix_config),
            VIRTIO_PCI_COMMON_NUMQ => self.queues.len() as u64,
            VIRTIO_PCI_COMMON_STATUS => u64::from(self.status),
            VIRTIO_PCI_COMMON_CFGGENERATION => {
                if self.generation_storm > 0 {
                    self.generation_storm -= 1;
                    self.generation = self.generation.wrapping_add(1);
                }
                u64::from(self.generation)
            }
            VIRTIO_PCI_COMMON_Q_SELECT | VIRTIO_PCI_COMMON_Q_NOFF => u64::from(self.queue_select),
            VIRTIO_PCI_COMMON_Q_SIZE => u64::from(if sel_ok { q.info.size } else { 0 }),
            VIRTIO_PCI_COMMON_Q_MSIX => {
                u64::from(if sel_ok { q.info.vector } else { MSI_NO_VECTOR })
            }
            VIRTIO_PCI_COMMON_Q_ENABLE => u64::from(sel_ok && q.info.enabled),
            VIRTIO_PCI_COMMON_Q_DESCLO => q.info.desc & 0xffff_ffff,
            VIRTIO_PCI_COMMON_Q_DESCHI => q.info.desc >> 32,
            VIRTIO_PCI_COMMON_Q_AVAILLO => q.info.driver & 0xffff_ffff,
            VIRTIO_PCI_COMMON_Q_AVAILHI => q.info.driver >> 32,
            VIRTIO_PCI_COMMON_Q_USEDLO => q.info.device & 0xffff_ffff,
            VIRTIO_PCI_COMMON_Q_USEDHI => q.info.device >> 32,
            VIRTIO_PCI_COMMON_Q_RESET => u64::from(sel_ok && q.reset),
            _ => 0,
        };
        v & width.mask()
    }

    fn common_write(&mut self, bus: &mut Bus, off: usize, width: Width, value: u64) {
        let sel = self.queue_select as usize;
        let sel_ok = sel < self.queues.len();
        match off {
            VIRTIO_PCI_COMMON_DFSELECT => self.dev_feat_sel = value as u32,
            VIRTIO_PCI_COMMON_GFSELECT => self.drv_feat_sel = value as u32,
            VIRTIO_PCI_COMMON_GF => {
                if self.drv_feat_sel < 2 {
                    let shift = 32 * self.drv_feat_sel;
                    self.driver_features = (self.driver_features & !(0xffff_ffffu64 << shift))
                        | ((value & 0xffff_ffff) << shift);
                }
            }
            VIRTIO_PCI_COMMON_MSIX => {
                self.msix_config = if self.reject_config_vector {
                    MSI_NO_VECTOR
                } else {
                    value as u16
                }
            }
            VIRTIO_PCI_COMMON_STATUS => self.set_status(value as u8),
            VIRTIO_PCI_COMMON_Q_SELECT => self.queue_select = value as u16,
            VIRTIO_PCI_COMMON_Q_SIZE if sel_ok => {
                let v = value as u16;
                if v != 0 && v.is_power_of_two() && v <= self.cfg.queue_size {
                    self.queues[sel].info.size = v;
                }
            }
            VIRTIO_PCI_COMMON_Q_MSIX if sel_ok => {
                self.queues[sel].info.vector = if self.reject_queue_vector {
                    MSI_NO_VECTOR
                } else {
                    value as u16
                }
            }
            VIRTIO_PCI_COMMON_Q_ENABLE if sel_ok => {
                let on = value & 1 != 0;
                let q = &mut self.queues[sel];
                q.info.enabled = on;
                if on {
                    // Fresh indices at enable.
                    q.last_avail_idx = 0;
                    q.used_idx = 0;
                    q.avail_idx = 0;
                    q.avail_wrap = true;
                    q.used_pos = 0;
                    q.used_wrap = true;
                    q.in_flight.clear();
                }
            }
            VIRTIO_PCI_COMMON_Q_DESCLO if sel_ok => {
                self.queues[sel].info.desc =
                    (self.queues[sel].info.desc & !0xffff_ffff) | (value & 0xffff_ffff);
            }
            VIRTIO_PCI_COMMON_Q_DESCHI if sel_ok => {
                self.queues[sel].info.desc =
                    (self.queues[sel].info.desc & 0xffff_ffff) | (value << 32);
            }
            VIRTIO_PCI_COMMON_Q_AVAILLO if sel_ok => {
                self.queues[sel].info.driver =
                    (self.queues[sel].info.driver & !0xffff_ffff) | (value & 0xffff_ffff);
            }
            VIRTIO_PCI_COMMON_Q_AVAILHI if sel_ok => {
                self.queues[sel].info.driver =
                    (self.queues[sel].info.driver & 0xffff_ffff) | (value << 32);
            }
            VIRTIO_PCI_COMMON_Q_USEDLO if sel_ok => {
                self.queues[sel].info.device =
                    (self.queues[sel].info.device & !0xffff_ffff) | (value & 0xffff_ffff);
            }
            VIRTIO_PCI_COMMON_Q_USEDHI if sel_ok => {
                self.queues[sel].info.device =
                    (self.queues[sel].info.device & 0xffff_ffff) | (value << 32);
            }
            VIRTIO_PCI_COMMON_Q_RESET if sel_ok && value & 1 != 0 => {
                // Queue reset completes at once; the queue reads disabled.
                let vector = self.queues[sel].info.vector;
                let size = self.cfg.queue_size;
                self.queues[sel].reset_ring(size);
                self.queues[sel].info.vector = vector;
            }
            _ => {}
        }
        let _ = (bus, width);
    }

    fn legacy_read(&mut self, off: usize, width: Width) -> u64 {
        let cfg_off = lregs::config_off(self.cfg.legacy_msix);
        if off >= cfg_off {
            let img = self.device_config_image();
            return Self::read_bytes_image(&img, off - cfg_off, width);
        }
        let sel = self.queue_select as usize;
        let sel_ok = sel < self.queues.len();
        let v: u64 = match off {
            VIRTIO_PCI_HOST_FEATURES => u64::from(self.cfg.device_features.low32()),
            VIRTIO_PCI_GUEST_FEATURES => self.driver_features & 0xffff_ffff,
            VIRTIO_PCI_QUEUE_PFN => {
                if sel_ok {
                    self.queues[sel].info.desc >> lregs::VIRTIO_PCI_QUEUE_ADDR_SHIFT
                } else {
                    0
                }
            }
            VIRTIO_PCI_QUEUE_NUM => u64::from(if sel_ok { self.cfg.queue_size } else { 0 }),
            VIRTIO_PCI_QUEUE_SEL => u64::from(self.queue_select),
            VIRTIO_PCI_STATUS => u64::from(self.status),
            VIRTIO_PCI_ISR => {
                let v = self.isr;
                self.isr = 0;
                u64::from(v)
            }
            VIRTIO_MSI_CONFIG_VECTOR if self.cfg.legacy_msix => u64::from(self.msix_config),
            VIRTIO_MSI_QUEUE_VECTOR if self.cfg.legacy_msix => u64::from(if sel_ok {
                self.queues[sel].info.vector
            } else {
                MSI_NO_VECTOR
            }),
            _ => 0,
        };
        v & width.mask()
    }

    fn legacy_write(&mut self, bus: &mut Bus, off: usize, width: Width, value: u64) {
        let cfg_off = lregs::config_off(self.cfg.legacy_msix);
        if off >= cfg_off {
            self.device_config_write(off - cfg_off, width, value);
            return;
        }
        let sel = self.queue_select as usize;
        let sel_ok = sel < self.queues.len();
        match off {
            VIRTIO_PCI_GUEST_FEATURES => self.driver_features = value & 0xffff_ffff,
            VIRTIO_PCI_QUEUE_PFN if sel_ok => {
                let pfn = value & 0xffff_ffff;
                let q = &mut self.queues[sel];
                if pfn == 0 {
                    q.info.enabled = false;
                    q.info.desc = 0;
                } else {
                    let desc = pfn << lregs::VIRTIO_PCI_QUEUE_ADDR_SHIFT;
                    let l = SplitLayout::new(self.cfg.queue_size, LEGACY_ALIGN);
                    q.info.size = self.cfg.queue_size;
                    q.info.desc = desc;
                    q.info.driver = desc + l.avail as u64;
                    q.info.device = desc + l.used as u64;
                    q.info.enabled = true;
                    q.last_avail_idx = 0;
                    q.used_idx = 0;
                    q.in_flight.clear();
                }
            }
            VIRTIO_PCI_QUEUE_SEL => self.queue_select = value as u16,
            VIRTIO_PCI_QUEUE_NOTIFY => self.notify(bus, value as u16),
            VIRTIO_PCI_STATUS => self.set_status(value as u8),
            VIRTIO_MSI_CONFIG_VECTOR if self.cfg.legacy_msix => {
                self.msix_config = if self.reject_config_vector {
                    MSI_NO_VECTOR
                } else {
                    value as u16
                }
            }
            VIRTIO_MSI_QUEUE_VECTOR if self.cfg.legacy_msix && sel_ok => {
                self.queues[sel].info.vector = if self.reject_queue_vector {
                    MSI_NO_VECTOR
                } else {
                    value as u16
                }
            }
            _ => {}
        }
    }

    // ------------------------------------------------------------------
    // Internals: rings (device side)
    // ------------------------------------------------------------------

    fn notify(&mut self, bus: &mut Bus, index: u16) {
        if index as usize >= self.queues.len() {
            return;
        }
        self.queues[index as usize].info.kicks += 1;
        if self.take_fault(Fault::DropKick) {
            return;
        }
        if !self.live() {
            return;
        }
        if self.cfg.process_latency.is_zero() {
            self.process_queue(bus, index as usize);
        } else {
            self.queues[index as usize].pending = true;
            self.process_at = Some(self.now + self.cfg.process_latency);
        }
    }

    fn fetch_split_desc(bus: &Bus, table: u64, i: u16) -> Desc {
        let mut b = [0u8; DESC_SIZE];
        bus.read(BusAddr(table + u64::from(i) * DESC_SIZE as u64), &mut b);
        Desc::decode(&b)
    }

    fn read_indirect_table(bus: &Bus, addr: u64, len: u32, split: bool) -> Vec<(u64, u32, bool)> {
        let n = (len as usize / DESC_SIZE).min(1024);
        let mut v = Vec::with_capacity(n);
        for i in 0..n {
            let mut b = [0u8; DESC_SIZE];
            bus.read(BusAddr(addr + (i * DESC_SIZE) as u64), &mut b);
            if split {
                let d = Desc::decode(&b);
                v.push((d.addr, d.len, d.is_write()));
            } else {
                let d = PackedDesc::decode(&b);
                v.push((
                    d.addr,
                    d.len,
                    d.flags & virtio::ring::wire::DESC_F_WRITE != 0,
                ));
            }
        }
        v
    }

    /// Peek the next available chain of split queue `qi` without
    /// consuming it; `skip` chains past the device's position.
    fn peek_split(&self, bus: &Bus, qi: usize, skip: u16) -> Option<Chain> {
        Self::fetch_split(bus, &self.queues[qi], skip)
    }

    fn fetch_split(bus: &Bus, q: &QueueState, skip: u16) -> Option<Chain> {
        let n = q.info.size;
        let avail = q.info.driver;
        let avail_idx = bus_u16(bus, avail + 2);
        let pos = q.last_avail_idx.wrapping_add(skip);
        if pos == avail_idx || avail_idx.wrapping_sub(q.last_avail_idx) <= skip {
            return None;
        }
        let head = bus_u16(bus, avail + 4 + 2 * u64::from(pos & (n - 1)));
        if head >= n {
            return None;
        }
        let mut bufs = Vec::new();
        let mut i = head;
        let mut count = 0u16;
        loop {
            let d = Self::fetch_split_desc(bus, q.info.desc, i);
            count += 1;
            if d.is_indirect() {
                bufs.extend(Self::read_indirect_table(bus, d.addr, d.len, true));
            } else {
                bufs.push((d.addr, d.len, d.is_write()));
            }
            if !d.has_next() || count >= n {
                break;
            }
            i = d.next;
            if i >= n {
                break;
            }
        }
        Some(Chain {
            id: head,
            count,
            bufs,
            head_flags: 0,
        })
    }

    fn peek_packed(&self, bus: &Bus, qi: usize, skip_descs: u16, skip_wrap: bool) -> Option<Chain> {
        let q = &self.queues[qi];
        let n = q.info.size;
        let mut pos = q.avail_idx.wrapping_add(skip_descs);
        let mut wrap = q.avail_wrap;
        if pos >= n {
            pos -= n;
            wrap = !wrap;
        }
        if skip_wrap {
            wrap = !wrap;
        }
        let read = |i: u16| {
            let mut b = [0u8; DESC_SIZE];
            bus.read(
                BusAddr(q.info.desc + u64::from(i) * DESC_SIZE as u64),
                &mut b,
            );
            PackedDesc::decode(&b)
        };
        let first = read(pos);
        if !packed_is_avail(first.flags, wrap) {
            return None;
        }
        let mut bufs = Vec::new();
        let mut count = 0u16;
        let mut i = pos;
        let mut d = first;
        let id;
        loop {
            count += 1;
            if d.flags & virtio::ring::wire::DESC_F_INDIRECT != 0 {
                bufs.extend(Self::read_indirect_table(bus, d.addr, d.len, false));
            } else {
                bufs.push((
                    d.addr,
                    d.len,
                    d.flags & virtio::ring::wire::DESC_F_WRITE != 0,
                ));
            }
            if d.flags & virtio::ring::wire::DESC_F_NEXT == 0 || count >= n {
                id = d.id;
                break;
            }
            i = if i + 1 >= n { 0 } else { i + 1 };
            d = read(i);
        }
        Some(Chain {
            id,
            count,
            bufs,
            head_flags: first.flags,
        })
    }

    fn peek_chain(&self, bus: &Bus, qi: usize, skip: &mut (u16, u16, bool)) -> Option<Chain> {
        let c = if self.packed() {
            // skip.1 = descriptors to skip, skip.2 = wrapped
            let n = self.queues[qi].info.size;
            let mut descs = skip.1;
            let mut wrapped = skip.2;
            if descs >= n {
                descs -= n;
                wrapped = !wrapped;
            }
            let c = self.peek_packed(bus, qi, descs, wrapped)?;
            skip.1 = descs.wrapping_add(c.count);
            skip.2 = wrapped;
            if skip.1 >= n {
                skip.1 -= n;
                skip.2 = !skip.2;
            }
            c
        } else {
            let c = self.peek_split(bus, qi, skip.0)?;
            skip.0 += 1;
            c
        };
        Some(c)
    }

    /// Consume the next available chain (after a successful peek).
    fn consume(&mut self, chain: &Chain, qi: usize) {
        let q = &mut self.queues[qi];
        if self.cfg.device_features.0 != 0
            && Features(self.driver_features).contains(Features::RING_PACKED)
        {
            let n = q.info.size;
            let mut pos = q.avail_idx.wrapping_add(chain.count);
            if pos >= n {
                pos -= n;
                q.avail_wrap = !q.avail_wrap;
            }
            q.avail_idx = pos;
        } else {
            q.last_avail_idx = q.last_avail_idx.wrapping_add(1);
        }
        q.in_flight.insert(chain.id);
    }

    /// Write the used entry for `chain` and decide on an interrupt.
    fn complete(&mut self, bus: &mut Bus, qi: usize, chain: &Chain, len: u32) {
        let packed = self.packed();
        let bad_id = self.take_fault(Fault::UsedBadId);
        let not_head = self.take_fault(Fault::UsedNotAHead);
        let lie = self.take_fault(Fault::UsedLenLie);
        let len = if lie { u32::MAX } else { len };
        let event_idx = self.event_idx();
        let q = &mut self.queues[qi];
        let n = q.info.size;
        q.in_flight.remove(&chain.id);
        let mut id = chain.id;
        if bad_id {
            id = n + 5;
        } else if not_head {
            id = (0..n)
                .find(|i| !q.in_flight.contains(i) && *i != chain.id)
                .unwrap_or(0);
        }
        q.info.completed += 1;
        let interrupt;
        if packed {
            let old = q.used_pos;
            let d = PackedDesc {
                addr: 0,
                len,
                id,
                flags: packed_used_flags(
                    chain.head_flags & virtio::ring::wire::DESC_F_WRITE,
                    q.used_wrap,
                ),
            };
            // Used descriptor at the device's used position (the chain's head).
            bus.write(
                BusAddr(q.info.desc + u64::from(q.used_pos) * DESC_SIZE as u64),
                &d.encode(),
            );
            let mut pos = q.used_pos.wrapping_add(chain.count);
            if pos >= n {
                pos -= n;
                q.used_wrap = !q.used_wrap;
            }
            q.used_pos = pos;
            // Driver event suppression.
            let flags = bus_u16(bus, q.info.driver + 2);
            interrupt = match flags {
                PACKED_EVENT_FLAG_DESC => {
                    let off_wrap = bus_u16(bus, q.info.driver);
                    let mut ev = off_wrap_idx(off_wrap);
                    if off_wrap_counter(off_wrap) != q.used_wrap {
                        ev = ev.wrapping_sub(n);
                    }
                    need_event(ev, q.used_pos, old)
                }
                PACKED_EVENT_FLAG_DISABLE => false,
                _ => true,
            };
            // Device kick suppression (device event structure).
            Self::write_packed_device_event(bus, q, self.cfg.kick_policy, event_idx);
        } else {
            interrupt = Self::publish_split(bus, q, id, len, self.cfg.kick_policy, event_idx);
        }
        if interrupt {
            self.raise_queue_irq(qi);
        }
    }

    /// Complete one split chain and recompute notification suppression.
    fn publish_split(
        bus: &mut Bus,
        q: &mut QueueState,
        id: u16,
        len: u32,
        policy: KickPolicy,
        event_idx: bool,
    ) -> bool {
        let n = q.info.size;
        let used = q.info.device;
        let avail = q.info.driver;
        let e = UsedElem {
            id: u32::from(id),
            len,
        };
        let old = q.used_idx;
        bus.write(
            BusAddr(used + 4 + 8 * u64::from(q.used_idx & (n - 1))),
            &e.encode(),
        );
        q.used_idx = q.used_idx.wrapping_add(1);
        bus.write(BusAddr(used + 2), &q.used_idx.to_le_bytes());
        let interrupt = if event_idx {
            let used_event = bus_u16(bus, avail + 4 + 2 * u64::from(n));
            need_event(used_event, q.used_idx, old)
        } else {
            bus_u16(bus, avail) & AVAIL_F_NO_INTERRUPT == 0
        };
        Self::write_split_device_suppression(bus, q, policy, event_idx);
        interrupt
    }

    /// Publish the device's kick wishes on a split ring: `used.flags`
    /// and/or `avail_event`.
    fn write_split_device_suppression(
        bus: &mut Bus,
        q: &QueueState,
        policy: KickPolicy,
        event_idx: bool,
    ) {
        let used = q.info.device;
        let n = q.info.size;
        let (flags, avail_event) = match policy {
            KickPolicy::Notify => (0u16, q.last_avail_idx),
            KickPolicy::Poll => (USED_F_NO_NOTIFY, q.last_avail_idx.wrapping_sub(1)),
            KickPolicy::Batch(k) => (0, q.last_avail_idx.wrapping_add(k.saturating_sub(1))),
        };
        if event_idx {
            bus.write(
                BusAddr(used + 4 + 8 * u64::from(n)),
                &avail_event.to_le_bytes(),
            );
        } else {
            bus.write(BusAddr(used), &flags.to_le_bytes());
        }
    }

    fn write_packed_device_event(
        bus: &mut Bus,
        q: &QueueState,
        policy: KickPolicy,
        event_idx: bool,
    ) {
        let dev = q.info.device;
        let n = q.info.size;
        let (flags, off_wrap) = match policy {
            KickPolicy::Notify => {
                if event_idx {
                    (
                        PACKED_EVENT_FLAG_DESC,
                        virtio::ring::wire::pack_off_wrap(q.avail_idx, q.avail_wrap),
                    )
                } else {
                    (virtio::ring::wire::PACKED_EVENT_FLAG_ENABLE, 0)
                }
            }
            KickPolicy::Poll => (PACKED_EVENT_FLAG_DISABLE, 0),
            KickPolicy::Batch(k) => {
                if event_idx {
                    let mut pos = q.avail_idx.wrapping_add(k.saturating_sub(1));
                    let mut wrap = q.avail_wrap;
                    if pos >= n {
                        pos -= n;
                        wrap = !wrap;
                    }
                    (
                        PACKED_EVENT_FLAG_DESC,
                        virtio::ring::wire::pack_off_wrap(pos, wrap),
                    )
                } else {
                    (virtio::ring::wire::PACKED_EVENT_FLAG_ENABLE, 0)
                }
            }
        };
        bus.write(BusAddr(dev), &off_wrap.to_le_bytes());
        bus.write(BusAddr(dev + 2), &flags.to_le_bytes());
    }

    /// Initial suppression state when a queue becomes live.
    fn init_suppression(&mut self, bus: &mut Bus) {
        let packed = self.packed();
        let event_idx = self.event_idx();
        for q in &self.queues {
            if !q.info.enabled || q.info.desc == 0 {
                continue;
            }
            if packed {
                Self::write_packed_device_event(bus, q, self.cfg.kick_policy, event_idx);
            } else {
                Self::write_split_device_suppression(bus, q, self.cfg.kick_policy, event_idx);
            }
        }
    }

    fn is_rx_queue(&self, qi: usize) -> bool {
        self.cfg.backend == Backend::Net
            && qi.is_multiple_of(2)
            && qi < 2 * self.cfg.max_queue_pairs as usize
    }

    /// A queue whose buffers the device holds until it has something to
    /// say (the driver posts in-buffers; a stimulus fills one).
    fn is_held_queue(&self, qi: usize) -> bool {
        match self.cfg.backend {
            Backend::Net | Backend::Blk | Backend::Gpu | Backend::Rng => false,
            Backend::Input => qi == usize::from(virtio::input::EVENT_QUEUE),
            Backend::Console => {
                qi == usize::from(virtio::console::CTRL_RX_QUEUE)
                    || virtio::console::queue_port(qi as u16).is_some_and(|(_, tx)| !tx)
            }
            Backend::Scsi => qi == usize::from(virtio::scsi::EVENT_QUEUE),
            Backend::Balloon => qi == usize::from(virtio::balloon::STATS_QUEUE),
        }
    }

    /// Deliver one message into the next available chain of held queue
    /// `qi` (as much of it as the chain's in-buffers hold).
    fn deliver_one(&mut self, bus: &mut Bus, qi: usize, data: &[u8]) -> bool {
        if qi >= self.queues.len()
            || !self.queues[qi].info.enabled
            || self.queues[qi].info.desc == 0
        {
            return false;
        }
        let mut skip = (0, 0, false);
        let Some(chain) = self.peek_chain(bus, qi, &mut skip) else {
            return false;
        };
        let written = chain.write_in(bus, data);
        self.consume(&chain, qi);
        self.complete(bus, qi, &chain, written);
        if self.cfg.backend == Backend::Input {
            self.input.delivered += 1;
        }
        true
    }

    /// Deliver what is pending for held queue `qi` while buffers last.
    fn deliver_pending(&mut self, bus: &mut Bus, qi: usize) {
        if !self.live() {
            return;
        }
        while let Some(b) = self.pending[qi].front().cloned() {
            if self.deliver_one(bus, qi, &b) {
                self.pending[qi].pop_front();
            } else {
                break;
            }
        }
    }

    fn process_queue(&mut self, bus: &mut Bus, qi: usize) {
        if !self.queues[qi].info.enabled || self.queues[qi].info.desc == 0 {
            return;
        }
        if self.is_rx_queue(qi) {
            // Buffers posted: deliver what is pending.
            while let Some(f) = self.pending_rx.front().cloned() {
                if self.deliver(bus, (qi / 2) as u16, &f) {
                    self.pending_rx.pop_front();
                } else {
                    break;
                }
            }
            return;
        }
        if self.is_held_queue(qi) {
            if self.cfg.backend == Backend::Console
                && qi == usize::from(virtio::console::CTRL_RX_QUEUE)
            {
                while let Some(b) = self.console.pending_control.pop_front() {
                    self.pending[qi].push_back(b);
                }
            }
            self.deliver_pending(bus, qi);
            return;
        }
        let mut guard = 0u32;
        loop {
            let mut skip = (0, 0, false);
            let Some(chain) = self.peek_chain(bus, qi, &mut skip) else {
                break;
            };
            self.consume(&chain, qi);
            let len = match self.cfg.backend {
                Backend::Net => {
                    if qi == 2 * self.cfg.max_queue_pairs as usize {
                        self.handle_ctrl(bus, &chain)
                    } else {
                        self.handle_tx(bus, &chain)
                    }
                }
                Backend::Blk => self.handle_blk(bus, &chain),
                Backend::Gpu => {
                    if qi == usize::from(virtio::gpu::CURSOR_QUEUE) {
                        self.gpu.handle_cursor(bus, &chain)
                    } else {
                        let err = self.take_fault(Fault::GpuError);
                        self.gpu.handle_ctrl(bus, &chain, &self.cfg.gpu, err)
                    }
                }
                Backend::Input => self.input.handle_status(bus, &chain),
                Backend::Console => {
                    if qi == usize::from(virtio::console::CTRL_TX_QUEUE) {
                        let multiport =
                            Features(self.driver_features).has(virtio::console::wire::F_MULTIPORT);
                        let n =
                            self.console
                                .handle_control(bus, &chain, &self.cfg.console, multiport);
                        // Answers go out on the control receive queue.
                        let rx = usize::from(virtio::console::CTRL_RX_QUEUE);
                        while let Some(b) = self.console.pending_control.pop_front() {
                            self.pending[rx].push_back(b);
                        }
                        n
                    } else {
                        let port = virtio::console::queue_port(qi as u16).map_or(0, |p| p.0);
                        self.console.handle_tx(bus, &chain, port)
                    }
                }
                Backend::Scsi => {
                    if qi == usize::from(virtio::scsi::CTRL_QUEUE) {
                        self.scsi.handle_control(bus, &chain, &self.cfg.scsi)
                    } else {
                        let fail = self.take_fault(Fault::ScsiFailure);
                        self.scsi.handle_request(bus, &chain, &self.cfg.scsi, fail)
                    }
                }
                Backend::Rng => {
                    let limit = self
                        .faults
                        .iter()
                        .position(|f| matches!(f, Fault::RngShort(_)))
                        .map(|i| match self.faults.remove(i) {
                            Fault::RngShort(n) => n,
                            _ => unreachable!(),
                        });
                    self.rng.handle(bus, &chain, limit)
                }
                Backend::Balloon => {
                    let inflate = qi == usize::from(virtio::balloon::INFLATE_QUEUE);
                    self.balloon.handle_pfns(bus, &chain, inflate)
                }
            };
            self.complete(bus, qi, &chain, len);
            guard += 1;
            if guard > 100_000 {
                break;
            }
        }
        // A control message may have been queued by the handler above.
        if self.cfg.backend == Backend::Console {
            let rx = usize::from(virtio::console::CTRL_RX_QUEUE);
            if rx < self.queues.len() {
                self.deliver_pending(bus, rx);
            }
        }
    }

    fn process_all(&mut self, bus: &mut Bus) {
        if !self.live() {
            return;
        }
        for qi in 0..self.queues.len() {
            self.process_queue(bus, qi);
        }
    }

    // ------------------------------------------------------------------
    // Net backend
    // ------------------------------------------------------------------

    fn handle_tx(&mut self, bus: &mut Bus, chain: &Chain) -> u32 {
        let bytes = chain.out_bytes(bus);
        let h = self.hdr_len();
        if bytes.len() >= h {
            let frame = bytes[h..].to_vec();
            if self.cfg.loopback {
                self.pending_rx.push_back(frame.clone());
            }
            self.transmitted.push_back(frame);
        }
        0
    }

    /// Deliver `frame` into the receive queue of `pair`. Mergeable: as many
    /// buffers as needed, `num_buffers` in the first header. Otherwise one
    /// chain that must hold header plus frame.
    fn deliver(&mut self, bus: &mut Bus, pair: u16, frame: &[u8]) -> bool {
        let qi = 2 * pair as usize;
        if qi >= self.queues.len()
            || !self.queues[qi].info.enabled
            || self.queues[qi].info.desc == 0
        {
            return false;
        }
        let h = self.hdr_len();
        let mergeable = Features(self.driver_features).contains(NetFeatures::MRG_RXBUF.into());
        let total = h + frame.len();
        // Collect enough chains without consuming.
        let mut chains = Vec::new();
        let mut cap = 0u64;
        let mut skip = (0, 0, false);
        while cap < total as u64 {
            let Some(c) = self.peek_chain(bus, qi, &mut skip) else {
                return false;
            };
            cap += c.in_capacity();
            chains.push(c);
            if !mergeable {
                break;
            }
        }
        if cap < total as u64 {
            return false;
        }
        let mut payload = Vec::with_capacity(total);
        let hdr = netw::NetHdr {
            flags: 0,
            gso_type: 0,
            hdr_len: 0,
            gso_size: 0,
            csum_start: 0,
            csum_offset: 0,
            num_buffers: chains.len() as u16,
        };
        payload.extend_from_slice(&hdr.encode()[..h]);
        payload.extend_from_slice(frame);
        let mut off = 0usize;
        for c in &chains {
            let avail = c.in_capacity() as usize;
            let n = avail.min(payload.len() - off);
            let written = c.write_in(bus, &payload[off..off + n]);
            off += n;
            self.consume(c, qi);
            self.complete(bus, qi, c, written);
            if off >= payload.len() {
                break;
            }
        }
        true
    }

    fn handle_ctrl(&mut self, bus: &mut Bus, chain: &Chain) -> u32 {
        let bytes = chain.out_bytes(bus);
        self.net.commands += 1;
        let ok = if bytes.len() < 2 || self.take_fault(Fault::CtrlReject) {
            false
        } else {
            let class = bytes[0];
            let cmd = bytes[1];
            let p = &bytes[2..];
            match (class, cmd) {
                (netw::CTRL_RX, netw::CTRL_RX_PROMISC) if p.len() == 1 => {
                    self.net.promisc = p[0] != 0;
                    true
                }
                (netw::CTRL_RX, netw::CTRL_RX_ALLMULTI) if p.len() == 1 => {
                    self.net.allmulti = p[0] != 0;
                    true
                }
                (netw::CTRL_MAC, netw::CTRL_MAC_TABLE_SET) if p.len() >= 8 => {
                    let uc = u32::from_le_bytes([p[0], p[1], p[2], p[3]]) as usize;
                    let uc_end = 4 + uc * 6;
                    if p.len() < uc_end + 4 {
                        false
                    } else {
                        let mc = u32::from_le_bytes([
                            p[uc_end],
                            p[uc_end + 1],
                            p[uc_end + 2],
                            p[uc_end + 3],
                        ]) as usize;
                        if p.len() < uc_end + 4 + mc * 6 {
                            false
                        } else {
                            self.net.uc_table = (0..uc)
                                .map(|i| p[4 + i * 6..10 + i * 6].try_into().unwrap())
                                .collect();
                            self.net.mc_table = (0..mc)
                                .map(|i| {
                                    p[uc_end + 4 + i * 6..uc_end + 10 + i * 6]
                                        .try_into()
                                        .unwrap()
                                })
                                .collect();
                            true
                        }
                    }
                }
                (netw::CTRL_MAC, netw::CTRL_MAC_ADDR_SET) if p.len() == 6 => {
                    self.mac.copy_from_slice(p);
                    true
                }
                (netw::CTRL_VLAN, netw::CTRL_VLAN_ADD) if p.len() == 2 => {
                    self.net.vlans.insert(u16::from_le_bytes([p[0], p[1]]));
                    true
                }
                (netw::CTRL_VLAN, netw::CTRL_VLAN_DEL) if p.len() == 2 => {
                    self.net.vlans.remove(&u16::from_le_bytes([p[0], p[1]]));
                    true
                }
                (netw::CTRL_ANNOUNCE, netw::CTRL_ANNOUNCE_ACK) => {
                    self.net.announce = false;
                    true
                }
                (netw::CTRL_MQ, netw::CTRL_MQ_VQ_PAIRS_SET) if p.len() == 2 => {
                    let n = u16::from_le_bytes([p[0], p[1]]);
                    if (1..=self.cfg.max_queue_pairs).contains(&n) {
                        self.net.queue_pairs = n;
                        true
                    } else {
                        false
                    }
                }
                (netw::CTRL_GUEST_OFFLOADS, netw::CTRL_GUEST_OFFLOADS_SET) if p.len() == 8 => {
                    self.net.guest_offloads = u64::from_le_bytes(p.try_into().unwrap());
                    true
                }
                _ => false,
            }
        };
        chain.write_last_in_byte(bus, if ok { netw::NET_OK } else { netw::NET_ERR });
        1
    }

    // ------------------------------------------------------------------
    // Blk backend
    // ------------------------------------------------------------------

    fn handle_blk(&mut self, bus: &mut Bus, chain: &Chain) -> u32 {
        let out = chain.out_bytes(bus);
        if out.len() < blkw::OUT_HDR_LEN {
            chain.write_last_in_byte(bus, blkw::S_IOERR);
            self.io_errors += 1;
            return 1;
        }
        let hdr = blkw::OutHdr::decode(&out[..blkw::OUT_HDR_LEN]);
        let data_out = &out[blkw::OUT_HDR_LEN..];
        // Everything the device writes except the status byte.
        let in_cap = chain.in_capacity() as usize;
        let data_in_cap = in_cap.saturating_sub(1);
        let cap_bytes = self.capacity << blkw::SECTOR_SHIFT;
        let forced_err = self.take_fault(Fault::IoError);
        let (status, written): (u8, u32) = if forced_err {
            (blkw::S_IOERR, 0)
        } else {
            match hdr.type_ {
                blkw::T_IN => {
                    let start = hdr.sector << blkw::SECTOR_SHIFT;
                    let len = data_in_cap as u64;
                    if !len.is_multiple_of(u64::from(blkw::SECTOR_SIZE)) || start + len > cap_bytes
                    {
                        (blkw::S_IOERR, 0)
                    } else {
                        let data = self.store[start as usize..(start + len) as usize].to_vec();
                        let w = chain.write_in(bus, &data);
                        (blkw::S_OK, w)
                    }
                }
                blkw::T_OUT => {
                    let start = hdr.sector << blkw::SECTOR_SHIFT;
                    let len = data_out.len() as u64;
                    if self.cfg.read_only
                        || !len.is_multiple_of(u64::from(blkw::SECTOR_SIZE))
                        || start + len > cap_bytes
                    {
                        (blkw::S_IOERR, 0)
                    } else {
                        self.store[start as usize..(start + len) as usize]
                            .copy_from_slice(data_out);
                        (blkw::S_OK, 0)
                    }
                }
                blkw::T_FLUSH => (blkw::S_OK, 0),
                blkw::T_GET_ID => {
                    let w = chain.write_in(bus, &SERIAL[..data_in_cap.min(SERIAL.len())]);
                    (blkw::S_OK, w)
                }
                blkw::T_DISCARD | blkw::T_WRITE_ZEROES => {
                    let f = Features(self.driver_features);
                    let allowed = if hdr.type_ == blkw::T_DISCARD {
                        f.contains(BlkFeatures::DISCARD.into())
                    } else {
                        f.contains(BlkFeatures::WRITE_ZEROES.into())
                    };
                    if !allowed
                        || !data_out.len().is_multiple_of(blkw::DISCARD_SEGMENT_LEN)
                        || data_out.is_empty()
                    {
                        (blkw::S_UNSUPP, 0)
                    } else if self.cfg.read_only {
                        (blkw::S_IOERR, 0)
                    } else {
                        let mut st = blkw::S_OK;
                        for seg in data_out.chunks(blkw::DISCARD_SEGMENT_LEN) {
                            let d = blkw::DiscardSegment::decode(seg);
                            let start = d.sector << blkw::SECTOR_SHIFT;
                            let len = u64::from(d.num_sectors) << blkw::SECTOR_SHIFT;
                            if start + len > cap_bytes
                                || (hdr.type_ == blkw::T_DISCARD && d.flags != 0)
                            {
                                st = blkw::S_IOERR;
                                break;
                            }
                            self.store[start as usize..(start + len) as usize].fill(0);
                        }
                        (st, 0)
                    }
                }
                _ => (blkw::S_UNSUPP, 0),
            }
        };
        if status != blkw::S_OK {
            self.io_errors += 1;
        }
        chain.write_last_in_byte(bus, status);
        written + 1
    }
}

fn bus_u16(bus: &Bus, addr: u64) -> u16 {
    let mut b = [0u8; 2];
    bus.read(BusAddr(addr), &mut b);
    u16::from_le_bytes(b)
}

impl Device for VirtioModel {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        match self.cfg.transport {
            TransportKind::Legacy => self.legacy_read(offset, width),
            TransportKind::Mmio { .. } => {
                VirtioModel::mmio_reg_read(self, offset, width) & width.mask()
            }
            TransportKind::Modern => {
                if offset < COMMON_OFF + REGION_LEN {
                    self.common_read(offset - COMMON_OFF, width)
                } else if offset < ISR_OFF + REGION_LEN {
                    let v = self.isr;
                    self.isr = 0;
                    u64::from(v) & width.mask()
                } else if offset < DEVICE_OFF + REGION_LEN {
                    let img = self.device_config_image();
                    Self::read_bytes_image(&img, offset - DEVICE_OFF, width)
                } else {
                    0
                }
            }
        }
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        match self.cfg.transport {
            TransportKind::Legacy => self.legacy_write(cx, offset, width, value),
            TransportKind::Mmio { .. } => {
                VirtioModel::mmio_reg_write(self, cx, offset, width, value);
            }
            TransportKind::Modern => {
                if offset < COMMON_OFF + REGION_LEN {
                    let was_live = self.live();
                    self.common_write(cx, offset - COMMON_OFF, width, value);
                    if !was_live && self.live() {
                        self.init_suppression(cx);
                        self.process_all(cx);
                    }
                } else if offset < ISR_OFF + REGION_LEN {
                } else if offset < DEVICE_OFF + REGION_LEN {
                    self.device_config_write(offset - DEVICE_OFF, width, value);
                } else {
                    let rel = offset - NOTIFY_OFF;
                    let index = (rel / NOTIFY_MULT as usize) as u16;
                    self.notify(cx, index);
                }
            }
        }
        if self.cfg.transport == TransportKind::Legacy
            && offset == lregs::VIRTIO_PCI_STATUS.offset
            && self.live()
        {
            self.init_suppression(cx);
            self.process_all(cx);
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = now;
        if !self.live() {
            return None;
        }
        let due = self.process_at.is_some_and(|t| t <= now);
        let polling = matches!(
            self.cfg.kick_policy,
            KickPolicy::Poll | KickPolicy::Batch(_)
        );
        if due {
            self.process_at = None;
            for qi in 0..self.queues.len() {
                if self.queues[qi].pending {
                    self.queues[qi].pending = false;
                    self.process_queue(cx, qi);
                }
            }
        }
        if polling || due {
            self.process_all(cx);
        } else {
            if !self.pending_rx.is_empty() {
                // Receive queues are always serviced when frames wait.
                for qi in 0..self.queues.len() {
                    if self.is_rx_queue(qi) {
                        self.process_queue(cx, qi);
                    }
                }
            }
            // Held queues likewise: anything queued goes out as soon as a
            // buffer is there.
            for qi in 0..self.queues.len() {
                if self.is_held_queue(qi) && !self.pending[qi].is_empty() {
                    self.deliver_pending(cx, qi);
                }
            }
        }
        self.process_at
    }

    fn irq_asserted(&self) -> bool {
        self.isr != 0 || !self.vectors.is_empty()
    }

    /// The vectors raised since the last [`clear_vectors`](Self::clear_vectors).
    fn asserted_vectors(&self) -> Vec<u16> {
        self.vectors.iter().copied().collect()
    }
}

/// The function's 256-byte configuration space, as a [`PciConfig`]: a
/// [`sim::pci::ConfigBytes`] filled the way QEMU fills a virtio-pci
/// function's. Only the command register is writable.
#[derive(Debug, Clone)]
pub struct PciConfigModel(ConfigBytes);

impl PciConfigModel {
    /// Build the configuration space for `cfg`: vendor `0x1af4`, the
    /// device id, subsystem ids, revision 0 (legacy) or 1 (modern), and
    /// for the modern transport QEMU's vendor capability list (common at
    /// `0x40`, ISR, device, notify with multiplier 4, PCI_CFG window).
    #[must_use]
    pub fn new(cfg: &ModelConfig) -> Self {
        let sub: u16 = cfg.backend.device_type_id();
        let mut c = ConfigBytes::new()
            .with_id(PciId::new(VENDOR_REDHAT_QUMRANET, cfg.pci_device_id()))
            .with_subsystem(PciId::new(VENDOR_REDHAT_QUMRANET, sub))
            .with_revision(match cfg.transport {
                TransportKind::Legacy => 0,
                TransportKind::Modern | TransportKind::Mmio { .. } => 1,
            });
        if matches!(
            cfg.transport,
            TransportKind::Modern | TransportKind::Mmio { .. }
        ) {
            // `struct virtio_pci_cap` after its two-byte header: cap_len,
            // cfg_type, bar, id, padding[2], offset, length (then
            // `notify_off_multiplier` for the notify capability).
            let body = |len: u8, ty: u8, bar: u8, off: u32, length: u32, mult: Option<u32>| {
                let mut b = [0u8; 18];
                b[0] = len;
                b[1] = ty;
                b[2] = bar;
                b[6..10].copy_from_slice(&off.to_le_bytes());
                b[10..14].copy_from_slice(&length.to_le_bytes());
                if let Some(m) = mult {
                    b[14..18].copy_from_slice(&m.to_le_bytes());
                }
                b
            };
            let region = REGION_LEN as u32;
            c.add_capability(
                PCI_CAP_ID_VNDR,
                16,
                &body(
                    16,
                    cap::CAP_COMMON_CFG,
                    MODERN_BAR,
                    COMMON_OFF as u32,
                    COMMON_LEN,
                    None,
                ),
            );
            c.add_capability(
                PCI_CAP_ID_VNDR,
                16,
                &body(
                    16,
                    cap::CAP_ISR_CFG,
                    MODERN_BAR,
                    ISR_OFF as u32,
                    region,
                    None,
                ),
            );
            c.add_capability(
                PCI_CAP_ID_VNDR,
                16,
                &body(
                    16,
                    cap::CAP_DEVICE_CFG,
                    MODERN_BAR,
                    DEVICE_OFF as u32,
                    region,
                    None,
                ),
            );
            c.add_capability(
                PCI_CAP_ID_VNDR,
                20,
                &body(
                    20,
                    cap::CAP_NOTIFY_CFG,
                    MODERN_BAR,
                    NOTIFY_OFF as u32,
                    region,
                    Some(NOTIFY_MULT),
                ),
            );
            c.add_capability(
                PCI_CAP_ID_VNDR,
                20,
                &body(20, cap::CAP_PCI_CFG, 0, 0, 0, None),
            );
        }
        Self(c)
    }
    /// The raw bytes.
    #[must_use]
    pub fn bytes(&self) -> [u8; 256] {
        self.0.bytes()
    }
}

impl PciConfig for PciConfigModel {
    fn read32(&self, offset: u16) -> u32 {
        self.0.read32(offset)
    }
    fn write32(&self, offset: u16, value: u32) {
        // Only the command register is writable here.
        if offset & !3 == PCI_COMMAND {
            self.0.write32(offset, value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use virtio::pci::cap::discover;

    #[test]
    fn config_space_discovers_like_qemu() {
        let c = PciConfigModel::new(&ModelConfig::net());
        let l = discover(&c).unwrap().unwrap();
        assert_eq!(l.common.offset, COMMON_OFF as u32);
        assert_eq!(l.notify_off_multiplier, NOTIFY_MULT);
        assert_eq!(hw::PciId::read_from(&c), hw::PciId::new(0x1af4, 0x1041));
        let c = PciConfigModel::new(&ModelConfig::blk().legacy());
        assert_eq!(discover(&c), Ok(None));
        assert_eq!(hw::PciId::read_from(&c), hw::PciId::new(0x1af4, 0x1001));
        assert_eq!(hw::PciId::read_subsystem_from(&c).device, 2);
        assert_eq!(c.read8(0x08), 0);
    }

    #[test]
    fn reset_and_features_ok_policy() {
        let mut m = VirtioModel::new(ModelConfig::blk());
        let mut bus = Ctx::new(BusAddr(0x1000));
        m.mmio_write(&mut bus, 20, Width::W8, 1);
        assert_eq!(m.status().0, 1);
        // Ask for a feature the device did not offer: FEATURES_OK refused.
        m.mmio_write(&mut bus, 8, Width::W32, 1);
        m.mmio_write(&mut bus, 12, Width::W32, 1); // bit 32: VERSION_1, offered
        m.mmio_write(&mut bus, 8, Width::W32, 0);
        m.mmio_write(&mut bus, 12, Width::W32, 1 << 17); // ZONED: not offered
        m.mmio_write(&mut bus, 20, Width::W8, 1 | 2 | 8);
        assert!(!m.status().is_set(DeviceStatus::FEATURES_OK));
        m.mmio_write(&mut bus, 12, Width::W32, 0);
        m.mmio_write(&mut bus, 20, Width::W8, 1 | 2 | 8);
        assert!(m.status().is_set(DeviceStatus::FEATURES_OK));
        m.mmio_write(&mut bus, 20, Width::W8, 0);
        assert_eq!(m.status().0, 0);
        m.inject(Fault::StatusStuckOnReset);
        m.mmio_write(&mut bus, 20, Width::W8, 3);
        m.mmio_write(&mut bus, 20, Width::W8, 0);
        assert_eq!(m.status().0, 3);
        assert_eq!(
            m.mmio_read(&mut bus, 18, Width::W16),
            2,
            "two request queues"
        );
        m.vanish();
        assert_eq!(m.mmio_read(&mut bus, 18, Width::W16), 0xffff);
    }
}
