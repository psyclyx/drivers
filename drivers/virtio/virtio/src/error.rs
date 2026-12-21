//! Everything that can go wrong, as data.
//!
//! Linux reports failures as `-ENODEV`/`-EINVAL`/`-EBUSY`/`-ENOENT` and
//! marks the device `FAILED` or the virtqueue `broken`. Here every failure
//! is an [`Error`] (`hw::Error` over this crate's vocabulary) the caller
//! sees, so it can decide between retrying, resetting and giving up:
//! `Timeout`, `Gone`, `Invalid`, `Unsupported`, or `Device` for what the
//! device reported ([`Fault`]).

use hw::RingError;

use crate::pci::DeviceStatus;
use crate::pci::cap::Malformed;
use crate::ring::BadRing;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// Trusty IPC online notification.
        #[cfg(feature = "trusty")]
        TrustyOnline => "Trusty IPC online notification",
        /// Trusty IPC connection response.
        #[cfg(feature = "trusty")]
        TrustyConnect => "Trusty IPC connection response",
        /// Trusty IPC transmit queue space.
        #[cfg(feature = "trusty")]
        TrustySpace => "Trusty IPC transmit queue space",
        /// `device_status` to read zero after a reset (`vp_modern_reset()`).
        StatusClear => "device_status to clear after reset",
        /// `queue_reset` to read zero (`vp_modern_set_queue_reset()`).
        QueueReset => "queue_reset to clear",
        /// `queue_enable` to read zero after a queue reset.
        QueueDisabled => "queue_enable to clear after queue reset",
        /// The used entry of a control-queue command (virtio-net
        /// `virtnet_send_command_reply()`, virtio-console
        /// `__send_control_msg()`, virtio-scsi `virtscsi_tmf()`).
        CtrlCommand => "control virtqueue command completion",
        /// The used entry of a request issued through a synchronous helper.
        Request => "request completion",
        /// The response to a virtio-gpu control command
        /// (`virtio_gpu_init()`'s `wait_event_timeout`).
        #[cfg(feature = "gpu")]
        GpuResponse => "virtio-gpu control response",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// The Trusty transport is in the wrong state.
        #[cfg(feature = "trusty")]
        TrustyState => "The Trusty transport is in the wrong state",
        /// The buffer is not a complete aligned Trusty memory object.
        #[cfg(feature = "trusty")]
        TrustyBuffer => "The buffer is not a complete aligned Trusty memory object",
        /// Trusty device, message or attachment capacity exceeded.
        #[cfg(feature = "trusty")]
        TrustyLimit => "Trusty device, message or attachment capacity exceeded",
        /// The Trusty channel is unavailable or stale.
        #[cfg(feature = "trusty")]
        TrustyChannel => "The Trusty channel is unavailable or stale",
        /// The service name cannot be encoded.
        #[cfg(feature = "trusty")]
        TrustyService => "The service name cannot be encoded",
        /// Missing, duplicate or invalid shared memory object.
        #[cfg(feature = "trusty")]
        TrustyObject => "Missing, duplicate or invalid shared memory object",
        /// A ring buffer is too small for its queue size.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A ring buffer is not aligned as the transport requires.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A queue size that is zero, not a power of two, larger than the
        /// device allows or larger than the state table
        /// (`vring_alloc_queue_split()`: "Bad virtqueue length").
        QueueSize(u16) => "bad virtqueue length {}",
        /// A queue index the device does not have.
        QueueIndex(u16) => "no queue {}",
        /// The queue has size zero or is already enabled (`setup_vq()`:
        /// `-ENOENT`).
        QueueUnavailable { index: u16 } => "queue {index} has size 0 or is already enabled",
        /// A synchronous helper found its queue without room for the
        /// chain: the queue it was given carries other requests.
        QueueFull { need: u16, free: u16 } => "queue full: chain needs {need} descriptors, {free} free",
        /// A vendor capability is malformed (`vp_modern_map_capability()`).
        Capability(Malformed) => "malformed virtio capability: {}",
        /// A feature was offered without one it depends on
        /// (`virtnet_validate_features()`), or `refine_features` added one.
        FeatureDependency { feature: u32, needs: u32 } => "feature {feature} needs feature {needs}",
        /// A legacy queue's descriptor table address does not fit the 32-bit
        /// PFN register (`setup_vq()`: "legacy virtio-pci must not be used
        /// with RAM above ...").
        PfnOutOfRange => "queue address does not fit the 32-bit page frame register",
        /// The three ring areas are not laid out as the legacy transport
        /// requires (`vring_init()` with `VIRTIO_PCI_VRING_ALIGN`).
        LegacyLayout => "ring areas not in the legacy vring_init() layout",
        /// A chain needs more descriptors than the ring has, or more than an
        /// indirect table holds.
        ChainTooLong { need: u16, max: u16 } => "chain of {need} descriptors, at most {max}",
        /// A chain with no buffers (`BUG_ON(total_sg == 0)`).
        EmptyChain => "empty chain",
        /// A request with more data segments than the device accepts.
        TooManySegments { have: u32, max: u32 } => "{have} data segments, at most {max}",
        /// A payload length that does not fit the request (an odd number of
        /// sectors, a buffer longer than `u32`).
        Length(u32) => "length {} does not fit the request",
        /// A control-path call out of order (negotiating before resetting,
        /// setting up queues after `DRIVER_OK` without a queue reset).
        Lifecycle { state: crate::ctrl::State } => "not allowed in state {state:?}",
        /// A virtio-mmio region whose `MagicValue` is not `"virt"`
        /// (`virtio_mmio_probe()`: "Wrong magic value").
        MmioMagic(u32) => "wrong virtio-mmio magic value {:#x}",
        /// A virtio-mmio region with device id 0: a placeholder transport
        /// with nothing behind it (`virtio_mmio_probe()`).
        MmioPlaceholder => "virtio-mmio placeholder (device id 0)",
        /// A scanout index at or beyond `num_scanouts` (virtio-gpu).
        #[cfg(feature = "gpu")]
        Scanout(u32) => "no scanout {}",
        /// A port id at or beyond `max_nr_ports` (virtio-console
        /// `handle_control_message()`: "out-of-bound id").
        #[cfg(feature = "console")]
        Port(u32) => "no port {}",
        /// A LUN that does not fit the single-level `0x40 | (lun >> 8)`
        /// addressing virtio-scsi uses (`virtio_scsi_init_hdr()`): `lun >=
        /// 0x4000`.
        #[cfg(feature = "scsi")]
        Lun(u16) => "LUN {} beyond single-level addressing",
    }

    /// Something this driver does not do or the device must do differently.
    pub enum Unsupported {
        /// No Trusty IPC device in the resource table.
        #[cfg(feature = "trusty")]
        TrustyDevice => "No Trusty IPC device in the resource table",
        /// A modern device without `VIRTIO_F_VERSION_1`
        /// (`vp_finalize_features()`).
        NoVersion1 => "device lacks VIRTIO_F_VERSION_1",
        /// The platform requires `VIRTIO_F_ACCESS_PLATFORM` and the device does
        /// not offer it (`virtio_features_ok()`).
        NoAccessPlatform => "device lacks VIRTIO_F_ACCESS_PLATFORM",
        /// No queue reset: `VIRTIO_F_RING_RESET` not negotiated, a legacy or
        /// virtio-mmio transport, or a common configuration that does not
        /// reach `queue_reset` (`vp_check_common_size()`).
        QueueReset => "no queue reset",
        /// The ring type the queue was built for was not negotiated
        /// (a packed queue without `VIRTIO_F_RING_PACKED`, or the reverse).
        RingType => "ring type not negotiated",
        /// A virtio-mmio `Version` outside `1..=3` (`virtio_mmio_probe()`:
        /// "Version %ld not supported!").
        MmioVersion(u32) => "virtio-mmio version {}",
        /// A feature the device-type code does not implement.
        Feature(u32) => "feature {}",
    }

    /// What the device reported.
    pub enum Fault {
        /// Trusty transport failure.
        #[cfg(feature = "trusty")]
        TrustyMonitor(hw::Kind) => "Trusty transport failed with {:?}",
        /// Trusty operation failed.
        #[cfg(feature = "trusty")]
        TrustyStatus(i32) => "Trusty status {}",
        /// Malformed Trusty virtio resource table.
        #[cfg(feature = "trusty")]
        TrustyTable => "Malformed Trusty virtio resource table",
        /// Malformed Trusty IPC message.
        #[cfg(feature = "trusty")]
        TrustyMessage => "Malformed Trusty IPC message",
        /// Trusty IPC endpoint disconnected.
        #[cfg(feature = "trusty")]
        TrustyOffline => "Trusty IPC endpoint disconnected",
        /// Trusty IPC connection refused.
        #[cfg(feature = "trusty")]
        TrustyRejected(u32) => "Trusty IPC connection refused with status {}",
        /// The device cleared `FEATURES_OK` after the driver set it
        /// (`virtio_features_ok()`: "virtio: device refuses features").
        FeaturesRejected { status: DeviceStatus } => "device refuses features (status {status:?})",
        /// The device set `DEVICE_NEEDS_RESET` (`VIRTIO_CONFIG_S_NEEDS_RESET`);
        /// the caller must reset and reinitialise.
        NeedsReset => "device needs reset",
        /// The device read `VIRTIO_MSI_NO_VECTOR` back after a vector write:
        /// it ran out of MSI-X resources (`vp_active_vq()` /
        /// `vp_request_msix_vectors()`: `-EBUSY`). `index` is the queue, or
        /// `None` for the configuration vector.
        VectorRejected { index: Option<u16> } => "device rejected the MSI-X vector (queue {index:?})",
        /// A virtqueue is broken: the device wrote an unusable used entry
        /// (`BAD_RING()`).
        QueueBroken(BadRing) => "virtqueue broken: {}",
        /// The device's configuration space kept changing under a multi-field
        /// read for `Config::generation_retries` attempts.
        ConfigUnstable => "configuration generation kept changing",
        /// A virtio-net control command returned `VIRTIO_NET_ERR`.
        #[cfg(feature = "net")]
        CtrlRejected { class: u8, cmd: u8 } => "control command class {class} cmd {cmd} rejected",
        /// A virtio-blk request completed with a status other than
        /// `VIRTIO_BLK_S_OK`.
        #[cfg(feature = "blk")]
        Blk(crate::blk::wire::Status) => "block request failed: {:?}",
        /// A virtio-gpu control command was answered with an error response
        /// (`VIRTIO_GPU_RESP_ERR_*`) or a response of the wrong type
        /// (`virtio_gpu_dequeue_ctrl_func()`: "response 0x%x (command 0x%x)").
        #[cfg(feature = "gpu")]
        Gpu { command: u32, response: crate::gpu::wire::Response } => "gpu command {command:#x} answered {response:?}",
        /// A virtio-scsi request completed with a `response` other than
        /// `VIRTIO_SCSI_S_OK` (`virtscsi_complete_cmd()`'s host byte), or a
        /// task management function other than `OK`/`FUNCTION_SUCCEEDED`
        /// (`virtscsi_tmf()`).
        #[cfg(feature = "scsi")]
        Scsi(crate::scsi::wire::Response) => "scsi request failed: {:?}",
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

impl From<BadRing> for Error {
    fn from(f: BadRing) -> Self {
        Fault::QueueBroken(f).into()
    }
}

impl From<Malformed> for Invalid {
    fn from(m: Malformed) -> Self {
        Invalid::Capability(m)
    }
}

impl From<Malformed> for Error {
    fn from(m: Malformed) -> Self {
        Invalid::Capability(m).into()
    }
}
