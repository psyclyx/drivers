//! Everything that can go wrong, as data.
//!
//! Linux reports failures as `-ENODEV`/`-EINVAL`/`-EBUSY`/`-ENOENT` and
//! marks the device `FAILED` or the virtqueue `broken`. Here every failure
//! is a value the caller sees, so it can decide between retrying,
//! resetting and giving up.

use pure_hw::{PciId, RingError, Timeout, WaitError};

use crate::pci::DeviceStatus;
use crate::ring::Fault;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register reads all ones: the device is no longer on the bus.
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device offers something this driver does not implement, or
    /// lacks something it requires.
    Unsupported(Unsupported),
    /// The device cleared `FEATURES_OK` after the driver set it
    /// (`virtio_features_ok()`: "virtio: device refuses features").
    FeaturesRejected {
        /// The status that was read back.
        status: DeviceStatus,
    },
    /// The device set `DEVICE_NEEDS_RESET` (`VIRTIO_CONFIG_S_NEEDS_RESET`);
    /// the caller must reset and reinitialise.
    NeedsReset,
    /// The device read `VIRTIO_MSI_NO_VECTOR` back after a vector write:
    /// it ran out of MSI-X resources (`vp_active_vq()` /
    /// `vp_request_msix_vectors()`: `-EBUSY`).
    VectorRejected {
        /// The queue, or `None` for the configuration vector.
        index: Option<u16>,
    },
    /// The queue has size zero or is already enabled (`setup_vq()`:
    /// `-ENOENT`), or lies beyond `num_queues`.
    QueueUnavailable {
        /// The queue index.
        index: u16,
    },
    /// A virtqueue is broken: the device wrote an unusable used entry
    /// (`BAD_RING()`).
    QueueBroken(Fault),
    /// The device's configuration space kept changing under a multi-field
    /// read for `Config::generation_retries` attempts.
    ConfigUnstable,
    /// A virtio-net control command returned `VIRTIO_NET_ERR`.
    CtrlRejected {
        /// `virtio_net_ctrl_hdr.class`.
        class: u8,
        /// `virtio_net_ctrl_hdr.cmd`.
        cmd: u8,
    },
    /// A virtio-blk request completed with a status other than
    /// `VIRTIO_BLK_S_OK`.
    Blk(crate::blk::wire::Status),
    /// A virtio-gpu control command was answered with an error response
    /// (`VIRTIO_GPU_RESP_ERR_*`) or a response of the wrong type
    /// (`virtio_gpu_dequeue_ctrl_func()`: "response 0x%x (command 0x%x)").
    Gpu {
        /// `virtio_gpu_ctrl_hdr.type` of the command.
        command: u32,
        /// The response type.
        response: crate::gpu::wire::Response,
    },
    /// A virtio-scsi request completed with a `response` other than
    /// `VIRTIO_SCSI_S_OK` (`virtscsi_complete_cmd()`'s host byte), or a
    /// task management function other than `OK`/`FUNCTION_SUCCEEDED`
    /// (`virtscsi_tmf()`).
    Scsi(crate::scsi::wire::Response),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `device_status` to read zero after a reset (`vp_modern_reset()`).
    StatusClear,
    /// `queue_reset` to read zero (`vp_modern_set_queue_reset()`).
    QueueReset,
    /// `queue_enable` to read zero after a queue reset.
    QueueDisabled,
    /// The used entry of a control-queue command (virtio-net
    /// `virtnet_send_command_reply()`, virtio-console
    /// `__send_control_msg()`, virtio-scsi `virtscsi_tmf()`).
    CtrlCommand,
    /// The used entry of a request issued through a synchronous helper.
    Request,
    /// The response to a virtio-gpu control command
    /// (`virtio_gpu_init()`'s `wait_event_timeout`).
    GpuResponse,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A ring buffer is too small for its queue size.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A ring buffer is not aligned as the transport requires.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A queue size that is zero, not a power of two, larger than the
    /// device allows or larger than the state table
    /// (`vring_alloc_queue_split()`: "Bad virtqueue length").
    QueueSize(u16),
    /// A queue index the device does not have.
    QueueIndex(u16),
    /// The PCI id is not a virtio device (`vp_modern_probe()`: "We only
    /// own devices >= 0x1000 and <= 0x107f").
    UnknownDevice(PciId),
    /// A vendor capability is malformed (`vp_modern_map_capability()`:
    /// bad length, bad alignment, reserved BAR).
    Capability(&'static str),
    /// A feature was offered without one it depends on
    /// (`virtnet_validate_features()`).
    FeatureDependency {
        /// The feature bit.
        feature: u32,
        /// The bit it needs.
        needs: u32,
    },
    /// A legacy queue's descriptor table address does not fit the 32-bit
    /// PFN register (`setup_vq()`: "legacy virtio-pci must not be used
    /// with RAM above ...").
    PfnOutOfRange,
    /// The three ring areas are not laid out as the legacy transport
    /// requires (`vring_init()` with `VIRTIO_PCI_VRING_ALIGN`).
    LegacyLayout,
    /// A chain needs more descriptors than the ring has, or more than an
    /// indirect table holds.
    ChainTooLong {
        /// Descriptors needed.
        need: u16,
        /// Descriptors available at most.
        max: u16,
    },
    /// A chain with no buffers (`BUG_ON(total_sg == 0)`).
    EmptyChain,
    /// A request with more data segments than the device accepts.
    TooManySegments {
        /// Segments supplied.
        have: u32,
        /// `seg_max` (clamped to the ring).
        max: u32,
    },
    /// A payload length that does not fit the request (an odd number of
    /// sectors, a buffer longer than `u32`).
    Length(u32),
    /// A control-path call out of order (negotiating before resetting,
    /// setting up queues after `DRIVER_OK` without a queue reset).
    Lifecycle {
        /// The state the controller was in.
        state: crate::ctrl::State,
    },
    /// A virtio-mmio region whose `MagicValue` is not `"virt"`
    /// (`virtio_mmio_probe()`: "Wrong magic value").
    MmioMagic(u32),
    /// A virtio-mmio region with device id 0: a placeholder transport
    /// with nothing behind it (`virtio_mmio_probe()`).
    MmioPlaceholder,
    /// A scanout index at or beyond `num_scanouts` (virtio-gpu).
    Scanout(u32),
    /// A port id at or beyond `max_nr_ports` (virtio-console
    /// `handle_control_message()`: "out-of-bound id").
    Port(u32),
    /// A LUN that does not fit the single-level `0x40 | (lun >> 8)`
    /// addressing virtio-scsi uses (`virtio_scsi_init_hdr()`): `lun >=
    /// 0x4000`.
    Lun(u16),
}

/// Something this driver does not do or the device must do differently.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// A modern device without `VIRTIO_F_VERSION_1`
    /// (`vp_finalize_features()`).
    NoVersion1,
    /// The platform requires `VIRTIO_F_ACCESS_PLATFORM` and the device does
    /// not offer it (`virtio_features_ok()`).
    NoAccessPlatform,
    /// The transport has no queue reset (`VIRTIO_F_RING_RESET` not
    /// negotiated, or legacy).
    QueueReset,
    /// The ring type the queue was built for was not negotiated
    /// (a packed queue without `VIRTIO_F_RING_PACKED`, or the reverse).
    RingType,
    /// An operation the legacy transport does not have.
    Legacy(&'static str),
    /// An operation the virtio-mmio transport does not have.
    Mmio(&'static str),
    /// A virtio-mmio `Version` outside `1..=3` (`virtio_mmio_probe()`:
    /// "Version %ld not supported!").
    MmioVersion(u32),
    /// A feature the device-type code does not implement.
    Feature(u32),
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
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

impl From<Fault> for Error {
    fn from(f: Fault) -> Self {
        Error::QueueBroken(f)
    }
}

impl Error {
    /// A [`WaitError`] from polling for `what`.
    #[must_use]
    pub fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Timeout(timeout) => Error::Timeout {
                waiting_for: what,
                timeout,
            },
            WaitError::Gone => Error::ControllerGone,
        }
    }
    /// A [`Timeout`] from polling for `what`.
    #[must_use]
    pub fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Wait::StatusClear => "device_status to clear after reset",
            Wait::QueueReset => "queue_reset to clear",
            Wait::QueueDisabled => "queue_enable to clear after queue reset",
            Wait::CtrlCommand => "control virtqueue command completion",
            Wait::Request => "request completion",
            Wait::GpuResponse => "virtio-gpu control response",
        })
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => f.write_str("device not responding (registers read all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(u) => write!(f, "not supported: {u:?}"),
            Error::FeaturesRejected { status } => {
                write!(f, "device refuses features: status {:#x}", status.0)
            }
            Error::NeedsReset => f.write_str("device needs reset"),
            Error::VectorRejected { index: Some(i) } => {
                write!(f, "device rejected the MSI-X vector for queue {i}")
            }
            Error::VectorRejected { index: None } => {
                f.write_str("device rejected the configuration MSI-X vector")
            }
            Error::QueueUnavailable { index } => {
                write!(
                    f,
                    "queue {index} is absent, has size 0 or is already enabled"
                )
            }
            Error::QueueBroken(fault) => write!(f, "virtqueue broken: {fault:?}"),
            Error::ConfigUnstable => f.write_str("configuration generation kept changing"),
            Error::CtrlRejected { class, cmd } => {
                write!(f, "control command class {class} cmd {cmd} rejected")
            }
            Error::Blk(s) => write!(f, "block request failed: {s:?}"),
            Error::Gpu { command, response } => {
                write!(f, "gpu command {command:#x} answered {response:?}")
            }
            Error::Scsi(r) => write!(f, "scsi request failed: {r:?}"),
        }
    }
}

impl core::error::Error for Error {}
