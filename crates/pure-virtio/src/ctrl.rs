//! The control path: device status handshake, feature negotiation, queue
//! activation, MSI-X vectors, configuration access, reset (Linux
//! `virtio.c`: `virtio_dev_probe()`, `virtio_features_ok()`,
//! `virtio_reset_device()`, `virtio_device_ready()`,
//! `virtio_config_changed()`; `virtio_pci_modern.c`: `vp_reset()`,
//! `vp_active_vq()`, `vp_modern_find_vqs()`, `vp_modern_disable_vq_and_reset()`;
//! `virtio_pci_common.c`: `vp_request_msix_vectors()`, `vp_interrupt()`).
//!
//! Every `async fn` yields only through `Hal::sleep` inside
//! [`pure_hw::wait::wait_for`]; every bound is in [`Timeouts`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `virtio_pci_probe()` + `vp_modern_probe()`/`vp_legacy_probe()` (reads only) |
//! | [`Controller::reset`] | `virtio_reset_device()` → `vp_reset()`, then `virtio_add_status(ACKNOWLEDGE)` of `register_virtio_device()` |
//! | [`Controller::negotiate`] | `virtio_dev_probe()` up to `finalize_features()` |
//! | [`Controller::refine_features`] | the driver's `validate()` changing features, re-finalised |
//! | [`Controller::features_ok`] | `virtio_features_ok()` |
//! | [`Controller::setup_queue`] | `setup_vq()` / `vp_active_vq()` |
//! | [`Controller::set_queue_vector`], [`set_config_vector`](Controller::set_config_vector) | `vp_modern_queue_vector()`, `vp_modern_config_vector()` |
//! | [`Controller::enable_queue`] | `vp_modern_set_queue_enable(.., true)` in `vp_modern_find_vqs()` |
//! | [`Controller::driver_ok`] | `virtio_device_ready()` |
//! | [`Controller::fail`] | `virtio_add_status(FAILED)` |
//! | [`Controller::isr`] | the `ioread8(isr)` of `vp_interrupt()` |
//! | [`Controller::read_config`] | `virtio_cread()`'s generation loop |
//! | [`Controller::reset_queue`] | `vp_modern_disable_vq_and_reset()` |

use core::time::Duration;

use pure_hw::pci::PCI_REVISION_ID;
use pure_hw::wait::wait_for;
use pure_hw::{Hal, PciConfig, PciId, log};

use crate::error::{Error, Invalid, Unsupported, Wait};
use crate::features::{self, Features};
use crate::pci::{DeviceStatus, Isr, Kind, MSI_NO_VECTOR, Transport};
use crate::quirks::{self, DeviceType, Quirks, VirtioIdentity};
use crate::ring::layout::valid_queue_size;
use crate::ring::{NotifyReg, QueueAddrs};

/// Every bounded wait and poll interval in the control path.
///
/// Linux bounds none of these: `vp_reset()` and `vp_modern_set_queue_reset()`
/// loop with `msleep(1)` until the device answers, and
/// `virtnet_send_command_reply()` spins. A pure driver must return, so the
/// bounds here are this crate's; the poll intervals are Linux's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `device_status` to read zero after writing it (`vp_reset()`:
    /// unbounded `msleep(1)` loop; bounded here at one second, which is
    /// also what NVMe's shortest `CAP.TO` allows a reset).
    pub reset: Duration,
    /// Poll interval for `reset` (`msleep(1)`).
    pub reset_poll: Duration,
    /// `queue_reset` then `queue_enable` to read zero
    /// (`vp_modern_set_queue_reset()`: unbounded `msleep(1)` loops).
    pub queue_reset: Duration,
    /// Poll interval for `queue_reset` (`msleep(1)`).
    pub queue_reset_poll: Duration,
    /// A control-virtqueue command's used entry
    /// (`virtnet_send_command_reply()`: unbounded `cpu_relax()` spin).
    pub ctrl_cmd: Duration,
    /// Poll interval for `ctrl_cmd`. Not from Linux (which spins).
    pub ctrl_cmd_poll: Duration,
    /// A request issued through a synchronous helper (blk-mq's default
    /// request timeout, `BLK_DEFAULT_SG_TIMEOUT` = 30 s, which is what
    /// virtio-blk requests get).
    pub request: Duration,
    /// Poll interval for `request`. Not from Linux (interrupt driven).
    pub request_poll: Duration,
    /// A virtio-gpu control command's response (`virtio_gpu_init()`:
    /// `wait_event_timeout(vgdev->resp_wq, !display_info_pending, 5 * HZ)`,
    /// the one virtio wait Linux does bound).
    pub gpu_response: Duration,
    /// Poll interval for `gpu_response`. Not from Linux (a wait queue).
    pub gpu_response_poll: Duration,
}

impl Timeouts {
    /// The values above.
    pub const LINUX: Self = Self {
        reset: Duration::from_secs(1),
        reset_poll: Duration::from_millis(1),
        queue_reset: Duration::from_secs(1),
        queue_reset_poll: Duration::from_millis(1),
        ctrl_cmd: Duration::from_secs(1),
        ctrl_cmd_poll: Duration::from_micros(10),
        request: Duration::from_secs(30),
        request_poll: Duration::from_micros(50),
        gpu_response: Duration::from_secs(5),
        gpu_response_poll: Duration::from_micros(50),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity. For a virtio-mmio device
    /// ([`for_mmio`](Self::for_mmio)) this is the modern PCI id the same
    /// device type would have (`0x1af4:0x1040 + id`), so `pci_quirks`
    /// keys the same row.
    pub pci_id: PciId,
    /// The virtio identity derived from it (`quirks::identify`).
    pub identity: VirtioIdentity,
    /// `PCI_REVISION_ID`; a legacy device must have 0
    /// (`VIRTIO_PCI_ABI_VERSION`). For virtio-mmio, the `Version` register.
    pub revision: u8,
    /// Platform policy.
    pub quirks: Quirks,
    /// Wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// Transport feature bits to accept when the device offers them
    /// ([`Features::RING_SUPPORTED`] by default; a caller whose queues are
    /// split removes `RING_PACKED`).
    pub transport_features: Features,
    /// How many times [`Controller::read_config`] re-reads a multi-field
    /// configuration whose generation changed underneath. Linux loops
    /// forever; a pure driver returns [`Error::ConfigUnstable`] instead.
    pub generation_retries: u32,
}

impl Config {
    /// Linux's defaults for a function with `id`, `PCI_SUBSYSTEM_ID`
    /// `subsystem_device` and `PCI_REVISION_ID` `revision`.
    /// `Err(Invalid::UnknownDevice)` for anything `virtio_pci` would not
    /// bind.
    pub fn for_pci(id: PciId, subsystem_device: u16, revision: u8) -> Result<Self, Error> {
        let identity = quirks::identify(id, subsystem_device).ok_or(Invalid::UnknownDevice(id))?;
        Ok(Self {
            pci_id: id,
            identity,
            revision,
            quirks: quirks::pci_quirks(id),
            timeouts: Timeouts::LINUX,
            transport_features: Features::RING_SUPPORTED,
            generation_retries: 16,
        })
    }
    /// [`for_pci`](Self::for_pci) with the ids read from configuration space.
    pub fn for_pci_config<C: PciConfig + ?Sized>(cfg: &C) -> Result<Self, Error> {
        let id = PciId::read_from(cfg);
        let sub = PciId::read_subsystem_from(cfg);
        Self::for_pci(id, sub.device, cfg.read8(PCI_REVISION_ID))
    }
    /// Linux's defaults for a virtio-mmio device whose identification
    /// registers read `info` (`virtio_mmio_probe()`: the magic, the version
    /// in `1..=3`, a non-zero device id). The quirk row is the one the
    /// equivalent modern PCI id has; `revision` records the `Version`.
    pub fn for_mmio(info: &crate::mmio::MmioInfo) -> Result<Self, Error> {
        info.check()?;
        let device_type = DeviceType::from_id(info.device_id as u16);
        let pci_device = quirks::DEVICE_ID_MODERN_MIN.saturating_add(info.device_id as u16);
        let id = PciId::new(quirks::VENDOR_REDHAT_QUMRANET, pci_device);
        Ok(Self {
            pci_id: id,
            identity: VirtioIdentity {
                device_type,
                transitional: false,
            },
            revision: info.version as u8,
            quirks: quirks::pci_quirks(id),
            timeouts: Timeouts::LINUX,
            transport_features: Features::RING_SUPPORTED,
            generation_retries: 16,
        })
    }
    /// The virtio device type.
    #[must_use]
    pub const fn device_type(&self) -> DeviceType {
        self.identity.device_type
    }
    /// Would Linux use the legacy transport (`force_legacy` on a
    /// transitional device)? The caller still needs the legacy BAR.
    #[must_use]
    pub const fn prefer_legacy(&self) -> bool {
        self.identity.transitional && self.quirks.contains(Quirks::FORCE_LEGACY)
    }
    /// May the legacy transport be used at all (transitional id and ABI
    /// revision 0, `vp_legacy_probe()`)?
    #[must_use]
    pub const fn legacy_possible(&self) -> bool {
        self.identity.transitional && self.revision == quirks::LEGACY_ABI_VERSION
    }
}

/// Where the device is in its life (the status bits the driver has set,
/// as a state so the sequence is enforced).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; registers only read.
    New,
    /// Reset; `ACKNOWLEDGE` set.
    Reset,
    /// `DRIVER` set, features written, not yet confirmed.
    Driver,
    /// `FEATURES_OK` confirmed (or skipped on legacy); queues may be set up.
    FeaturesOk,
    /// `DRIVER_OK`: the data path runs.
    Live,
    /// `FAILED` set, or a wait timed out; reset to recover.
    Failed,
}

/// The virtio device: a transport and the lifecycle state.
///
/// See the [crate docs](crate) for ownership: one `Controller` per device,
/// driven by one task; the virtqueues are separate values.
pub struct Controller<X: Transport> {
    xport: X,
    cfg: Config,
    state: State,
    device_features: Features,
    features: Features,
    num_queues: Option<u16>,
}

impl<X: Transport> Controller<X> {
    /// Attach: read the device's features and queue count; change nothing.
    pub fn new(xport: X, cfg: Config) -> Result<Self, Error> {
        if xport.is_gone() {
            return Err(Error::ControllerGone);
        }
        let device_features = xport.device_features();
        let num_queues = xport.num_queues();
        Ok(Self {
            xport,
            cfg,
            state: State::New,
            device_features,
            features: Features::NONE,
            num_queues,
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Platform policy in effect.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// Wait bounds.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The transport.
    #[must_use]
    pub const fn transport(&self) -> &X {
        &self.xport
    }
    /// The primary register window.
    pub fn mmio(&self) -> &X::Mmio {
        self.xport.mmio()
    }
    /// Which register interface ([`Kind`]).
    pub fn kind(&self) -> Kind {
        self.xport.kind()
    }
    /// Lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// What the device offered (read at attach and again at `negotiate`).
    #[must_use]
    pub const fn device_features(&self) -> Features {
        self.device_features
    }
    /// What was negotiated (`vdev->features`); empty before `negotiate`.
    #[must_use]
    pub const fn features(&self) -> Features {
        self.features
    }
    /// `virtio_has_feature()`.
    #[must_use]
    pub const fn has_feature(&self, bit: u32) -> bool {
        self.features.has(bit)
    }
    /// `num_queues`, where the transport has it.
    #[must_use]
    pub const fn num_queues(&self) -> Option<u16> {
        self.num_queues
    }
    /// The device status right now.
    pub fn status(&self) -> DeviceStatus {
        self.xport.status()
    }
    /// Has the device set `DEVICE_NEEDS_RESET`?
    pub fn needs_reset(&self) -> bool {
        self.status().is_set(DeviceStatus::NEEDS_RESET)
    }

    fn expect(&self, s: State) -> Result<(), Error> {
        if self.state == s {
            Ok(())
        } else {
            Err(Invalid::Lifecycle { state: self.state }.into())
        }
    }

    /// `virtio_add_status()`.
    fn add_status(&self, bit: pure_hw::Field<u8>) {
        let s = self.xport.status();
        self.xport.set_status(s.with(bit, 1));
    }

    // ------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------

    /// `virtio_reset_device()`: write status 0, then (modern PCI, mmio
    /// version 3) wait for it to read 0 ("the driver MUST wait for a read
    /// of device_status to return 0 before reinitializing the device";
    /// legacy and mmio 1/2: one read back to flush). Then `ACKNOWLEDGE`,
    /// as `register_virtio_device()` does.
    pub async fn reset<H: Hal>(&mut self, hal: &H) -> Result<(), Error> {
        self.xport.set_status(DeviceStatus::RESET);
        if self.xport.kind().reset_reads_back() {
            let t = &self.cfg.timeouts;
            let xport = &self.xport;
            let r = wait_for(hal, t.reset, t.reset_poll, || {
                let s = xport.status();
                if s.0 == u8::MAX {
                    return Some(Err(Error::ControllerGone));
                }
                (s.0 == 0).then_some(Ok(()))
            })
            .await;
            match r {
                Ok(Ok(())) => {}
                Ok(Err(e)) => {
                    self.state = State::Failed;
                    return Err(e);
                }
                Err(t) => {
                    self.state = State::Failed;
                    log!(
                        hal,
                        Error,
                        "virtio: device_status did not clear after reset"
                    );
                    return Err(Error::timed_out(Wait::StatusClear, t));
                }
            }
        } else if self.xport.status().0 == u8::MAX {
            self.state = State::Failed;
            return Err(Error::ControllerGone);
        }
        self.features = Features::NONE;
        self.add_status(DeviceStatus::ACKNOWLEDGE);
        self.state = State::Reset;
        Ok(())
    }

    /// `virtio_dev_probe()` up to `finalize_features()`: set `DRIVER`,
    /// read the device's features, keep `wanted & offered` of the
    /// device-type bits and the accepted transport bits
    /// ([`features::negotiate`]), require `VERSION_1` on the modern
    /// transport (`vp_finalize_features()`), truncate to 32 bits on
    /// legacy, and write them. Returns what was written; follow with
    /// [`refine_features`](Self::refine_features) if the device type's
    /// `validate()` changes its mind, then [`features_ok`](Self::features_ok).
    pub fn negotiate(&mut self, wanted: Features) -> Result<Features, Error> {
        self.expect(State::Reset)?;
        // We have a driver!
        self.add_status(DeviceStatus::DRIVER);
        self.device_features = self.xport.device_features();
        let mut f = features::negotiate(self.device_features, wanted, self.cfg.transport_features);
        let kind = self.xport.kind();
        if kind.requires_version_1() && !f.contains(Features::VERSION_1) {
            self.fail();
            return Err(Unsupported::NoVersion1.into());
        }
        if kind.features_32bit() {
            f = Features(u64::from(f.low32()));
        }
        self.xport.set_driver_features(f);
        self.features = f;
        self.state = State::Driver;
        Ok(f)
    }

    /// The device-type `validate()` hook dropped some bits: write the new
    /// set (must be a subset of what `negotiate` returned).
    pub fn refine_features(&mut self, f: Features) -> Result<(), Error> {
        self.expect(State::Driver)?;
        if f.0 & !self.features.0 != 0 {
            return Err(Invalid::FeatureDependency {
                feature: (f.0 & !self.features.0).trailing_zeros(),
                needs: u32::MAX,
            }
            .into());
        }
        self.xport.set_driver_features(f);
        self.features = f;
        Ok(())
    }

    /// `virtio_features_ok()`: the platform policy check, then on a
    /// `VERSION_1` device set `FEATURES_OK` and read it back; the device
    /// clearing it means it refuses the set (`FAILED` is set,
    /// [`Error::FeaturesRejected`]). Legacy devices skip the handshake.
    pub fn features_ok(&mut self) -> Result<(), Error> {
        self.expect(State::Driver)?;
        if self.cfg.quirks.contains(Quirks::ACCESS_PLATFORM_REQUIRED) {
            if !self.features.contains(Features::VERSION_1) {
                self.fail();
                return Err(Unsupported::NoVersion1.into());
            }
            if !self.features.contains(Features::ACCESS_PLATFORM) {
                self.fail();
                return Err(Unsupported::NoAccessPlatform.into());
            }
        }
        if self.features.contains(Features::VERSION_1) {
            self.add_status(DeviceStatus::FEATURES_OK);
            let status = self.xport.status();
            if !status.is_set(DeviceStatus::FEATURES_OK) {
                self.fail();
                return Err(Error::FeaturesRejected { status });
            }
        }
        self.state = State::FeaturesOk;
        Ok(())
    }

    /// `virtio_add_status(FAILED)`: give up on the device.
    pub fn fail(&mut self) {
        self.add_status(DeviceStatus::FAILED);
        self.state = State::Failed;
    }

    /// The device's size for queue `index` (0: absent).
    pub fn queue_max_size(&self, index: u16) -> u16 {
        self.xport.queue_max_size(index)
    }

    /// `setup_vq()`/`vp_active_vq()`: program queue `index` with `size`
    /// descriptors at `addrs`. The queue must exist, have a non-zero size
    /// and not be enabled; `size` must be a power of two no larger than the
    /// device's (legacy: equal to it). Allowed after `features_ok` and,
    /// for a queue that went through [`reset_queue`](Self::reset_queue),
    /// while live.
    pub fn setup_queue(&mut self, index: u16, size: u16, addrs: &QueueAddrs) -> Result<(), Error> {
        if self.state != State::FeaturesOk && self.state != State::Live {
            return Err(Invalid::Lifecycle { state: self.state }.into());
        }
        if let Some(n) = self.num_queues
            && index >= n
        {
            return Err(Invalid::QueueIndex(index).into());
        }
        let max = self.xport.queue_max_size(index);
        if max == 0 || self.xport.queue_enabled(index) {
            return Err(Error::QueueUnavailable { index });
        }
        if !valid_queue_size(size) || size > max {
            return Err(Invalid::QueueSize(size).into());
        }
        self.xport.activate_queue(index, size, addrs)
    }

    /// `vp_modern_queue_vector()`: route queue `index`'s interrupt to
    /// `vector` (`None`: `VIRTIO_MSI_NO_VECTOR`) and check the device kept
    /// it.
    pub fn set_queue_vector(&mut self, index: u16, vector: Option<u16>) -> Result<(), Error> {
        let v = vector.unwrap_or(MSI_NO_VECTOR);
        let got = self.xport.set_queue_vector(index, v);
        if vector.is_some() && got == MSI_NO_VECTOR {
            return Err(Error::VectorRejected { index: Some(index) });
        }
        Ok(())
    }

    /// `vp_modern_config_vector()`: the configuration-change vector.
    pub fn set_config_vector(&mut self, vector: Option<u16>) -> Result<(), Error> {
        let v = vector.unwrap_or(MSI_NO_VECTOR);
        let got = self.xport.set_config_vector(v);
        if vector.is_some() && got == MSI_NO_VECTOR {
            return Err(Error::VectorRejected { index: None });
        }
        Ok(())
    }

    /// The notify register for queue `index`, with notification data if
    /// negotiated.
    pub fn notifier(&self, index: u16) -> Result<NotifyReg<X::Mmio>, Error> {
        self.xport
            .notifier(index, self.features.contains(Features::NOTIFICATION_DATA))
    }

    /// `vp_modern_set_queue_enable(.., true)`: "Select and activate all
    /// queues. Has to be done last: once we do this, there's no way to go
    /// back except reset." Legacy: nothing, the PFN write enabled it.
    pub fn enable_queue(&self, index: u16) {
        self.xport.enable_queue(index);
    }

    /// `del_vq()` on legacy: `queue_pfn = 0`. Modern: nothing.
    pub fn deactivate_queue(&self, index: u16) {
        self.xport.deactivate_queue(index);
    }

    /// `virtio_device_ready()`: `DRIVER_OK`. The data path may run.
    pub fn driver_ok(&mut self) -> Result<(), Error> {
        self.expect(State::FeaturesOk)?;
        self.add_status(DeviceStatus::DRIVER_OK);
        self.state = State::Live;
        Ok(())
    }

    /// Read (and clear) the ISR: `QUEUE` means some virtqueue has used
    /// buffers, `CONFIG` that the configuration changed (`vp_interrupt()`).
    /// With MSI-X the vectors say the same thing and the ISR is not used.
    pub fn isr(&self) -> Isr {
        self.xport.isr()
    }

    /// `config_generation`.
    pub fn config_generation(&self) -> u8 {
        self.xport.config_generation()
    }

    /// Read several configuration fields atomically with respect to
    /// changes (`virtio_cread()` / `virtio_cread_bytes()`: read the
    /// generation before and after, retry while it moved).
    pub fn read_config<R>(&self, mut f: impl FnMut(&X) -> R) -> Result<R, Error> {
        if !self.xport.kind().has_config_generation() {
            return Ok(f(&self.xport));
        }
        let mut tries = 0;
        loop {
            let g = self.xport.config_generation();
            let r = f(&self.xport);
            if self.xport.config_generation() == g {
                return Ok(r);
            }
            tries += 1;
            if tries >= self.cfg.generation_retries {
                return Err(Error::ConfigUnstable);
            }
        }
    }

    /// `vp_modern_disable_vq_and_reset()`: with `VIRTIO_F_RING_RESET`,
    /// reset one queue (write `queue_reset`, wait for it and for
    /// `queue_enable` to clear). The caller then resets its queue value,
    /// calls [`setup_queue`](Self::setup_queue) and
    /// [`enable_queue`](Self::enable_queue) again
    /// (`vp_modern_enable_vq_after_reset()`).
    pub async fn reset_queue<H: Hal>(&mut self, hal: &H, index: u16) -> Result<(), Error> {
        if !self.features.contains(Features::RING_RESET) {
            return Err(Unsupported::QueueReset.into());
        }
        self.xport.queue_reset_start(index)?;
        let t = &self.cfg.timeouts;
        let xport = &self.xport;
        wait_for(hal, t.queue_reset, t.queue_reset_poll, || {
            (!xport.queue_reset_pending(index)).then_some(())
        })
        .await
        .map_err(|t| Error::timed_out(Wait::QueueReset, t))?;
        wait_for(hal, t.queue_reset, t.queue_reset_poll, || {
            (!xport.queue_enabled(index)).then_some(())
        })
        .await
        .map_err(|t| Error::timed_out(Wait::QueueDisabled, t))?;
        Ok(())
    }
}
