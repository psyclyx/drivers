//! The control path: device status handshake, feature negotiation, queue
//! activation, MSI-X vectors, configuration access, reset (Linux
//! `virtio.c`: `virtio_dev_probe()`, `virtio_features_ok()`,
//! `virtio_reset_device()`, `virtio_device_ready()`,
//! `virtio_config_changed()`; `virtio_pci_modern.c`: `vp_reset()`,
//! `vp_active_vq()`, `vp_modern_find_vqs()`, `vp_modern_disable_vq_and_reset()`;
//! `virtio_pci_common.c`: `vp_request_msix_vectors()`, `vp_interrupt()`).
//!
//! Every `async fn` yields only through `Sleep::sleep` inside
//! [`hw::wait::until`]; every bound is in [`Timeouts`]. Every state change
//! goes through [`hw::lifecycle::enter`], so an observing caller sees it as
//! an `Event::Entered`.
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
//! | [`Controller::irq_handle`] → [`IrqHandle::take_irq`], [`Controller::on_irq`] | the `ioread8(isr)` of `vp_interrupt()`, `vp_config_changed()` |
//! | [`Controller::read_config`] | `virtio_cread()`'s generation loop |
//! | [`Controller::reset_queue`] | `vp_modern_disable_vq_and_reset()` |

use hw::lifecycle::enter;
use hw::time::{ms, s, us};
use hw::{Barrier, Bound, Diag, Fence, PciId, PciKey, Sleep, wait};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::features::{self, Features};
use crate::pci::{DeviceStatus, Irq, IrqHandle, Kind, MSI_NO_VECTOR, Transport};
use crate::quirks::{self, DeviceType, Quirks, VirtioIdentity};
use crate::ring::layout::valid_queue_size;
use crate::ring::{NotifyReg, QueueAddrs};

/// Every bounded wait in the control path.
///
/// Linux bounds none of these but the virtio-gpu one: `vp_reset()` and
/// `vp_modern_set_queue_reset()` loop with `msleep(1)` until the device
/// answers, and `virtnet_send_command_reply()` spins. A pure driver must
/// return, so the limits here are this crate's; the poll intervals are
/// Linux's where it has one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `device_status` to read zero after writing it (`vp_reset()`:
    /// unbounded `msleep(1)` loop; bounded here at one second, which is
    /// also what NVMe's shortest `CAP.TO` allows a reset).
    pub reset: Bound,
    /// `queue_reset` then `queue_enable` to read zero
    /// (`vp_modern_set_queue_reset()`: unbounded `msleep(1)` loops).
    pub queue_reset: Bound,
    /// A control-virtqueue command's used entry
    /// (`virtnet_send_command_reply()`: unbounded `cpu_relax()` spin; the
    /// poll interval is not Linux's).
    pub ctrl_cmd: Bound,
    /// A request issued through a synchronous helper (blk-mq's default
    /// request timeout, `BLK_DEFAULT_SG_TIMEOUT` = 30 s, which is what
    /// virtio-blk requests get; Linux is interrupt driven, so the poll
    /// interval is not Linux's).
    pub request: Bound,
    /// A virtio-gpu control command's response (`virtio_gpu_init()`:
    /// `wait_event_timeout(vgdev->resp_wq, !display_info_pending, 5 * HZ)`,
    /// the one virtio wait Linux does bound; it waits on a queue, so the
    /// poll interval is not Linux's).
    pub gpu_response: Bound,
}

impl Timeouts {
    /// The values above.
    pub const LINUX: Self = Self {
        reset: Bound::new(s(1), ms(1)),
        queue_reset: Bound::new(s(1), ms(1)),
        ctrl_cmd: Bound::new(s(1), us(10)),
        request: Bound::new(s(30), us(50)),
        gpu_response: Bound::new(s(5), us(50)),
    };
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity. For a virtio-mmio device
    /// ([`for_mmio`](Self::for_mmio)) this is the modern PCI id the same
    /// device type would have (`0x1af4:0x1040 + id`), so `quirks_for`
    /// keys the same row.
    pub pci_id: PciId,
    /// The virtio identity derived from it (`quirks::identify`).
    pub identity: VirtioIdentity,
    /// `PCI_REVISION_ID`; a legacy device must have 0
    /// (`VIRTIO_PCI_ABI_VERSION`). For virtio-mmio, the `Version` register.
    pub revision: u8,
    /// Platform policy, resolved once ([`quirks::quirks_for`]).
    pub quirks: Quirks,
    /// Wait bounds (tests shorten them).
    pub timeouts: Timeouts,
    /// Transport feature bits to accept when the device offers them
    /// ([`Features::RING_SUPPORTED`] by default; a caller whose queues are
    /// split removes `RING_PACKED`).
    pub transport_features: Features,
    /// How many times [`Controller::read_config`] re-reads a multi-field
    /// configuration whose generation changed underneath. Linux loops
    /// forever; a pure driver returns [`Fault::ConfigUnstable`] instead.
    pub generation_retries: u32,
}

impl Config {
    /// [`Config::generation_retries`] by default.
    pub const GENERATION_RETRIES: u32 = 16;

    /// Linux's defaults for the PCI function `key` (vendor/device id,
    /// `PCI_SUBSYSTEM_ID` for a transitional device's type,
    /// `PCI_REVISION_ID`): `None` for anything `virtio_pci` would not bind.
    /// A caller with the function's configuration space writes
    /// `Config::for_pci(PciKey::read_from(&cfg))`.
    #[must_use]
    pub const fn for_pci(key: PciKey) -> Option<Self> {
        let Some(identity) = quirks::identify(key.id, key.subsystem.device) else {
            return None;
        };
        Some(Self {
            pci_id: key.id,
            identity,
            revision: key.revision,
            quirks: quirks::quirks_for(key),
            timeouts: Timeouts::LINUX,
            transport_features: Features::RING_SUPPORTED,
            generation_retries: Self::GENERATION_RETRIES,
        })
    }
    /// Linux's defaults for a virtio-mmio device whose identification
    /// registers read `info` (`virtio_mmio_probe()`: the magic, the version
    /// in `1..=3`, a non-zero device id). The quirk row is the one the
    /// equivalent modern PCI id has; `revision` records the `Version`.
    pub fn for_mmio(info: &crate::mmio::MmioInfo) -> Result<Self> {
        info.check()?;
        let device_type = DeviceType::from_id(info.device_id as u16);
        let pci_device = quirks::DEVICE_ID_MODERN_MIN.saturating_add(info.device_id as u16);
        let id = PciId::new(hw::pci::vendor::REDHAT_QUMRANET, pci_device);
        Ok(Self {
            pci_id: id,
            identity: VirtioIdentity {
                device_type,
                transitional: false,
            },
            revision: info.version as u8,
            quirks: quirks::quirks_for(PciKey::new(id)),
            timeouts: Timeouts::LINUX,
            transport_features: Features::RING_SUPPORTED,
            generation_retries: Self::GENERATION_RETRIES,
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
    /// `FAILED` set, a wait timed out, or the device needs a reset; reset
    /// to recover.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Reset => Reset,
        Driver => Configured,
        FeaturesOk => Configured,
        Live => Running,
        Failed => Failed,
    }
}

/// The virtio device: a transport and the lifecycle state.
///
/// See the [crate docs](crate) for ownership: one `Controller` per device,
/// driven by one task; the virtqueues are separate values, and the
/// interrupt path is an [`IrqHandle`].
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
    pub fn new(xport: X, cfg: Config) -> Result<Self> {
        if xport.is_gone() {
            return Err(Error::Gone);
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

    /// Give the transport back (its windows hold no driver state).
    pub fn into_transport(self) -> X {
        self.xport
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

    fn expect(&self, s: State) -> Result<()> {
        if self.state == s {
            Ok(())
        } else {
            Err(Invalid::Lifecycle { state: self.state }.into())
        }
    }

    /// `virtio_add_status()`. A status that reads all ones (bits 4 and 5
    /// are reserved, so no device reports it) means the device has left
    /// the bus: nothing is written and the result is `Gone`.
    fn add_status(&self, bit: hw::Field<u8>) -> Result<()> {
        let s = self.xport.status();
        if s.0 == u8::MAX {
            return Err(Error::Gone);
        }
        self.xport.set_status(s.with(bit, 1));
        Ok(())
    }

    /// `e`, unless the device has left the bus, which explains it better
    /// (a register that read all ones made a value look wrong, or a
    /// doorbell went nowhere). The control path applies it itself; the
    /// owner of a queue whose request timed out (`Wait::Request`, the
    /// data path has no register to read) asks here before recovering.
    #[must_use]
    pub fn gone_or(&self, e: Error) -> Error {
        if self.xport.is_gone() { Error::Gone } else { e }
    }

    // ------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------

    /// `virtio_reset_device()`: write status 0, then (modern PCI, mmio
    /// version 3) wait for it to read 0 ("the driver MUST wait for a read
    /// of device_status to return 0 before reinitializing the device";
    /// legacy and mmio 1/2: one read back to flush). Then `ACKNOWLEDGE`,
    /// as `register_virtio_device()` does. Any failure leaves the
    /// controller [`State::Failed`].
    pub async fn reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if let Err(e) = self.reset_inner(hal).await {
            enter(hal, &mut self.state, State::Failed);
            return Err(e);
        }
        self.features = Features::NONE;
        if let Err(e) = self.add_status(DeviceStatus::ACKNOWLEDGE) {
            enter(hal, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(hal, &mut self.state, State::Reset);
        Ok(())
    }

    async fn reset_inner<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.xport.set_status(DeviceStatus::RESET);
        let xport = &self.xport;
        let gone = || xport.status().0 == u8::MAX;
        if !self.xport.kind().reset_reads_back() {
            return if gone() { Err(Error::Gone) } else { Ok(()) };
        }
        wait::until(hal, Wait::StatusClear, self.cfg.timeouts.reset, || {
            let s = xport.status().0;
            match s {
                u8::MAX => Some(Err(Error::Gone)),
                0 => Some(Ok(())),
                _ => None,
            }
        })
        .await?
    }

    /// `virtio_dev_probe()` up to `finalize_features()`: set `DRIVER`,
    /// read the device's features, keep `wanted & offered` of the
    /// device-type bits and the accepted transport bits
    /// ([`features::negotiate`]), require `VERSION_1` on the modern
    /// transport (`vp_finalize_features()`), truncate to 32 bits on
    /// legacy, and write them. Returns what was written; follow with
    /// [`refine_features`](Self::refine_features) if the device type's
    /// `validate()` changes its mind, then [`features_ok`](Self::features_ok).
    pub fn negotiate<H: Diag + ?Sized>(&mut self, hal: &H, wanted: Features) -> Result<Features> {
        self.expect(State::Reset)?;
        // We have a driver!
        self.add_status(DeviceStatus::DRIVER)?;
        self.device_features = self.xport.device_features();
        // No device offers every low feature bit (several are reserved);
        // all ones is a register block that has gone away.
        if self.device_features.low32() == u32::MAX && self.xport.is_gone() {
            return Err(Error::Gone);
        }
        let mut f = features::negotiate(self.device_features, wanted, self.cfg.transport_features);
        let kind = self.xport.kind();
        if kind.requires_version_1() && !f.contains(Features::VERSION_1) {
            self.fail(hal);
            return Err(Unsupported::NoVersion1.into());
        }
        if kind.features_32bit() {
            f = Features(u64::from(f.low32()));
        }
        self.xport.set_driver_features(f);
        self.features = f;
        enter(hal, &mut self.state, State::Driver);
        Ok(f)
    }

    /// The device-type `validate()` hook dropped some bits: write the new
    /// set (must be a subset of what `negotiate` returned).
    pub fn refine_features(&mut self, f: Features) -> Result<()> {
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
    /// [`Fault::FeaturesRejected`]). Legacy devices skip the handshake.
    pub fn features_ok<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.expect(State::Driver)?;
        if let Err(e) = self.check_platform() {
            self.fail(hal);
            return Err(e.into());
        }
        if self.features.contains(Features::VERSION_1) {
            self.add_status(DeviceStatus::FEATURES_OK)?;
            let status = self.xport.status();
            if status.0 == u8::MAX {
                return Err(Error::Gone);
            }
            if !status.is_set(DeviceStatus::FEATURES_OK) {
                self.fail(hal);
                return Err(Fault::FeaturesRejected { status }.into());
            }
        }
        enter(hal, &mut self.state, State::FeaturesOk);
        Ok(())
    }

    /// `virtio_features_ok()` under `virtio_check_mem_acc_cb()`: a platform
    /// that restricts device memory access needs `VERSION_1` and
    /// `ACCESS_PLATFORM`.
    const fn check_platform(&self) -> Result<(), Unsupported> {
        if !self.cfg.quirks.contains(Quirks::ACCESS_PLATFORM_REQUIRED) {
            return Ok(());
        }
        if !self.features.contains(Features::VERSION_1) {
            return Err(Unsupported::NoVersion1);
        }
        if !self.features.contains(Features::ACCESS_PLATFORM) {
            return Err(Unsupported::NoAccessPlatform);
        }
        Ok(())
    }

    /// `virtio_add_status(FAILED)`: give up on the device.
    pub fn fail<H: Diag + ?Sized>(&mut self, hal: &H) {
        // A device that is gone cannot be told.
        let _ = self.add_status(DeviceStatus::FAILED);
        enter(hal, &mut self.state, State::Failed);
    }

    /// The device's size for queue `index` (0: absent). `Gone` when it
    /// reads all ones (never a valid size: sizes are at most 32768) and
    /// the device has left the bus.
    pub fn queue_max_size(&self, index: u16) -> Result<u16> {
        match self.xport.queue_max_size(index) {
            u16::MAX if self.xport.is_gone() => Err(Error::Gone),
            n => Ok(n),
        }
    }

    /// `setup_vq()`/`vp_active_vq()`: program queue `index` with `size`
    /// descriptors at `addrs`. The queue must exist, have a non-zero size
    /// and not be enabled; `size` must be a power of two no larger than the
    /// device's (legacy: equal to it). Allowed after `features_ok` and,
    /// for a queue that went through [`reset_queue`](Self::reset_queue),
    /// while live. A refusal that comes from what the registers read
    /// (`max`, `enabled`, a legacy read-back) is `Gone` when the device
    /// has left the bus.
    ///
    /// Issues [`Fence::DmaWrite`] before its first register access: the
    /// queue's zeroed (or reset) ring memory is published by this call
    /// (on legacy and virtio-mmio 1 the `QueuePFN` write enables the
    /// queue). Linux gets the barrier from `iowrite*()`.
    // linux: vp_active_vq(), vp_modern_set_queue_address()
    pub fn setup_queue<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        index: u16,
        size: u16,
        addrs: &QueueAddrs,
    ) -> Result<()> {
        if self.state != State::FeaturesOk && self.state != State::Live {
            return Err(Invalid::Lifecycle { state: self.state }.into());
        }
        if let Some(n) = self.num_queues
            && index >= n
        {
            return Err(Invalid::QueueIndex(index).into());
        }
        b.fence(Fence::DmaWrite);
        let max = self.xport.queue_max_size(index);
        let r = if max == 0 || self.xport.queue_enabled(index) {
            Err(Invalid::QueueUnavailable { index }.into())
        } else if !valid_queue_size(size) || size > max {
            Err(Invalid::QueueSize(size).into())
        } else {
            self.xport.activate_queue(index, size, addrs)
        };
        r.map_err(|e| self.gone_or(e))
    }

    /// `vp_modern_queue_vector()`: route queue `index`'s interrupt to
    /// `vector` (`None`: `VIRTIO_MSI_NO_VECTOR`) and check the device kept
    /// it.
    pub fn set_queue_vector(&mut self, index: u16, vector: Option<u16>) -> Result<()> {
        let v = vector.unwrap_or(MSI_NO_VECTOR);
        let got = self.xport.set_queue_vector(index, v);
        if vector.is_some() && got == MSI_NO_VECTOR {
            return Err(Fault::VectorRejected { index: Some(index) }.into());
        }
        Ok(())
    }

    /// `vp_modern_config_vector()`: the configuration-change vector.
    pub fn set_config_vector(&mut self, vector: Option<u16>) -> Result<()> {
        let v = vector.unwrap_or(MSI_NO_VECTOR);
        let got = self.xport.set_config_vector(v);
        if vector.is_some() && got == MSI_NO_VECTOR {
            return Err(Fault::VectorRejected { index: None }.into());
        }
        Ok(())
    }

    /// The notify register for queue `index`, with notification data if
    /// negotiated.
    pub fn notifier(&self, index: u16) -> Result<NotifyReg<X::Mmio>> {
        self.xport
            .notifier(index, self.features.contains(Features::NOTIFICATION_DATA))
            .map_err(|e| self.gone_or(e))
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
    pub fn driver_ok<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.expect(State::FeaturesOk)?;
        self.add_status(DeviceStatus::DRIVER_OK)?;
        enter(hal, &mut self.state, State::Live);
        Ok(())
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// The interrupt-side handle: the ISR (or virtio-mmio
    /// `InterruptStatus`) register, for the caller's INTx handler. With
    /// MSI-X the vectors say the same thing and the ISR is not used.
    pub fn irq_handle(&self) -> IrqHandle<X::Mmio> {
        self.xport.irq_handle()
    }

    /// Apply what [`IrqHandle::take_irq`] read (`vp_interrupt()`): a
    /// configuration change on a device that set `DEVICE_NEEDS_RESET`
    /// fails the controller ([`Fault::NeedsReset`]; the caller resets and
    /// sets up again). Otherwise returns `irq` for the owner to hand on:
    /// [`Irq::queue`] to each virtqueue's `on_interrupt`,
    /// [`Irq::config`] to the device class's `config_changed`.
    pub fn on_irq<H: Diag + ?Sized>(&mut self, hal: &H, irq: Irq) -> Result<Irq> {
        if irq.config() && self.needs_reset() {
            enter(hal, &mut self.state, State::Failed);
            return Err(Fault::NeedsReset.into());
        }
        Ok(irq)
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// `config_generation`.
    pub fn config_generation(&self) -> u8 {
        self.xport.config_generation()
    }

    /// Read several configuration fields atomically with respect to
    /// changes (`virtio_cread()` / `virtio_cread_bytes()`: read the
    /// generation before and after, retry while it moved, at most
    /// [`Config::generation_retries`] times).
    ///
    /// Unlike Linux, a device that left the bus while `f` read is `Gone`
    /// rather than all-ones field values: a generation that reads all ones
    /// is confirmed with [`Transport::is_gone`]; a transport without a
    /// generation (legacy, virtio-mmio 1) reads `device_status` after `f`.
    pub fn read_config<R>(&self, mut f: impl FnMut(&X) -> R) -> Result<R> {
        if !self.xport.kind().has_config_generation() {
            let r = f(&self.xport);
            return if self.xport.status().0 == u8::MAX {
                Err(Error::Gone)
            } else {
                Ok(r)
            };
        }
        for _ in 0..self.cfg.generation_retries.max(1) {
            let g = self.xport.config_generation();
            let r = f(&self.xport);
            let after = self.xport.config_generation();
            if after == u8::MAX && self.xport.is_gone() {
                return Err(Error::Gone);
            }
            if after == g {
                return Ok(r);
            }
        }
        Err(self.gone_or(Fault::ConfigUnstable.into()))
    }

    /// `vp_modern_disable_vq_and_reset()`: with `VIRTIO_F_RING_RESET`,
    /// reset one queue (write `queue_reset`, wait for it and for
    /// `queue_enable` to clear). The caller then resets its queue value,
    /// calls [`setup_queue`](Self::setup_queue) and
    /// [`enable_queue`](Self::enable_queue) again
    /// (`vp_modern_enable_vq_after_reset()`).
    pub async fn reset_queue<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        index: u16,
    ) -> Result<()> {
        if !self.features.contains(Features::RING_RESET) {
            return Err(Unsupported::QueueReset.into());
        }
        self.xport.queue_reset_start(index)?;
        let bound = self.cfg.timeouts.queue_reset;
        let xport = &self.xport;
        wait::until(hal, Wait::QueueReset, bound, || {
            (!xport.queue_reset_pending(index)).then_some(())
        })
        .await?;
        wait::until(hal, Wait::QueueDisabled, bound, || {
            (!xport.queue_enabled(index)).then_some(())
        })
        .await?;
        Ok(())
    }
}
