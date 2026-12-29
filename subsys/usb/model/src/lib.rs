//! # halos-usb-model
//!
//! A software USB bus for testing `halos-usb`: a host controller with
//! root ports implementing [`usb::HostController`], and the devices
//! that plug into it ([`VirtualDevice`]: hubs, HID boot keyboards and
//! mice, Bulk-Only disks).
//!
//! The model is an HCD-level model, not a register model: it sits where
//! `halos-usb` meets its host, so the core and class drivers are tested
//! without an xHCI underneath (the xHCI glue has its own tests against
//! `halos-xhci-model`). It still lives inside a [`sim::Sim`]: the
//! virtual clock drives port resets and the bus memory carries every data
//! stage, so DMA is exercised for real.
//!
//! Device behaviour is written from the specifications (USB 2.0 chapters
//! 9 and 11, HID 1.11, MSC BOT 1.0); the model decodes SETUPs and CBWs
//! with the driver's `wire` module but builds every descriptor and reply
//! itself.
//!
//! What it models: root ports with power, connect, reset (taking
//! `ModelConfig::reset_duration`), enable, over-current and the change
//! bits; slots bound to a topology (route strings through external hubs);
//! addresses; endpoints configured per device; host-side endpoint halt
//! after a stall until `reset_endpoint`; NAKing interrupt endpoints; a
//! completion queue. Faults: [`Fault`] via [`ModelHost::inject`],
//! per-device [`DeviceFaults`], and [`ModelHost::vanish`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
#![allow(
    clippy::match_same_arms,
    clippy::too_many_lines,
    clippy::cast_possible_truncation,
    clippy::missing_panics_doc,
    clippy::many_single_char_names,
    clippy::unused_async_trait_impl
)]

pub mod audio;
pub mod devices;
pub mod ncm;
pub mod sweep;
pub mod uas;

use hw::Hal;
use std::collections::VecDeque;
use std::time::Duration;

use hw::{Barrier, BusAddr, Instant, Segment};
use sim::Ctx;
use sim::{Bus, Device, Sim, Width};
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, IsochStart, Polled, PortOp,
    Topology, Transfer, TransferError,
};
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus};

pub use devices::{ClassFunction, Ctrl, DeviceFaults, Function, Pkt, PortState, VirtualDevice};

/// Streams the model host gives an endpoint at most (Linux UAS asks for
/// 256).
pub const MAX_STREAMS: u16 = 256;
/// The frame counter wraps here (`MFINDEX >> 3` on xHCI).
pub const FRAME_WRAP: u16 = 2048;
/// One frame (1 ms).
const FRAME_NS: u64 = 1_000_000;
/// The model host's one register: a doorbell, written (and ignored) on
/// every transfer handed over, for the trace. One 64-bit write: the low
/// 32 bits are the transfer's bus address, the high 32 bits its length
/// (see [`published`]).
pub const DOORBELL: usize = 0;

/// The bus range `[start, end)` a model-host doorbell in a trace handed
/// to the device: the rule to give `probe::audit::sync(..).publishing(..)`
/// so a read is checked against the last transfer that published *its*
/// bytes, not the last transfer on any buffer. `None` (publishes
/// anything) for a register write that is not a doorbell.
///
/// ```
/// use hw::regmap::Width;
/// use probe::{Dir, Io};
///
/// let io = Io { tag: "mmio", dir: Dir::Write, offset: usb_model::DOORBELL, width: Width::W64, value: (64 << 32) | 0x1000_0040 };
/// assert_eq!(usb_model::published(&io), Some((0x1000_0040, 0x1000_0080)));
/// ```
#[must_use]
pub fn published(io: &probe::Io) -> Option<(u64, u64)> {
    (io.offset == DOORBELL && io.width == hw::regmap::Width::W64).then(|| {
        let start = io.value & 0xffff_ffff;
        (start, start + (io.value >> 32))
    })
}

/// How the modelled bus is built.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// USB 2 root ports (ids `1..=usb2_ports`).
    pub usb2_ports: u8,
    /// USB 3 root ports (the ids after the USB 2 ones).
    pub usb3_ports: u8,
    /// Device slots the host has.
    pub max_slots: u8,
    /// How long a root-port reset takes.
    pub reset_duration: Duration,
    /// Transfers queued per endpoint before `submit` says `Busy`.
    pub queue_depth: usize,
    /// Completions the host holds before `poll` stops and reports
    /// `Polled::Backpressure` (the xHCI host keeps 64).
    pub completion_queue: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            usb2_ports: 4,
            usb3_ports: 2,
            max_slots: 16,
            reset_duration: Duration::from_millis(10),
            queue_depth: 8,
            completion_queue: 64,
        }
    }
}

/// Host-level faults.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Fault {
    /// The next `enable_device` fails (no slots).
    EnableFails,
    /// The next `address_device` fails with a transaction error.
    AddressFails,
    /// The next `disable_device` fails with hardware still active.
    DisableFails,
    /// Over-current on root port `n`.
    OverCurrent(u8),
}

/// One slot: a device the HCD knows.
#[derive(Debug, Clone)]
struct Slot {
    topology: Topology,
    endpoints: Vec<u8>,
    /// The configured endpoints' descriptors (stream limits, isoch intervals).
    infos: Vec<EndpointInfo>,
    /// Endpoints with streams: (address, streams allocated).
    streams: Vec<(u8, u16)>,
    /// Isochronous endpoints: when the last queued packet runs (ns).
    isoch_next: Vec<(u8, u64)>,
    host_halted: Vec<u8>,
    hub: Option<HubInfo>,
    ep0_max_packet: Option<u16>,
}

/// A queued transfer.
#[derive(Debug, Clone, Copy)]
struct Pending {
    dev: DeviceHandle,
    xfer: Transfer,
    /// Stream ID (0: none).
    stream: u16,
    /// Isochronous: runs at this virtual time (ns).
    isoch_due: Option<u64>,
}

/// The bus: root ports, the device tree, slots, queues.
#[derive(Debug)]
pub struct UsbModel {
    cfg: ModelConfig,
    /// Root ports, index = id - 1.
    pub root: Vec<PortState>,
    slots: Vec<Option<Slot>>,
    next_address: u8,
    pending: VecDeque<Pending>,
    completions: VecDeque<Completion>,
    port_changes: u64,
    faults: Vec<Fault>,
    gone: bool,
    /// Host operations so far (what [`ModelHost::vanish_after`] counts).
    ops: u64,
    vanish_after: Option<u64>,
    /// Every host operation, for assertions.
    pub log: Vec<String>,
    /// Zero-length packets sent for `URB_ZERO_PACKET` transfers.
    pub zero_packets: u32,
}

impl UsbModel {
    /// A bus with every port empty and unpowered.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let n = usize::from(cfg.usb2_ports + cfg.usb3_ports);
        Self {
            root: (0..n).map(|_| PortState::default()).collect(),
            slots: vec![None; usize::from(cfg.max_slots) + 1],
            next_address: 1,
            pending: VecDeque::new(),
            completions: VecDeque::new(),
            port_changes: 0,
            faults: Vec::new(),
            gone: false,
            ops: 0,
            vanish_after: None,
            log: Vec::new(),
            zero_packets: 0,
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// One host operation (anything that would touch the controller's
    /// registers): counted, and refused once the controller is gone.
    fn host_op(&mut self) -> Result<(), TransferError> {
        if self.vanish_after.is_some_and(|n| self.ops >= n) {
            self.gone = true;
        }
        self.ops += 1;
        if self.gone {
            Err(TransferError::ControllerGone)
        } else {
            Ok(())
        }
    }

    fn is_usb3(&self, port: u8) -> bool {
        port > self.cfg.usb2_ports
    }

    /// Plug `dev` into root port `port`.
    pub fn attach(&mut self, port: u8, dev: VirtualDevice) {
        let p = &mut self.root[usize::from(port) - 1];
        p.device = Some(Box::new(dev));
        p.change |= PortChange::CONNECTION;
        if self.cfg.usb2_ports < port && p.powered {
            // USB 3 ports train and enable on their own.
            p.enabled = true;
        }
        self.port_changes |= 1 << port;
    }

    /// Unplug root port `port`.
    pub fn detach(&mut self, port: u8) -> Option<VirtualDevice> {
        let p = &mut self.root[usize::from(port) - 1];
        p.change |= PortChange::CONNECTION;
        if p.enabled {
            p.change |= PortChange::ENABLE;
        }
        p.enabled = false;
        self.port_changes |= 1 << port;
        p.device.take().map(|b| *b)
    }

    /// The device on a root port.
    pub fn device_mut(&mut self, port: u8) -> Option<&mut VirtualDevice> {
        self.root
            .get_mut(usize::from(port) - 1)?
            .device
            .as_deref_mut()
    }

    /// The device behind a topology (root port + route string), if
    /// present.
    pub fn device_at(&mut self, t: &Topology) -> Option<&mut VirtualDevice> {
        let mut dev = self
            .root
            .get_mut(usize::from(t.root_port).checked_sub(1)?)?
            .device
            .as_deref_mut()?;
        for tier in 0..t.depth {
            let port = ((t.route_string >> (u32::from(tier) * 4)) & 0xf) as usize;
            let hub = dev.as_hub_mut()?;
            dev = hub
                .ports
                .get_mut(port.checked_sub(1)?)?
                .device
                .as_deref_mut()?;
        }
        Some(dev)
    }

    /// The device behind a slot.
    pub fn slot_device(&mut self, h: DeviceHandle) -> Option<&mut VirtualDevice> {
        let t = self.slots.get(usize::from(h.0))?.as_ref()?.topology;
        self.device_at(&t)
    }

    fn settle(&mut self, now_ns: u64) {
        for p in &mut self.root {
            devices::settle_port(p, now_ns);
        }
        for (i, p) in self.root.iter().enumerate() {
            if p.change != 0 {
                self.port_changes |= 1 << (i + 1);
            }
        }
    }
}

impl Device for UsbModel {
    fn mmio_read(&mut self, _cx: &mut Ctx, _offset: usize, _width: Width) -> u64 {
        0
    }
    fn mmio_write(&mut self, _cx: &mut Ctx, _offset: usize, _width: Width, _value: u64) {}
}

/// The host controller over the model: what a test hands to `halos-usb`.
#[derive(Clone)]
pub struct ModelHost {
    sim: Sim<UsbModel>,
}

impl ModelHost {
    /// A host over `sim`.
    #[must_use]
    pub fn new(sim: Sim<UsbModel>) -> Self {
        Self { sim }
    }

    /// A simulator around a fresh bus, and the host over it.
    #[must_use]
    pub fn world(cfg: ModelConfig) -> (Sim<UsbModel>, Self) {
        let sim = Sim::new(UsbModel::new(cfg), sim::DMA_BASE);
        (sim.clone(), Self::new(sim))
    }

    /// The model configuration.
    #[must_use]
    pub fn config(&self) -> ModelConfig {
        self.with(|m, _| m.cfg.clone())
    }

    /// Run `f` on the bus model and memory.
    pub fn with<R>(&self, f: impl FnOnce(&mut UsbModel, &mut Bus) -> R) -> R {
        self.sim.with_device(|m, cx| f(m, cx))
    }

    /// Queue a host fault.
    pub fn inject(&self, fault: Fault) {
        self.with(|m, _| {
            if let Fault::OverCurrent(p) = fault {
                let port = &mut m.root[usize::from(p) - 1];
                port.overcurrent = true;
                port.change |= PortChange::OVERCURRENT;
                m.port_changes |= 1 << p;
            } else {
                m.faults.push(fault);
            }
        });
    }

    /// The controller leaves the bus: every port read fails and every
    /// transfer reports `ControllerGone`.
    pub fn vanish(&self) {
        self.with(|m, _| m.gone = true);
    }

    /// The controller leaves the bus after `ops` more host operations
    /// (every [`HostController`] method that would touch its registers:
    /// port reads and writes, commands, control transfers, submits, polls):
    /// the model host's `probe::fault::GoneAfter`, for sweeping a class
    /// driver over every point of removal.
    pub fn vanish_after(&self, ops: u64) {
        self.with(|m, _| m.vanish_after = Some(m.ops + ops));
    }

    /// Host operations made so far (see [`ModelHost::vanish_after`]).
    #[must_use]
    pub fn ops(&self) -> u64 {
        self.with(|m, _| m.ops)
    }

    fn now_ns(&self) -> u64 {
        let t: Instant = self.sim.now();
        t.as_nanos()
    }

    fn take_fault(&self, f: &Fault) -> bool {
        self.with(|m, _| {
            if let Some(i) = m.faults.iter().position(|x| x == f) {
                m.faults.remove(i);
                true
            } else {
                false
            }
        })
    }

    /// What an HCD does when it hands a transfer to its controller: a
    /// [`Fence::DmaWrite`](hw::Fence::DmaWrite) through the caller's `hal`
    /// (xHCI `Doorbells::ring`), then a doorbell register write. Neither
    /// changes the model; they put the ordering in the `sim` trace (the
    /// doorbell's value is the transfer's range, see [`published`]) so
    /// `probe::audit::sync` checks that a class driver synced every byte
    /// it handed over, and reads after a transfer since it.
    fn doorbell<B: Barrier + ?Sized>(&self, hal: &B, data: Segment) {
        hal.fence(hw::Fence::DmaWrite);
        let addr = u32::try_from(data.addr.0).expect("model DMA below 4 GiB");
        let value = (u64::from(data.len) << 32) | u64::from(addr);
        hw::Mmio::write64(&self.sim.mmio(), DOORBELL, value);
    }

    fn gone(&self) -> bool {
        self.with(|m, _| m.gone)
    }
}

fn root_status(m: &UsbModel, port: u8) -> (PortStatus, PortChange) {
    let p = &m.root[usize::from(port) - 1];
    let usb3 = m.is_usb3(port);
    let mut s = 0u16;
    if p.device.is_some() {
        s |= PortStatus::CONNECTION;
    }
    if p.enabled {
        s |= PortStatus::ENABLE;
    }
    if p.overcurrent {
        s |= PortStatus::OVERCURRENT;
    }
    if p.reset_until.is_some() {
        s |= PortStatus::RESET;
    }
    if usb3 {
        if p.powered {
            s |= PortStatus::SS_POWER;
        }
        // Link state: U0 when enabled, RxDetect otherwise (USB 3.2 10.16.2.6.1).
        if !p.enabled {
            s |= 0x0005 << 5;
        }
    } else {
        if p.powered {
            s |= PortStatus::POWER;
        }
        match p.device.as_ref().map(|d| d.speed) {
            Some(Speed::Low) => s |= PortStatus::LOW_SPEED,
            Some(Speed::High) => s |= PortStatus::HIGH_SPEED,
            _ => {}
        }
    }
    (PortStatus(s), PortChange(p.change))
}

impl HostController for ModelHost {
    fn root_ports(&self) -> u8 {
        self.with(|m, _| m.cfg.usb2_ports + m.cfg.usb3_ports)
    }

    fn root_port_is_usb3(&self, port: u8) -> bool {
        self.with(|m, _| m.is_usb3(port))
    }

    fn root_port_status(&self, port: u8) -> Option<(PortStatus, PortChange)> {
        self.with(|m, _| m.host_op()).ok()?;
        let now = self.now_ns();
        self.with(|m, _| {
            if m.gone {
                return None;
            }
            m.settle(now);
            Some(root_status(m, port))
        })
    }

    fn root_port_op(&mut self, port: u8, op: PortOp) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        let now = self.now_ns();
        self.with(|m, _| {
            if m.gone {
                return Err(TransferError::ControllerGone);
            }
            m.log.push(format!("root {port} {op:?}"));
            let reset_ns = m.cfg.reset_duration.as_nanos() as u64;
            let usb3 = m.is_usb3(port);
            let p = m
                .root
                .get_mut(usize::from(port).wrapping_sub(1))
                .ok_or(TransferError::Host(0))?;
            match op {
                PortOp::Set(8) => {
                    p.powered = true;
                    if usb3 && p.device.is_some() {
                        p.enabled = true;
                    }
                }
                PortOp::Set(4 | 28) => {
                    if p.device.is_some() && p.powered {
                        p.reset_until = Some(now + reset_ns);
                        p.enabled = false;
                    }
                }
                PortOp::Clear(1) => p.enabled = false,
                PortOp::Clear(8) => {
                    p.powered = false;
                    p.enabled = false;
                }
                PortOp::Clear(sel @ 16..=26) => {
                    p.change &= !(1 << (sel - 16));
                    if sel == 19 {
                        p.overcurrent = false;
                    }
                }
                _ => {}
            }
            Ok(())
        })
    }

    async fn enable_device<H: Hal>(
        &mut self,
        _hal: &H,
        topology: Topology,
        speed: Speed,
        _timeout: Duration,
    ) -> Result<DeviceHandle, TransferError> {
        self.with(|m, _| m.host_op())?;
        if self.gone() {
            return Err(TransferError::ControllerGone);
        }
        if self.take_fault(&Fault::EnableFails) {
            return Err(TransferError::Host(9));
        }
        self.with(|m, _| {
            m.log.push(format!("enable {topology:?} {speed:?}"));
            if m.device_at(&topology).is_none() {
                return Err(TransferError::Disconnected);
            }
            let i = (1..m.slots.len())
                .find(|&i| m.slots[i].is_none())
                .ok_or(TransferError::Host(9))?;
            m.slots[i] = Some(Slot {
                topology,
                endpoints: Vec::new(),
                infos: Vec::new(),
                streams: Vec::new(),
                isoch_next: Vec::new(),
                host_halted: Vec::new(),
                hub: None,
                ep0_max_packet: None,
            });
            Ok(DeviceHandle(i as u8))
        })
    }

    async fn address_device_bsr<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            m.log.push(format!("address-bsr {}", dev.0));
            m.slot_device(dev)
                .map(|_| ())
                .ok_or(TransferError::Disconnected)
        })
    }

    async fn address_device<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        _timeout: Duration,
    ) -> Result<u8, TransferError> {
        self.with(|m, _| m.host_op())?;
        if self.take_fault(&Fault::AddressFails) {
            return Err(TransferError::TransactionError);
        }
        self.with(|m, _| {
            let a = m.next_address;
            m.next_address = if a >= 127 { 1 } else { a + 1 };
            let d = m.slot_device(dev).ok_or(TransferError::Disconnected)?;
            d.address = a;
            m.log.push(format!("address {} -> {a}", dev.0));
            Ok(a)
        })
    }

    async fn set_ep0_max_packet<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        max_packet: u16,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            let s = m.slots[usize::from(dev.0)]
                .as_mut()
                .ok_or(TransferError::Host(0))?;
            m.log.push(format!("ep0-max-packet {} {max_packet}", dev.0));
            s.ep0_max_packet = Some(max_packet);
            Ok(())
        })
    }

    async fn control<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        setup: SetupPacket,
        data: Option<Segment>,
        _timeout: Duration,
    ) -> Result<u32, TransferError> {
        self.with(|m, _| m.host_op())?;
        if !usb::host::control_fits(setup, data) {
            return Err(TransferError::Unsupported);
        }
        self.doorbell(hal, data.unwrap_or(Segment::new(BusAddr(0), 0)));
        let now = self.now_ns();
        self.with(|m, bus| {
            if m.gone {
                return Err(TransferError::ControllerGone);
            }
            let d = m.slot_device(dev).ok_or(TransferError::Disconnected)?;
            let mut out = Vec::new();
            if let Some(seg) = data
                && !setup.is_in()
            {
                out.resize(seg.len.min(u32::from(setup.length)) as usize, 0);
                bus.read(seg.addr, &mut out);
            }
            match d.control(setup, &out, now) {
                Ctrl::Stall => Err(TransferError::Stall),
                Ctrl::Ok(reply) => {
                    if setup.is_in() {
                        let seg = data.unwrap_or(Segment::new(BusAddr(0), 0));
                        let n = reply
                            .len()
                            .min(usize::from(setup.length))
                            .min(seg.len as usize);
                        bus.write(seg.addr, &reply[..n]);
                        Ok(n as u32)
                    } else {
                        Ok(out.len() as u32)
                    }
                }
            }
        })
    }

    async fn configure_endpoints<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        endpoints: &[EndpointInfo],
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            let s = m
                .slots
                .get_mut(usize::from(dev.0))
                .and_then(Option::as_mut)
                .ok_or(TransferError::Host(0))?;
            s.endpoints = endpoints.iter().map(|e| e.desc.address).collect();
            s.infos = endpoints.to_vec();
            s.streams.clear();
            s.isoch_next.clear();
            s.host_halted.clear();
            m.log
                .push(format!("configure {} {:x?}", dev.0, s.endpoints));
            Ok(())
        })
    }

    async fn update_hub_device<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        info: HubInfo,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            let s = m.slots[usize::from(dev.0)]
                .as_mut()
                .ok_or(TransferError::Host(0))?;
            m.log.push(format!("update-hub {}", dev.0));
            s.hub = Some(info);
            Ok(())
        })
    }

    async fn reset_device<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            let s = m.slots[usize::from(dev.0)]
                .as_mut()
                .ok_or(TransferError::Host(0))?;
            m.log.push(format!("reset-device {}", dev.0));
            s.endpoints.clear();
            s.infos.clear();
            s.streams.clear();
            s.isoch_next.clear();
            s.host_halted.clear();
            Ok(())
        })
    }

    async fn disable_device<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        if self.take_fault(&Fault::DisableFails) {
            return Err(TransferError::Busy);
        }
        self.with(|m, _| {
            m.log.push(format!("disable {}", dev.0));
            m.pending.retain(|p| p.dev != dev);
            m.completions.retain(|c| c.device != dev);
            match m.slots.get_mut(usize::from(dev.0)) {
                Some(s @ Some(_)) => {
                    *s = None;
                    Ok(())
                }
                _ => Err(TransferError::Host(11)),
            }
        })
    }

    async fn reset_endpoint<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            let s = m.slots[usize::from(dev.0)]
                .as_mut()
                .ok_or(TransferError::Host(0))?;
            m.log
                .push(format!("reset-endpoint {} {endpoint:#04x}", dev.0));
            s.host_halted.retain(|&e| e != endpoint);
            Ok(())
        })
    }

    fn submit<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.doorbell(hal, xfer.data);
        self.with(|m, _| m.enqueue(dev, xfer, 0, None))
    }

    fn poll<B: Barrier>(&mut self, _hal: &B) -> Polled {
        // Counted; once gone, every queued transfer completes ControllerGone.
        let _ = self.with(|m, _| m.host_op());
        let now = self.now_ns();
        self.with(|m, bus| {
            m.settle(now);
            let mut progressed = false;
            let mut full = false;
            let mut keep = VecDeque::new();
            // Only the head of each (endpoint, stream) queue runs: a ring
            // executes in order, and each stream is a ring of its own.
            let mut blocked: Vec<(DeviceHandle, u8, u16)> = Vec::new();
            while let Some(p) = m.pending.pop_front() {
                if m.completions.len() >= m.cfg.completion_queue {
                    // Lossless: what does not fit waits on the "ring".
                    full = true;
                    keep.push_back(p);
                    keep.extend(m.pending.drain(..));
                    break;
                }
                let (dev, x) = (p.dev, p.xfer);
                let key = (dev, x.endpoint, p.stream);
                let halted = m.slots[usize::from(dev.0)]
                    .as_ref()
                    .is_none_or(|s| s.host_halted.contains(&x.endpoint));
                let not_yet = p.isoch_due.is_some_and(|t| t > now);
                if blocked.contains(&key) || halted || not_yet {
                    blocked.push(key);
                    keep.push_back(p);
                    continue;
                }
                let status = if m.gone {
                    Some((Err(TransferError::ControllerGone), 0))
                } else if let Some(d) = m.slot_device(dev) {
                    let is_in = x.endpoint & 0x80 != 0;
                    let mut out = Vec::new();
                    if !is_in {
                        out.resize(x.data.len as usize, 0);
                        bus.read(x.data.addr, &mut out);
                    }
                    let isoch = p.isoch_due.is_some();
                    match d.transfer_stream(x.endpoint, p.stream, &out, x.data.len as usize, now) {
                        // An isochronous interval with nothing to say is a
                        // zero-length packet, not a retry.
                        Pkt::Nak if isoch => Some((Ok(()), 0)),
                        Pkt::Nak => None,
                        Pkt::Data(v) if is_in && v.len() > x.data.len as usize => {
                            Some((Err(TransferError::Babble), 0))
                        }
                        Pkt::Data(v) if is_in => {
                            bus.write(x.data.addr, &v);
                            Some((Ok(()), v.len() as u32))
                        }
                        Pkt::Data(_) => {
                            // URB_ZERO_PACKET: the zero-length packet after a
                            // transfer of whole packets, which the function sees.
                            let maxp = m.slots[usize::from(dev.0)].as_ref().and_then(|s| {
                                s.infos
                                    .iter()
                                    .find(|i| i.desc.address == x.endpoint)
                                    .map(|i| i.desc.max_packet_size & 0x7ff)
                            });
                            if maxp.is_some_and(|mp| x.needs_zero_packet(mp)) {
                                m.zero_packets += 1;
                                if let Some(d) = m.slot_device(dev) {
                                    let _ = d.transfer_stream(x.endpoint, p.stream, &[], 0, now);
                                }
                            }
                            Some((Ok(()), x.data.len))
                        }
                        Pkt::Stall => Some((Err(TransferError::Stall), 0)),
                        Pkt::Babble => Some((Err(TransferError::Babble), 0)),
                        Pkt::TransactionError => Some((Err(TransferError::TransactionError), 0)),
                    }
                } else {
                    Some((Err(TransferError::Disconnected), 0))
                };
                match status {
                    None => {
                        blocked.push(key);
                        keep.push_back(p);
                    }
                    Some((status, transferred)) => {
                        progressed = true;
                        if status.is_err()
                            && p.isoch_due.is_none()
                            && let Some(s) = m.slots[usize::from(dev.0)].as_mut()
                        {
                            // A stalled or failed endpoint halts on the host
                            // (xHCI 4.10.2); isochronous errors do not (4.10.2.3).
                            s.host_halted.push(x.endpoint);
                            blocked.push(key);
                        }
                        m.completions.push_back(Completion {
                            device: dev,
                            endpoint: x.endpoint,
                            token: x.token,
                            transferred,
                            status,
                        });
                    }
                }
            }
            m.pending = keep;
            if full {
                Polled::Backpressure
            } else if progressed {
                Polled::Progress
            } else {
                Polled::Idle
            }
        })
    }

    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion> {
        self.with(|m, _| {
            let i = m
                .completions
                .iter()
                .position(|c| c.device == dev && c.endpoint == endpoint)?;
            m.completions.remove(i)
        })
    }

    fn take_any_completion(&mut self) -> Option<Completion> {
        self.with(|m, _| m.completions.pop_front())
    }

    async fn cancel<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            m.log.push(format!("cancel {} {endpoint:#04x}", dev.0));
            m.pending
                .retain(|p| !(p.dev == dev && p.xfer.endpoint == endpoint));
            if let Some(s) = m.slots.get_mut(usize::from(dev.0)).and_then(Option::as_mut) {
                s.isoch_next.retain(|(e, _)| *e != endpoint);
            }
            Ok(())
        })
    }

    async fn cancel_transfer<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        token: u32,
        _timeout: Duration,
    ) -> Result<bool, TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            m.log
                .push(format!("cancel-transfer {} {endpoint:#04x} {token}", dev.0));
            let before = m.pending.len();
            m.pending.retain(|p| {
                !(p.dev == dev && p.xfer.endpoint == endpoint && p.xfer.token == token)
            });
            Ok(m.pending.len() != before)
        })
    }

    async fn alloc_streams<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        streams: u16,
        _timeout: Duration,
    ) -> Result<u16, TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            if m.gone {
                return Err(TransferError::ControllerGone);
            }
            let s = m
                .slots
                .get_mut(usize::from(dev.0))
                .and_then(Option::as_mut)
                .ok_or(TransferError::Disconnected)?;
            // xhci_calculate_streams_and_bitmask: the smallest of the
            // request, each companion's 2^MaxStreams and the host's limit.
            let mut n = streams.min(MAX_STREAMS);
            for &ep in endpoints {
                let info = s
                    .infos
                    .iter()
                    .find(|i| i.desc.address == ep)
                    .ok_or(TransferError::Host(12))?;
                let max = info.companion.map_or(0, |c| c.attributes & 0x1f).min(16);
                if info.desc.attributes & 3 != 2 || max == 0 {
                    return Err(TransferError::Unsupported);
                }
                n = n.min(((1u32 << max).min(u32::from(u16::MAX))) as u16);
            }
            if n == 0 {
                return Err(TransferError::Unsupported);
            }
            for &ep in endpoints {
                s.streams.retain(|(e, _)| *e != ep);
                s.streams.push((ep, n));
            }
            m.log
                .push(format!("alloc-streams {} {endpoints:x?} {n}", dev.0));
            Ok(n)
        })
    }

    async fn free_streams<H: Hal>(
        &mut self,
        _hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        _timeout: Duration,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.with(|m, _| {
            let s = m
                .slots
                .get_mut(usize::from(dev.0))
                .and_then(Option::as_mut)
                .ok_or(TransferError::Disconnected)?;
            s.streams.retain(|(e, _)| !endpoints.contains(e));
            m.log.push(format!("free-streams {} {endpoints:x?}", dev.0));
            Ok(())
        })
    }

    fn submit_stream<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        stream: u16,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.doorbell(hal, xfer.data);
        self.with(|m, _| {
            let s = m
                .slots
                .get(usize::from(dev.0))
                .and_then(Option::as_ref)
                .ok_or(TransferError::Disconnected)?;
            let n = s
                .streams
                .iter()
                .find(|(e, _)| *e == xfer.endpoint)
                .map_or(0, |&(_, n)| n);
            if stream == 0 || stream > n {
                return Err(TransferError::Unsupported);
            }
            m.enqueue(dev, xfer, stream, None)
        })
    }

    fn submit_isoch<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        start: IsochStart,
    ) -> Result<(), TransferError> {
        self.with(|m, _| m.host_op())?;
        self.doorbell(hal, xfer.data);
        let now = self.now_ns();
        self.with(|m, _| {
            let Some(s) = m.slots.get(usize::from(dev.0)).and_then(Option::as_ref) else {
                return Err(TransferError::Disconnected);
            };
            let info = *s
                .infos
                .iter()
                .find(|i| i.desc.address == xfer.endpoint)
                .ok_or(TransferError::Host(12))?;
            if info.desc.attributes & 3 != 1 {
                return Err(TransferError::Unsupported);
            }
            let topology = s.topology;
            let speed = m.device_at(&topology).map_or(Speed::Full, |d| d.speed);
            let s = m.slots[usize::from(dev.0)]
                .as_ref()
                .ok_or(TransferError::Disconnected)?;
            let interval = isoch_interval_ns(speed, info.desc.interval);
            let last = s
                .isoch_next
                .iter()
                .find(|(e, _)| *e == xfer.endpoint)
                .map(|&(_, t)| t);
            let due = match start {
                // URB_ISO_ASAP: right after the last queued packet, or the
                // next interval boundary from now.
                IsochStart::Asap => last.map_or_else(
                    || now.div_ceil(interval) * interval,
                    |t| (t + interval).max(now.div_ceil(interval) * interval),
                ),
                IsochStart::Frame(f) => {
                    let ms = now / FRAME_NS;
                    let cur = (ms % u64::from(FRAME_WRAP)) as u16;
                    let ahead = f.wrapping_sub(cur) % FRAME_WRAP;
                    (ms + u64::from(ahead)) * FRAME_NS
                }
            };
            m.enqueue(dev, xfer, 0, Some(due))?;
            let s = m.slots[usize::from(dev.0)]
                .as_mut()
                .ok_or(TransferError::Disconnected)?;
            s.isoch_next.retain(|(e, _)| *e != xfer.endpoint);
            s.isoch_next.push((xfer.endpoint, due));
            Ok(())
        })
    }

    fn frame_number(&self) -> Option<u16> {
        self.with(|m, _| m.host_op()).ok()?;
        let now = self.now_ns();
        Some(((now / FRAME_NS) % u64::from(FRAME_WRAP)) as u16)
    }

    fn take_port_changes(&mut self) -> u64 {
        let now = self.now_ns();
        self.with(|m, _| {
            m.settle(now);
            std::mem::take(&mut m.port_changes)
        })
    }
}

/// The service interval of an isochronous endpoint: `2^(bInterval-1)`
/// frames at full speed, microframes at high speed and above (USB 2.0
/// 9.6.6, USB 3.2 9.6.6).
fn isoch_interval_ns(speed: Speed, b_interval: u8) -> u64 {
    let unit = if speed >= Speed::High {
        125_000
    } else {
        FRAME_NS
    };
    unit << (b_interval.clamp(1, 16) - 1)
}

impl UsbModel {
    /// Queue a transfer after the checks every submit path shares.
    fn enqueue(
        &mut self,
        dev: DeviceHandle,
        xfer: Transfer,
        stream: u16,
        isoch_due: Option<u64>,
    ) -> Result<(), TransferError> {
        if self.gone {
            return Err(TransferError::ControllerGone);
        }
        let s = self
            .slots
            .get(usize::from(dev.0))
            .and_then(Option::as_ref)
            .ok_or(TransferError::Disconnected)?;
        if !s.endpoints.contains(&xfer.endpoint) {
            return Err(TransferError::Host(12));
        }
        let queued = self
            .pending
            .iter()
            .filter(|p| p.dev == dev && p.xfer.endpoint == xfer.endpoint && p.stream == stream)
            .count();
        // Isochronous endpoints keep a deeper schedule (Linux queues
        // several URBs of several packets each).
        let depth = if isoch_due.is_some() {
            self.cfg.queue_depth * 8
        } else {
            self.cfg.queue_depth
        };
        if queued >= depth {
            return Err(TransferError::Busy);
        }
        self.pending.push_back(Pending {
            dev,
            xfer,
            stream,
            isoch_due,
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vanish_and_inject() {
        let (sim, mut host) = ModelHost::world(ModelConfig::default());
        assert_eq!(host.config().completion_queue, 64);
        assert!(host.root_port_status(1).is_some());
        host.inject(Fault::OverCurrent(1));
        assert_eq!(host.poll(&sim), Polled::Idle);
        host.vanish();
        assert!(host.root_port_status(1).is_none());
        assert_eq!(
            host.root_port_op(1, PortOp::Clear(0)),
            Err(TransferError::ControllerGone)
        );
    }
}
