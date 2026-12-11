//! Shared harness: a simulated bus (`pure-usb-model`) with one UAS disk,
//! the root-hub event loop a kernel would run, and the binding step.

#![allow(dead_code, unreachable_pub, clippy::missing_panics_doc)]

use core::future::Future;
use core::time::Duration;

use hw::Bound as WaitBound;
use hw::time::{ms, us};
use hw::{DmaBuffer, Segment};
use scsi::Lun;
use sim::{Sim, SimDma};
use usb::config::Configuration;
use usb::enumerate::{self, Connect, Device};
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, PortOp, Topology, Transfer,
    TransferError,
};
use usb::hub::Hub;
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus};
use usb_model::uas::{UasConfig, UasDisk};
use usb_model::{ModelConfig, ModelHost, UsbModel, VirtualDevice};
use usb_uas::{Bound, Config, Finished, Request, Submitted, Timeouts, Uas};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = Configuration<8, 16>;

/// The root port a device of `speed` goes on (the model's USB 2 ports are
/// 1..=4, USB 3 ports 5..=6).
pub const fn port_for(speed: Speed) -> u8 {
    if speed.is_superspeed() { 5 } else { 1 }
}

/// Linux's configuration with bounds short enough that timeout
/// scenarios run in little virtual time.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            command: WaitBound::new(ms(50), us(100)),
            tmf: WaitBound::new(ms(50), us(100)),
            drain: WaitBound::new(ms(100), us(100)),
            ..Timeouts::LINUX
        },
        ..Config::LINUX
    }
}

/// A host that cannot do streams: the model host with the stream
/// methods left at the trait's defaults (`Unsupported`).
#[derive(Clone)]
pub struct NoStreams(pub ModelHost);

impl HostController for NoStreams {
    fn root_ports(&self) -> u8 {
        self.0.root_ports()
    }
    fn root_port_is_usb3(&self, port: u8) -> bool {
        self.0.root_port_is_usb3(port)
    }
    fn root_port_status(&self, port: u8) -> Option<(PortStatus, PortChange)> {
        self.0.root_port_status(port)
    }
    fn root_port_op(&mut self, port: u8, op: PortOp) -> Result<(), TransferError> {
        self.0.root_port_op(port, op)
    }
    fn enable_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        topology: Topology,
        speed: Speed,
        timeout: Duration,
    ) -> impl Future<Output = Result<DeviceHandle, TransferError>> {
        self.0.enable_device(hal, topology, speed, timeout)
    }
    fn address_device_bsr<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.address_device_bsr(hal, dev, timeout)
    }
    fn address_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<u8, TransferError>> {
        self.0.address_device(hal, dev, timeout)
    }
    fn set_ep0_max_packet<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        max_packet: u16,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.set_ep0_max_packet(hal, dev, max_packet, timeout)
    }
    fn control<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        setup: SetupPacket,
        data: Option<Segment>,
        timeout: Duration,
    ) -> impl Future<Output = Result<u32, TransferError>> {
        self.0.control(hal, dev, setup, data, timeout)
    }
    fn configure_endpoints<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[EndpointInfo],
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.configure_endpoints(hal, dev, endpoints, timeout)
    }
    fn update_hub_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        info: HubInfo,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.update_hub_device(hal, dev, info, timeout)
    }
    fn reset_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.reset_device(hal, dev, timeout)
    }
    fn disable_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.disable_device(hal, dev, timeout)
    }
    fn reset_endpoint<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.reset_endpoint(hal, dev, endpoint, timeout)
    }
    fn submit<H: hw::Barrier>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        xfer: Transfer,
    ) -> Result<(), TransferError> {
        self.0.submit(hal, dev, xfer)
    }
    fn poll<H: hw::Barrier>(&mut self, hal: &H) -> usb::Polled {
        self.0.poll(hal)
    }
    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion> {
        self.0.take_completion(dev, endpoint)
    }
    fn take_any_completion(&mut self) -> Option<Completion> {
        self.0.take_any_completion()
    }
    fn cancel<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        self.0.cancel(hal, dev, endpoint, timeout)
    }
    fn cancel_transfer<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        token: u32,
        timeout: Duration,
    ) -> impl Future<Output = Result<bool, TransferError>> {
        self.0.cancel_transfer(hal, dev, endpoint, token, timeout)
    }
    fn take_port_changes(&mut self) -> u64 {
        self.0.take_port_changes()
    }
}

pub struct World<HC> {
    pub sim: S,
    pub model: ModelHost,
    pub host: HC,
    pub usb: usb::Config,
    pub scratch: D,
    pub root: Hub,
    pub dev: Option<Device>,
    pub config: Option<Cfg>,
    pub alts: [u8; 32],
    pub port: u8,
}

/// The model bus with a UAS disk of `speed` on its port.
pub fn world(speed: Speed, cfg: UasConfig) -> World<ModelHost> {
    world_with(ModelConfig::default(), speed, cfg, |h| h)
}

/// [`world`] with a bus configuration and a host wrapper.
pub fn world_with<HC: HostController>(
    mc: ModelConfig,
    speed: Speed,
    cfg: UasConfig,
    wrap: impl FnOnce(ModelHost) -> HC,
) -> World<HC> {
    let (sim, model) = ModelHost::world(mc);
    let port = port_for(speed);
    model.with(|m, _| m.attach(port, VirtualDevice::uas(speed, cfg)));
    let scratch = sim.alloc(4096, 64);
    let root = Hub::root(&model);
    let mut usb = usb::Config::LINUX;
    usb.timeouts.storage_reset_settle = Duration::from_millis(10);
    World {
        host: wrap(model.clone()),
        sim,
        model,
        usb,
        scratch,
        root,
        dev: None,
        config: None,
        alts: [0; 32],
        port,
    }
}

impl<HC: HostController> World<HC> {
    pub fn alloc(&self, len: usize) -> D {
        self.sim.alloc(len, 64)
    }

    /// `hub_activate` on the root hub, then the root port event loop
    /// until the disk is enumerated and configured.
    pub fn bring_up(&mut self) -> Result<Device, usb::Error> {
        let sim = self.sim.clone();
        let changed =
            sim.run(
                self.root
                    .activate(&mut self.host, &sim, &self.usb, &mut self.scratch),
            )?;
        for port in 1..=self.root.ports() {
            let pending = changed & (1 << port) != 0;
            let ev = sim.run(self.root.port_event(
                &mut self.host,
                &sim,
                &self.usb,
                &mut self.scratch,
                port,
                pending,
            ))?;
            if !ev.connect_change {
                continue;
            }
            let Connect::Device(mut dev) = sim.run(enumerate::port_connect(
                &mut self.root,
                &mut self.host,
                &sim,
                &self.usb,
                &mut self.scratch,
                port,
                ev.status,
                ev.change,
            ))?
            else {
                continue;
            };
            let config: Cfg = sim.run(enumerate::configure(
                &mut self.host,
                &sim,
                &self.usb,
                &mut dev,
                &mut self.scratch,
            ))?;
            self.dev = Some(dev);
            self.config = Some(config);
        }
        self.dev.ok_or(usb::error::DISCONNECTED)
    }

    /// `uas_probe`: bind UAS (or fall back to Bulk-Only).
    pub fn bind<const N: usize>(&mut self, cfg: Config) -> usb_uas::Result<Bound<N>> {
        let sim = self.sim.clone();
        let dev = self.dev.expect("bring_up first");
        let config = self.config.clone().expect("bring_up first");
        sim.run(usb_uas::bind::<_, _, N, 8, 16>(
            &mut self.host,
            &sim,
            &self.usb,
            &dev,
            &config,
            &mut self.alts,
            cfg,
            (None, None),
        ))
    }

    /// Bring up and bind; panics unless UAS was bound.
    pub fn uas<const N: usize>(&mut self, cfg: Config) -> Uas<N> {
        self.bring_up().expect("enumerates");
        match self.bind::<N>(cfg).expect("binds") {
            Bound::Uas(u) => u,
            Bound::BulkOnly(_, why) => panic!("fell back to Bulk-Only: {why:?}"),
        }
    }

    /// Run `f` on the disk model.
    pub fn disk<T>(&self, f: impl FnOnce(&mut UasDisk) -> T) -> T {
        let port = self.port;
        self.model.with(|m, _| {
            f(m.device_mut(port)
                .and_then(|d| d.class_mut::<UasDisk>())
                .expect("disk attached"))
        })
    }

    pub fn device(&self) -> Device {
        self.dev.expect("bring_up first")
    }

    /// The host's operation log.
    pub fn host_log(&self) -> Vec<String> {
        self.model.with(|m, _| m.log.clone())
    }

    /// The UAS `command` helper.
    pub fn command<const N: usize>(
        &mut self,
        u: &mut Uas<N>,
        iobuf: &mut D,
        req: &Request,
    ) -> usb_uas::Result<Finished> {
        let sim = self.sim.clone();
        let dev = self.device();
        sim.run(u.command(&mut self.host, &sim, &self.usb, &dev, iobuf, req))
    }

    /// Submit without waiting.
    pub fn submit<const N: usize>(
        &mut self,
        u: &mut Uas<N>,
        iobuf: &mut D,
        req: &Request,
    ) -> usb_uas::Result<Submitted> {
        let sim = self.sim.clone();
        u.submit(&mut self.host, &sim, iobuf, req)
    }

    /// Service the binding (poll, and recover when it asks) until `n`
    /// commands finished or `limit` of virtual time passed.
    pub fn collect<const N: usize>(
        &mut self,
        u: &mut Uas<N>,
        iobuf: &mut D,
        n: usize,
        limit: Duration,
    ) -> Vec<Finished> {
        let sim = self.sim.clone();
        let dev = self.device();
        let end = sim.now() + limit;
        let mut out = Vec::new();
        while out.len() < n && sim.now() < end {
            u.poll(&mut self.host, &sim, iobuf, |f| out.push(f));
            if u.needs_recovery() {
                sim.run(
                    u.recover(&mut self.host, &sim, &self.usb, &dev, iobuf, |f| {
                        out.push(f);
                    }),
                )
                .expect("recover");
            }
            if out.len() < n {
                sim.advance(Duration::from_micros(50));
            }
        }
        out
    }
}

/// A buffer's bytes.
pub fn bytes(d: &D, len: usize) -> Vec<u8> {
    let mut v = vec![0u8; len];
    d.read_bytes(0, &mut v);
    v
}

/// A request on LUN 0 for `cmd` with data in `buf`.
pub fn req(cmd: &scsi::Command, buf: &D) -> Request {
    Request::new(0, cmd, Segment::new(buf.bus_addr(), buf.len() as u32))
}

/// A request on an explicit LUN.
pub fn req_lun(lun: u64, cmd: &scsi::Command, buf: &D) -> Request {
    let mut r = req(cmd, buf);
    r.lun = Lun::from_u64(lun);
    r
}
