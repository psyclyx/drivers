//! Shared harness: a simulated bus (`pure-usb-model`) and the hub event
//! loop a kernel would run, written once here.

#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_hw::{DmaBuffer, Hal};
use pure_sim::{Sim, SimDma};
use pure_usb::config::Configuration;
use pure_usb::ctrl::{Config, Timeouts};
use pure_usb::enumerate::{self, Connect, Device};
use pure_usb::host::HostController;
use pure_usb::hub::{Hub, HubKind};
use pure_usb::wire::ch9::Speed;
use pure_usb_model::{ModelConfig, ModelHost, UsbModel, VirtualDevice};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = Configuration<8, 16>;

/// Linux's timeouts, with the long fixed delays shortened so scenarios
/// run in little virtual time (the bounds themselves stay Linux's).
pub fn config() -> Config {
    let mut c = Config::LINUX;
    c.timeouts = Timeouts {
        storage_reset_settle: Duration::from_millis(10),
        ..Timeouts::LINUX
    };
    c
}

pub struct World {
    pub sim: S,
    pub host: ModelHost,
    pub cfg: Config,
    pub scratch: D,
    pub root: Hub,
    /// Every hub (root first), and every device enumerated with its parsed
    /// configuration.
    pub hubs: Vec<Hub>,
    pub devices: Vec<(Device, Cfg)>,
}

pub fn world() -> World {
    world_with(ModelConfig::default())
}

pub fn world_with(mc: ModelConfig) -> World {
    let (sim, host) = ModelHost::world(mc);
    let scratch = sim.alloc(4096, 64);
    let root = Hub::root(&host);
    World {
        sim,
        host,
        cfg: config(),
        scratch,
        root,
        hubs: Vec::new(),
        devices: Vec::new(),
    }
}

impl World {
    pub fn attach(&self, port: u8, dev: VirtualDevice) {
        self.host.with(|m, _| m.attach(port, dev));
    }

    pub fn alloc(&self, len: usize) -> D {
        self.sim.alloc(len, 64)
    }

    /// `hub_activate` on the root hub, then the event loop until every
    /// port (and every port of every hub found) has settled.
    pub fn bring_up(&mut self) -> Result<(), pure_usb::Error> {
        let sim = self.sim.clone();
        let changed =
            sim.run(
                self.root
                    .activate(&mut self.host, &sim, &self.cfg, &mut self.scratch),
            )?;
        let root = self.root;
        self.hubs.push(root);
        self.service(0, changed)?;
        Ok(())
    }

    /// Handle the ports in `changed` of hub `idx`, recursing into hubs.
    pub fn service(&mut self, idx: usize, changed: u32) -> Result<(), pure_usb::Error> {
        let sim = self.sim.clone();
        let ports = self.hubs[idx].ports();
        for port in 1..=ports {
            let pending = changed & (1 << port) != 0;
            let mut hub = self.hubs[idx];
            let ev = sim.run(hub.port_event(
                &mut self.host,
                &sim,
                &self.cfg,
                &mut self.scratch,
                port,
                pending,
            ))?;
            self.hubs[idx] = hub;
            if !ev.connect_change {
                continue;
            }
            let mut hub = self.hubs[idx];
            let r = sim.run(enumerate::port_connect(
                &mut hub,
                &mut self.host,
                &sim,
                &self.cfg,
                &mut self.scratch,
                port,
                ev.status,
                ev.change,
            ));
            self.hubs[idx] = hub;
            let Connect::Device(mut dev) = r? else {
                continue;
            };
            let config: Cfg = sim.run(enumerate::configure(
                &mut self.host,
                &sim,
                &self.cfg,
                &mut dev,
                &mut self.scratch,
            ))?;
            if dev.is_hub() {
                let intf = config.interfaces()[0].desc;
                let eps: Vec<_> = config
                    .endpoints_of(intf.interface_number, 0)
                    .map(|e| e.desc)
                    .collect();
                let parent = self.hubs[idx];
                let mut child = sim.run(Hub::configure(
                    &mut self.host,
                    &sim,
                    &self.cfg,
                    &mut self.scratch,
                    &dev,
                    &parent,
                    intf.interface_number,
                    intf.sub_class,
                    &eps,
                    config.desc.self_powered(),
                ))?;
                let ch =
                    sim.run(child.activate(&mut self.host, &sim, &self.cfg, &mut self.scratch))?;
                self.hubs.push(child);
                self.devices.push((dev, config));
                let n = self.hubs.len() - 1;
                self.service(n, ch)?;
            } else {
                self.devices.push((dev, config));
            }
        }
        Ok(())
    }

    /// The first device whose vendor/product match.
    pub fn find(&self, vid: u16, pid: u16) -> Option<(Device, Cfg)> {
        self.devices
            .iter()
            .find(|(d, _)| d.descriptor.vendor_id == vid && d.descriptor.product_id == pid)
            .cloned()
    }

    /// The hub index for an external hub device.
    pub fn hub_of(&self, dev: &Device) -> Option<usize> {
        self.hubs
            .iter()
            .position(|h| matches!(h.kind, HubKind::External { dev: d, .. } if d == dev.handle))
    }

    /// Run a future to completion on the simulator.
    pub fn run<F: Future>(&self, f: F) -> F::Output {
        self.sim.run(f)
    }

    pub fn now(&self) -> pure_hw::Instant {
        self.sim.now()
    }

    /// Poll the host until a completion for `(dev, ep)` shows up or
    /// `limit` of virtual time passes.
    pub fn wait_completion(
        &mut self,
        dev: &Device,
        ep: u8,
        limit: Duration,
    ) -> Option<pure_usb::Completion> {
        let end = self.sim.now() + limit;
        loop {
            self.host.poll(&self.sim);
            if let Some(c) = self.host.take_completion(dev.handle, ep) {
                return Some(c);
            }
            if self.sim.now() >= end {
                return None;
            }
            self.sim.advance(Duration::from_millis(1));
        }
    }
}

/// A buffer's bytes.
pub fn bytes(d: &D, len: usize) -> Vec<u8> {
    let mut v = vec![0u8; len];
    d.read_bytes(0, &mut v);
    v
}

pub fn hs_storage(blocks: usize) -> VirtualDevice {
    VirtualDevice::storage(Speed::High, blocks)
}

/// Silence unused warnings in test crates that do not use every helper.
pub fn _hal_used<H: Hal>(_: &H) {}
