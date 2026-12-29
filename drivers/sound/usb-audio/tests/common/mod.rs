//! Shared harness: a simulated USB bus (`halos-usb-model`) with one audio
//! device, enumerated and configured by `halos-usb`, and the loop that
//! drives isochronous streams over virtual time.

#![allow(dead_code, unreachable_pub)]

pub mod null_host;

use core::time::Duration;

use hw::DmaBuffer;
use sim::{Sim, SimDma};
use usb::config::Configuration;
use usb::enumerate::{self, Connect, Device};
use usb::host::HostController;
use usb::hub::Hub;
use usb_audio::{Bus, Config, Controller, Timeouts};
use usb_model::audio::{Uac1Speaker, Uac2Interface};
use usb_model::{ModelConfig, ModelHost, UsbModel, VirtualDevice};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = Configuration<8, 16>;
pub type TestBus<'a> = Bus<'a, ModelHost, S, D, 8, 16>;

/// The USB core's configuration with Linux's values.
pub fn usb_config() -> usb::Config {
    usb::Config::LINUX
}

/// The audio driver's configuration for tests: Linux's, with the
/// SET_INTERFACE back-off and the cancel bound shortened (the class
/// requests' transfer bounds and the quirk pauses stay Linux's; they are
/// short or never reached).
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            set_interface_retry: Duration::from_millis(1),
            cancel: Duration::from_millis(100),
            ..Timeouts::LINUX
        },
        ..Config::LINUX
    }
}

pub struct World {
    pub sim: S,
    pub host: ModelHost,
    pub usb: usb::Config,
    /// Configuration blob and enumeration scratch.
    pub scratch: D,
    /// Class-request data stages.
    pub ctl: D,
    pub root: Hub,
    pub dev: Option<Device>,
    pub config: Option<Cfg>,
    pub alts: [u8; 32],
    /// The audio driver's configuration [`World::controller`] attaches with.
    pub cfg: Config,
}

pub fn world() -> World {
    world_with(ModelConfig::default(), fast())
}

pub fn world_with(mc: ModelConfig, cfg: Config) -> World {
    let (sim, host) = ModelHost::world(mc);
    let scratch = sim.alloc(4096, 64);
    let ctl = sim.alloc(256, 64);
    let root = Hub::root(&host);
    World {
        sim,
        host,
        usb: usb_config(),
        scratch,
        ctl,
        root,
        dev: None,
        config: None,
        alts: [0; 32],
        cfg,
    }
}

impl World {
    pub fn attach(&self, port: u8, dev: VirtualDevice) {
        self.host.with(|m, _| m.attach(port, dev));
    }

    /// `hub_activate` on the root hub, then enumerate and configure the
    /// first device found.
    pub fn bring_up(&mut self) -> Result<(), usb::Error> {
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
            let r = sim.run(enumerate::port_connect(
                &mut self.root,
                &mut self.host,
                &sim,
                &self.usb,
                &mut self.scratch,
                port,
                ev.status,
                ev.change,
            ))?;
            let Connect::Device(mut dev) = r else {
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
            return Ok(());
        }
        Ok(())
    }

    pub fn dev(&self) -> Device {
        self.dev.expect("no device")
    }

    /// Attach the audio function of the enumerated device with `self.cfg`
    /// (its descriptors come from the configuration's raw bytes).
    pub fn controller(&self) -> usb_audio::Result<Controller> {
        let config = self.config.as_ref().expect("not configured");
        Controller::attach(config, &self.dev(), self.cfg, 0)
    }

    /// Lend everything a control-path call needs.
    pub fn bus(&mut self) -> TestBus<'_> {
        Bus {
            host: &mut self.host,
            hal: &self.sim,
            usb: &self.usb,
            dev: self.dev.as_ref().expect("no device"),
            config: self.config.as_ref().expect("not configured"),
            alts: &mut self.alts,
            scratch: &mut self.ctl,
        }
    }

    pub fn run<F: Future>(&self, f: F) -> F::Output {
        self.sim.run(f)
    }

    pub fn alloc(&self, len: usize) -> D {
        self.sim.alloc(len, 64)
    }

    pub fn advance(&self, d: Duration) {
        self.sim.advance(d);
    }

    pub fn now_ns(&self) -> u64 {
        self.sim.now().as_nanos()
    }

    /// The UAC1 speaker's state on root port 1.
    pub fn speaker<R>(&self, f: impl FnOnce(&mut Uac1Speaker) -> R) -> R {
        self.host.with(|m, _| {
            f(m.device_mut(1)
                .and_then(|d| d.class_mut::<Uac1Speaker>())
                .expect("no UAC1 speaker on port 1"))
        })
    }

    /// The UAC2 interface's state on root port 1.
    pub fn uac2<R>(&self, f: impl FnOnce(&mut Uac2Interface) -> R) -> R {
        self.host.with(|m, _| {
            f(m.device_mut(1)
                .and_then(|d| d.class_mut::<Uac2Interface>())
                .expect("no UAC2 interface on port 1"))
        })
    }

    /// Every class request the device on port 1 saw, as raw SETUPs.
    pub fn requests(&self) -> Vec<usb::SetupPacket> {
        self.host.with(|m, _| {
            m.device_mut(1)
                .map(|d| d.requests.clone())
                .unwrap_or_default()
        })
    }

    pub fn poll(&mut self) -> bool {
        let sim = self.sim.clone();
        self.host.poll(&sim).any()
    }
}

/// A buffer's bytes.
pub fn bytes(d: &D, off: usize, len: usize) -> Vec<u8> {
    let mut v = vec![0u8; len];
    d.read_bytes(off, &mut v);
    v
}

/// A UAC1 world: the QEMU-style speaker on root port 1, enumerated.
pub fn uac1_world() -> World {
    let mut w = world();
    w.attach(1, Uac1Speaker::device());
    w.bring_up().unwrap();
    w
}

/// A UAC2 world: the I/O box on root port 1, enumerated.
pub fn uac2_world() -> World {
    let mut w = world();
    w.attach(1, Uac2Interface::device());
    w.bring_up().unwrap();
    w
}
