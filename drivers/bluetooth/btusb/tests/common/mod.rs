//! Shared harness: a dongle from `halos-btusb-model` on root port 1 of
//! `halos-usb-model`'s bus, enumerated by `halos-usb`, bound by
//! `btusb::identify`, carried by `BtUsb` under `bt_hci`'s `Control` and
//! `Data` (the model crate's `Harness`).
#![allow(dead_code, unreachable_pub)]

use bt_hci_model::Harness;
use btusb::transport::{CMD_BUFFER, RX_BUFFER};
use btusb::{Binding, BtUsb, Config, Layout};
use btusb_model::{BtUsbFunction, ModelConfig, UsbOptions, dongle};
#[allow(unused_imports)] // not every test binary uses it
pub use hw::time::ms;
use sim::{Sim, SimDma};
use usb::enumerate::{self, Connect, Device};
use usb::hub::Hub;
use usb_model::{ModelHost, UsbModel};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = usb::Configuration<8, 16>;
pub type Hci = Harness<BtUsb<ModelHost, D>>;

/// The dongle over `controller` with `usb` behaviour and the generic ids.
pub fn model(controller: bt_hci_model::ModelConfig, usb: UsbOptions) -> ModelConfig {
    ModelConfig::new(controller, usb)
}

pub struct Bus {
    pub sim: S,
    pub host: ModelHost,
    pub ucfg: usb::Config,
    pub scratch: D,
}

/// The dongle on root port 1, enumerated and configured, not yet bound.
pub struct Plugged {
    pub bus: Bus,
    pub dev: Device,
    pub config: Cfg,
    pub cfg: Config,
}

/// `world_with` with Linux's configuration.
pub fn world(m: ModelConfig) -> Plugged {
    world_with(m, Config::LINUX)
}

/// A bus with the dongle `m` on root port 1, enumerated and configured by
/// `halos-usb`; `cfg` is what binding will use.
#[allow(clippy::needless_pass_by_value)] // the shared `world_with(ModelConfig, Config)` shape
pub fn world_with(m: ModelConfig, cfg: Config) -> Plugged {
    let (sim, mut host) = ModelHost::world(usb_model::ModelConfig::default());
    host.with(|u, _| u.attach(1, dongle(m)));
    let ucfg = usb::Config::LINUX;
    let mut scratch = sim.alloc(4096, 64);
    let mut root = Hub::root(&host);
    let changed = sim
        .run(root.activate(&mut host, &sim, &ucfg, &mut scratch))
        .unwrap();
    assert!(changed & 2 != 0, "port 1 change");
    let ev = sim
        .run(root.port_event(&mut host, &sim, &ucfg, &mut scratch, 1, true))
        .unwrap();
    let Connect::Device(mut dev) = sim
        .run(enumerate::port_connect(
            &mut root,
            &mut host,
            &sim,
            &ucfg,
            &mut scratch,
            1,
            ev.status,
            ev.change,
        ))
        .unwrap()
    else {
        panic!("nothing on port 1")
    };
    let config: Cfg = sim
        .run(enumerate::configure(
            &mut host,
            &sim,
            &ucfg,
            &mut dev,
            &mut scratch,
        ))
        .unwrap();
    Plugged {
        bus: Bus {
            sim,
            host,
            ucfg,
            scratch,
        },
        dev,
        config,
        cfg,
    }
}

pub struct World {
    pub bus: Bus,
    pub dev: Device,
    pub config: Cfg,
    pub layout: Layout,
    pub binding: Binding,
    pub hci: Hci,
}

impl World {
    pub fn sim(&self) -> S {
        self.bus.sim.clone()
    }

    /// Run `f` on the dongle's USB function.
    pub fn dongle<R>(&self, f: impl FnOnce(&mut BtUsbFunction) -> R) -> R {
        self.bus.host.with(|m, _| {
            let d = m.device_mut(1).expect("dongle attached");
            f(d.class_mut::<BtUsbFunction>().expect("a BtUsbFunction"))
        })
    }

    /// The opcodes the controller received.
    pub fn opcodes(&self) -> Vec<u16> {
        self.dongle(|f| f.ctl.commands.iter().map(|o| o.0).collect())
    }
}

/// `bring_up_with` Linux's HCI configuration.
pub fn bring_up(m: ModelConfig) -> World {
    bring_up_with(m, bt_hci::Config::LINUX)
}

/// Enumerate, identify, attach the transport, open, run the setup hook,
/// init.
#[allow(clippy::needless_pass_by_value, clippy::large_types_passed_by_value)]
pub fn bring_up_with(m: ModelConfig, hcfg: bt_hci::Config) -> World {
    let Plugged {
        mut bus,
        dev,
        config,
        cfg,
    } = world(m);
    let sim = bus.sim.clone();
    let (layout, binding) = sim
        .run(btusb::identify(
            &mut bus.host,
            &sim,
            &cfg,
            &dev,
            &config,
            &mut bus.scratch,
        ))
        .expect("identify");
    let rx = sim.alloc(RX_BUFFER, 64);
    let cmd = sim.alloc(CMD_BUFFER, 64);
    let x = BtUsb::new(bus.host.clone(), dev, layout, binding, rx, cmd, cfg).unwrap();
    let mut hci = Harness::new(
        x,
        bt_hci::Config {
            quirks: hcfg.quirks.with(binding.quirks),
            ..hcfg
        },
    );
    sim.run(hci.open(&sim)).expect("open");
    let (ctl, mut link) = hci.split();
    sim.run(btusb::setup::run(
        ctl,
        &mut link,
        &sim,
        binding.setup,
        dev.descriptor.device_version,
    ))
    .expect("setup");
    drop(link);
    sim.run(hci.init(&sim)).expect("init");
    World {
        bus,
        dev,
        config,
        layout,
        binding,
        hci,
    }
}
