//! Shared harness: a dongle from `pure-btusb-model` on root port 1 of
//! `pure-usb-model`'s bus, enumerated by `pure-usb`, bound by `probe`,
//! carried by `BtUsb` under a `pure_bt_hci::Controller`.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use pure_bt_hci::Controller;
use pure_bt_hci_model::ModelConfig;
use pure_btusb::transport::{CMD_BUFFER, RX_BUFFER};
use pure_btusb::{Binding, BtUsb, Layout};
use pure_btusb_model::{BtUsbFunction, UsbOptions, dongle_with_ids};
use pure_sim::{Sim, SimDma};
use pure_usb::enumerate::{self, Connect, Device};
use pure_usb::hub::Hub;
use pure_usb::wire::ch9::Speed;
use pure_usb_model::{ModelHost, UsbModel};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = pure_usb::Configuration<8, 16>;
pub type Hci = Controller<BtUsb<ModelHost, D>>;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

pub struct Bus {
    pub sim: S,
    pub host: ModelHost,
    pub ucfg: pure_usb::Config,
    pub scratch: D,
}

/// A bus with the dongle (`vid:pid`, `speed`) on root port 1, enumerated
/// and configured.
pub fn enumerate_dongle(
    model: ModelConfig,
    opts: UsbOptions,
    vid: u16,
    pid: u16,
    speed: Speed,
) -> (Bus, Device, Cfg) {
    let (sim, mut host) = ModelHost::world(pure_usb_model::ModelConfig::default());
    host.with(|m, _| m.attach(1, dongle_with_ids(speed, vid, pid, model, opts)));
    let ucfg = pure_usb::Config::LINUX;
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
    (
        Bus {
            sim,
            host,
            ucfg,
            scratch,
        },
        dev,
        config,
    )
}

/// The generic dongle ids.
pub const VID: u16 = 0x1d6b;
pub const PID: u16 = 0x0b7e;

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

/// Enumerate, probe, attach the transport, open, run the setup hook, init.
pub fn bring_up_ids(
    model: ModelConfig,
    opts: UsbOptions,
    vid: u16,
    pid: u16,
    hci_cfg: Option<pure_bt_hci::Config>,
) -> World {
    let (mut bus, dev, config) = enumerate_dongle(model, opts, vid, pid, Speed::Full);
    let sim = bus.sim.clone();
    let cfg = pure_btusb::Config::LINUX;
    let (layout, binding) = sim
        .run(pure_btusb::probe(
            &mut bus.host,
            &sim,
            &cfg,
            &dev,
            &config,
            &mut bus.scratch,
        ))
        .expect("probe");
    let rx = sim.alloc(RX_BUFFER, 64);
    let cmd = sim.alloc(CMD_BUFFER, 64);
    let x = BtUsb::new(bus.host.clone(), dev, layout, binding, rx, cmd, cfg).unwrap();
    let hcfg = hci_cfg.unwrap_or(pure_bt_hci::Config::LINUX);
    let mut hci = Controller::new(
        x,
        pure_bt_hci::Config {
            quirks: hcfg.quirks.with(binding.quirks),
            ..hcfg
        },
    );
    sim.run(hci.open(&sim)).expect("open");
    sim.run(pure_btusb::setup::run(
        &mut hci,
        &sim,
        binding.setup,
        dev.descriptor.device_version,
    ))
    .expect("setup");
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

pub fn bring_up(model: ModelConfig, opts: UsbOptions) -> World {
    bring_up_ids(model, opts, VID, PID, None)
}
