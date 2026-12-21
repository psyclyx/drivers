//! End-to-end USB class fixture using the xHCI command and transfer rings,
//! root hub, enumeration, descriptors and SET_CONFIGURATION.

use super::{VirtualDevice, XhciModel};
use hw::time::ms;
use sim::{Sim, SimDma, SimMmio};
use usb::{
    config::Configuration,
    ctrl::Config,
    enumerate::{self, Connect},
    hub::Hub,
};
use xhci::{
    ctrl::{CommandRing, Config as XConfig, Controller as Xhci},
    hcd::{SlotMemory, XhciHost},
    mem::Dcbaa,
    ring::EventRing,
    xfer::Interrupter,
};

/// Parsed descriptors for the selected configuration.
pub type ConfigurationView = Configuration<8, 8>;
/// HCD with four slots and four endpoint contexts per device.
pub type SimHost = XhciHost<SimMmio<XhciModel>, SimDma<XhciModel>, 4, 4>;

/// An active xHCI host and an enumerated device, ready for a class driver.
pub struct Configured {
    /// Initialized controller.
    pub host: SimHost,
    /// Device on the first compatible root port.
    pub device: enumerate::Device,
    /// Selected configuration, including alternate settings.
    pub config: ConfigurationView,
    /// Reusable DMA buffer for control transfers.
    pub scratch: SimDma<XhciModel>,
}

/// Attach one class device behind a fresh controller. The model must
/// require zero scratchpad pages and a root port of the correct speed.
/// Panics on any initialization or
/// enumeration failure, including insufficient fixture descriptor space.
#[must_use]
pub fn enumerate(sim: &Sim<XhciModel>, function: usb_model::VirtualDevice) -> Configured {
    let ctrl = Xhci::new(sim.mmio(), XConfig::new(xhci::Quirks::NONE)).unwrap();
    let dcbaa = Dcbaa::new(sim.alloc(8 * 256, 64), ctrl.capabilities().max_slots()).unwrap();
    let cmd = CommandRing::new(sim.alloc(1024, 64), 64, ctrl.quirks()).unwrap();
    let events = EventRing::new(sim.alloc(1024, 64), 32).unwrap();
    let intr = Interrupter::new(
        ctrl.interrupter_window(sim.mmio(), 0),
        events,
        sim.alloc(32, 64),
        ctrl.quirks(),
    )
    .unwrap();
    sim.run(ctrl.bios_handoff(sim, false)).unwrap();
    sim.run(ctrl.halt(sim)).unwrap();
    sim.run(ctrl.reset(sim)).unwrap();
    ctrl.program_checked(sim, &dcbaa, &cmd).unwrap();
    intr.program(sim, false);
    sim.run(ctrl.run(sim, &intr, 40_000)).unwrap();
    let mem = core::array::from_fn(|_| SlotMemory {
        output: sim.alloc(33 * 64, 64),
        input: sim.alloc(33 * 64, 64),
        ep0_ring: sim.alloc(4096, 4096),
        rings: core::array::from_fn(|_| sim.alloc(4096, 4096)),
    });
    let mut host = SimHost::new(ctrl, cmd, intr, dcbaa, mem, 256).unwrap();
    let mut root = Hub::root(&host);
    let mut scratch = sim.alloc(4096, 64);
    let cfg = Config::LINUX;
    let port = sim.with_device(|m, _| {
        let id = if function.speed.is_superspeed() {
            m.cfg.usb2_ports + 1
        } else {
            1
        };
        m.attach(id, VirtualDevice::with_function(function));
        id
    });
    sim.tick();
    sim.run(hw::wait::delay(sim, ms(200)));
    sim.run(root.activate(&mut host, sim, &cfg, &mut scratch))
        .unwrap();
    let (device, config) = enumerate_port(sim, &mut host, &mut root, &mut scratch, port);
    Configured {
        host,
        device,
        config,
        scratch,
    }
}

/// Reset, address and configure the device attached at one port of an
/// active hub. Panics on enumeration failure or insufficient descriptor
/// or controller space.
pub fn enumerate_port(
    sim: &Sim<XhciModel>,
    host: &mut SimHost,
    hub: &mut Hub,
    scratch: &mut SimDma<XhciModel>,
    port: u8,
) -> (enumerate::Device, ConfigurationView) {
    let cfg = Config::LINUX;
    let ev = sim
        .run(hub.port_event(host, sim, &cfg, scratch, port, true))
        .unwrap();
    let Connect::Device(mut device) = sim
        .run(enumerate::port_connect(
            hub, host, sim, &cfg, scratch, port, ev.status, ev.change,
        ))
        .unwrap()
    else {
        panic!("enumeration failed")
    };
    let config = sim
        .run(enumerate::configure(host, sim, &cfg, &mut device, scratch))
        .unwrap();
    (device, config)
}
