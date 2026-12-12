//! The whole stack with no operating system underneath: `pure-thunderbolt`
//! bringing up the model USB4 host in `pure-sim`, finding a chain of two
//! docks behind it by their plug events, tunnelling USB3 and (on
//! approval) PCIe to both, then unplugging the chain. Built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p pure-thunderbolt-model --example thunderbolt_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/thunderbolt_wasm_demo.wasm

use hw::PciKey;
use hw::time::ms;
use sim::{DMA_BASE, Sim};
use thunderbolt::cm::Domain;
use thunderbolt::ctl::{Ctl, DESC_BYTES, FRAMES_BYTES};
use thunderbolt::ctrl::{Config, Controller};
use thunderbolt::wire::Route;
use thunderbolt_model::{DeviceSpec, ModelConfig, ThunderboltModel, pci_config};

fn main() {
    let cfg = ModelConfig {
        devices: vec![(1, DeviceSpec::dock().chain(DeviceSpec::dock()))],
        ..ModelConfig::default()
    };
    let pci = pci_config(&cfg);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("an NHI");
    println!(
        "board {} ({:?}), quirks {:?}",
        config.board.name, config.board.ops, config.quirks
    );
    let sim = Sim::new(ThunderboltModel::new(cfg), DMA_BASE);
    let mut nhi = Controller::new(sim.mmio(), config).expect("attach");
    sim.run(nhi.init_pci(&sim, &pci)).expect("init_pci");
    sim.run(nhi.reset(&sim)).expect("reset");
    println!("NHI: {:?}", nhi.detected());
    let mut ctl = Ctl::new(
        sim.mmio(),
        sim.alloc(DESC_BYTES, 4096),
        sim.alloc(DESC_BYTES, 4096),
        sim.alloc(FRAMES_BYTES, 4096),
        &config,
    )
    .expect("channel");
    ctl.start(&sim, &mut nhi).expect("channel start");
    let mut dom: Domain<8, 12, 8> = Domain::new(&config);
    sim.run(dom.start(&sim, &mut ctl, config.host_reset))
        .expect("cm start");
    sim.advance(ms(10));
    let c = sim.run(dom.process(&sim, &mut ctl)).expect("hotplug");
    println!("after plug events: {c:?}");
    for (id, r) in dom.topology().iter() {
        println!(
            "  router {id} at {} vendor {:#06x} device {:#06x} USB4 v{} link {} Gb/s x{}",
            r.route,
            r.header.vendor_id,
            r.header.device_id,
            r.header.usb4_version(),
            r.link_speed,
            r.link_width
        );
    }
    let ids: Vec<_> = dom.topology().iter().map(|(id, _)| id).collect();
    for id in ids {
        sim.run(dom.authorize(&sim, &mut ctl, id))
            .expect("authorize");
    }
    for t in dom.tunnels() {
        println!(
            "  {:?} tunnel {:?} -> {:?}, {} + {} hops, bandwidth {:?}",
            t.kind,
            t.src,
            t.dst,
            t.paths[0].hops().len(),
            t.paths[1].hops().len(),
            t.allocated
        );
    }
    sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    sim.advance(ms(10));
    let c = sim.run(dom.process(&sim, &mut ctl)).expect("unplug");
    println!(
        "after unplug: {c:?}; {} router(s) left",
        dom.topology().len()
    );
    println!("model: {:?}", sim.with_device(|m, _| m.stats()));
}
