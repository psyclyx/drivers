//! The whole stack with no operating system underneath: `halos-thunderbolt`
//! bringing up the model USB4 host in `halos-sim`, finding a chain of two
//! docks and a Thunderbolt 3 device behind it by their plug events
//! (bonding the Thunderbolt 3 link, starting its TMU, telling its link
//! controller), tunnelling USB3 and (on approval) PCIe, a DisplayPort
//! tunnel to a monitor on the Thunderbolt 3 device, then unplugging the
//! chain and putting the rest to sleep. Built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-thunderbolt-model --example thunderbolt_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/thunderbolt_wasm_demo.wasm

use hw::PciKey;
use hw::time::ms;
use sim::{DMA_BASE, Sim};
use thunderbolt::cm::Domain;
use thunderbolt::ctl::{Ctl, DESC_BYTES, FRAMES_BYTES};
use thunderbolt::ctrl::{Config, Controller};
use thunderbolt::wire::Route;
use thunderbolt_model::{DeviceSpec, ModelConfig, Monitor, ThunderboltModel, pci_config};

fn main() {
    let cfg = ModelConfig {
        devices: vec![
            (1, DeviceSpec::dock().chain(DeviceSpec::dock())),
            (3, DeviceSpec::tbt3()),
        ],
        ..ModelConfig::default()
    };
    let pci = pci_config(&cfg);
    let config = Config::for_pci(PciKey::read_from(&pci)).expect("an NHI");
    println!(
        "board {} ({:?}), quirks {:?}",
        config.board.name, config.board.ops, config.quirks
    );
    let sim = Sim::new(ThunderboltModel::new(cfg), DMA_BASE);
    let tr = Route::ROOT.downstream(3).expect("route");
    sim.with_device(|m, _| m.connect_monitor(tr, 7, Monitor::HBR2_X4));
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
            "  router {id} at {} vendor {:#06x} device {:#06x} generation {} link {} Gb/s x{} TMU {:?}",
            r.route,
            r.header.vendor_id,
            r.header.device_id,
            r.generation,
            r.link_speed,
            r.link_width,
            r.tmu.mode
        );
    }
    let ids: Vec<_> = dom.topology().iter().map(|(id, _)| id).collect();
    for id in ids {
        sim.run(dom.authorize(&sim, &mut ctl, id))
            .expect("authorize");
    }
    for t in dom.tunnels() {
        println!(
            "  {:?} tunnel {:?} -> {:?}, {} paths, bandwidth {:?}",
            t.kind,
            t.src,
            t.dst,
            t.paths().len(),
            t.allocated
        );
    }
    println!(
        "  monitor on {tr}:7 fed by {:?}",
        sim.with_device(|m, _| m.display(tr, 7))
    );
    sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    sim.advance(ms(10));
    let c = sim.run(dom.process(&sim, &mut ctl)).expect("unplug");
    println!(
        "after unplug: {c:?}; {} router(s) left",
        dom.topology().len()
    );
    let c = sim.run(dom.suspend(&sim, &mut ctl)).expect("suspend");
    println!(
        "suspended: {c:?}; Thunderbolt 3 device asleep: {}",
        sim.with_device(|m, _| m.asleep(tr))
    );
    println!("model: {:?}", sim.with_device(|m, _| m.stats()));
    assert!(sim.with_device(|m, _| m.violations().is_empty()));
}
