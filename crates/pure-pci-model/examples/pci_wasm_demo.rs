//! The whole stack with no operating system underneath: `pure-pci`
//! enumerating, sizing and assigning a PCIe hierarchy modelled by
//! `pure-pci-model` behind an ECAM window, then hot-adding a card, built
//! for `wasm32-wasip1` and run under wasmtime (or natively).
//!
//!     cargo build -p pure-pci-model --example pci_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/pci_wasm_demo.wasm

use pure_hw::PciId;
use pure_pci::assign::{self, HostWindows};
use pure_pci::bus::{Bdf, Ecam};
use pure_pci::ctrl::{Config, Controller};
use pure_pci::hotplug::SlotPort;
use pure_pci::topology::{Topology, WindowKind};
use pure_pci::wire::Range;
use pure_pci::wire::bar::BarKind;
use pure_pci::wire::hotplug::Slot;
use pure_pci::wire::pcie::PortType;
use pure_pci_model::{Fault, ModelConfig, PciModel, Spec};
use pure_sim::{BusAddr, Sim};

fn main() {
    let mut m = PciModel::new(ModelConfig::default());
    let root = m.root();
    m.add(
        root,
        0,
        0,
        Spec::endpoint(PciId::new(0x8086, 0x29c0), 0x06_0000),
    );
    m.add(
        root,
        1,
        0,
        Spec::endpoint(PciId::new(0x8086, 0x10d3), 0x02_0000)
            .bar(0, BarKind::Mem32 { prefetch: false }, 0x2_0000)
            .bar(2, BarKind::Io, 32)
            .msi(0, true),
    );
    let slot = m.add(
        root,
        2,
        0,
        Spec::bridge(PciId::new(0x1b36, 0x000c)).pcie(
            PortType::RootPort,
            0x8001,
            0x0010_0011,
            Some(0x0010_007b),
        ),
    );
    let nvme = Spec::endpoint(PciId::new(0x1b36, 0x0010), 0x01_0802)
        .bar(0, BarKind::Mem64 { prefetch: false }, 0x4000)
        .msix(8, 0, 0x2000, 0x3000)
        .pcie(PortType::Endpoint, 0x1000_0001, 0x11, None);
    m.add(m.child(slot), 0, 0, nvme);
    let len = m.ecam_len();
    let sim = Sim::new(m, BusAddr(0));
    sim.set_tracing(false);
    let host = HostWindows {
        io: Some(Range::new(0x1000, 0xffff)),
        mem: Some(Range::new(0xc000_0000, 0xfebf_ffff)),
        pref: Some(Range::new(0x80_0000_0000, 0xff_ffff_ffff)),
        pref_is_64: true,
    };
    let ctrl = Controller::new(Ecam::with_len(sim.mmio(), len), Config::new(0, 0xff, host))
        .expect("attach");
    let mut topo = Topology::<32>::new();
    let out = sim.run(ctrl.bring_up(&sim, &mut topo)).expect("bring up");
    println!(
        "pci: {} functions, {} resources assigned",
        topo.len(),
        out.assigned
    );
    let list = |topo: &Topology<32>| {
        for f in topo.iter() {
            println!(
                "  {} [{:04x}:{:04x}] class {:06x}{}",
                f.bdf,
                f.id().vendor,
                f.id().device,
                f.header.class,
                f.bridge.map_or(String::new(), |b| format!(
                    " -> bus {:02x}-{:02x}",
                    b.buses.secondary, b.buses.subordinate
                ))
            );
            for (i, r) in f.resources() {
                if let Some(x) = r.range() {
                    println!("      BAR{i} {:?} {:#x}-{:#x}", r.kind, x.start, x.end);
                }
            }
        }
    };
    list(&topo);
    // Hot-add: the slot starts empty; a card arrives.
    let port_idx = topo.index_of(Bdf::new(0, 2, 0)).unwrap();
    let port = *topo.get(port_idx).unwrap();
    let mut sp = SlotPort::new(
        ctrl.function(port.bdf),
        port.pcie.unwrap(),
        *ctrl.timeouts(),
    )
    .expect("slot");
    let mut state = Slot::new(sp.caps(), sp.init());
    sim.with_device(|m, _| m.inject(Fault::Insert(slot)));
    let mut pfd = false;
    let ev = sp.poll_events(&mut pfd).unwrap();
    let _ = state.presence_or_link_change(ev.events, sp.card_present(), sp.link_active());
    sim.run(sp.enable_slot(&sim, &mut pfd)).expect("slot on");
    let _ = state.enable_done(true);
    sim.run(pure_pci::enumerate::rescan_bridge(
        &sim,
        ctrl.space(),
        port_idx,
        ctrl.config(),
        &mut topo,
    ))
    .expect("rescan");
    assign::assign_below(&mut topo, port_idx, &ctrl.config().assign);
    ctrl.program(&topo).expect("program");
    let w = port.bridge.unwrap().windows[WindowKind::Mem.index()]
        .range
        .unwrap();
    println!(
        "pci: slot powered, card configured in {:#x}-{:#x}:",
        w.start, w.end
    );
    list(&topo);
    println!("virtual time: {:?}", sim.now());
}
