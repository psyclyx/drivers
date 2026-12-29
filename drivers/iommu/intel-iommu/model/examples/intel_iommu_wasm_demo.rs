//! The whole stack with no operating system underneath: `halos-intel-iommu`
//! driving the VT-d model through `halos-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-intel-iommu-model --example intel_iommu_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/intel_iommu_wasm_demo.wasm

use intel_iommu::wire::dmar::{Dmar, example};
use intel_iommu::wire::{ContextEntry, SourceId};
use intel_iommu::{Config, Controller, Domain, InvQueue, Perms, RootTable};
use intel_iommu_model::{IommuModel, ModelConfig};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn main() {
    let table = example();
    let dmar = Dmar::parse(&table).expect("DMAR table");
    let unit_desc = dmar.units().next().expect("one DRHD");
    println!(
        "DMAR: host address width {}, DRHD at {:#x} (include-all {})",
        dmar.host_address_width(),
        unit_desc.address,
        unit_desc.include_all()
    );

    let sim = Sim::new(IommuModel::new(ModelConfig::caching_mode()), DMA_BASE);
    sim.set_tracing(false);
    let mut ctrl = Controller::new(sim.mmio(), Config::LINUX).expect("unit");
    let caps = *ctrl.caps();
    println!(
        "VT-d {:?}, {}-bit, {} levels, caching mode {}, {} domains",
        caps.version(),
        caps.mgaw(),
        ctrl.agaw().levels(),
        caps.caching_mode(),
        caps.num_domains()
    );
    sim.run(ctrl.handoff(&sim)).expect("handoff");
    let unit = ctrl.unit();
    let mut root = RootTable::new(sim.alloc(4 * 4096, 4096)).expect("root");
    let mut q = InvQueue::new(
        sim.mmio(),
        sim.alloc(4096, 4096),
        sim.alloc(4, 4),
        &unit,
        ctrl.config().timeouts,
    )
    .expect("queue");
    sim.run(ctrl.enable_queue(&sim, &mut q)).expect("QIE");
    let f = sim.run(ctrl.set_root_table(&sim, &root)).expect("SRTP");
    sim.run(ctrl.invalidate_queued(&sim, &mut q, f))
        .expect("flush");

    let dev = SourceId::new(0, 3, 0);
    let mut dom = Domain::new(sim.alloc(8 * 4096, 4096), 2, &unit).expect("domain");
    let mut data = sim.alloc(4096, 4096);
    let iova = 0xdead_0000;
    let mut f = dom
        .map(&sim, iova, data.bus_addr().0, 4096, Perms::RW)
        .expect("map");
    f = f.merge(
        root.attach(&sim, &unit, dev, dom.context_entry())
            .expect("attach"),
        &caps,
    );
    let pt = ContextEntry::pass_through(1, caps.max_agaw().unwrap());
    f = f.merge(
        root.attach(&sim, &unit, SourceId::new(0, 2, 0), pt)
            .expect("pass-through"),
        &caps,
    );
    println!("owed after map + attach: {f:?}");
    sim.run(ctrl.invalidate_queued(&sim, &mut q, f))
        .expect("flush");
    sim.run(ctrl.enable_translation(&sim)).expect("TE");

    sim.with_device(|m, cx| m.dma_write(cx, dev, iova + 0x10, b"through the IOMMU"))
        .expect("translated write");
    let mut got = [0u8; 17];
    data.sync_for_cpu(0x10, 17);
    data.read_bytes(0x10, &mut got);
    println!(
        "device wrote IOVA {:#x} -> PA {:#x}: {:?}",
        iova + 0x10,
        data.bus_addr().0 + 0x10,
        core::str::from_utf8(&got).unwrap()
    );
    let _ = sim.with_device(|m, cx| m.dma_write(cx, dev, 0x1234_5000, b"stray"));
    for fault in ctrl.take_faults().faults() {
        println!("fault: {fault}");
    }
    data.write_bytes(0, &[0; 4]);
    let f = dom.unmap(iova, 4096).expect("unmap");
    sim.run(ctrl.invalidate_queued(&sim, &mut q, f))
        .expect("flush");
    sim.run(ctrl.disable_translation(&sim)).expect("TE off");
    sim.run(ctrl.disable_queue(&sim)).expect("QIE off");
    println!(
        "translation off; model stats: {:?}",
        sim.with_device(|m, _| m.stats())
    );
}
