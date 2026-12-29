//! The whole stack with no operating system underneath: `halos-amd-iommu`
//! driving the AMD IOMMU model through `halos-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-amd-iommu-model --example amd_iommu_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/amd_iommu_wasm_demo.wasm

use amd_iommu::wire::ivrs::{Ivrs, devid, example};
use amd_iommu::wire::{Flush, Perms};
use amd_iommu::{CmdBuffer, Config, Controller, Cpu, DeviceTable, Domain, EventLog};
use amd_iommu_model::{AmdIommuModel, CAP_OFFSET, ModelConfig};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn main() {
    let table = example();
    let ivrs = Ivrs::parse(&table).expect("IVRS table");
    let unit_desc = ivrs.units().next().expect("one IVHD");
    println!(
        "IVRS: IVHD type {:#x}, IOMMU {} at {:#x}, cap at {:#x}, last device id {:#x}",
        unit_desc.kind,
        amd_iommu::wire::Bdf(unit_desc.devid),
        unit_desc.mmio_base,
        unit_desc.cap_ptr,
        ivrs.last_devid(0).unwrap().unwrap()
    );

    let mcfg = ModelConfig::qemu();
    let cs = AmdIommuModel::config_space(&mcfg);
    let sim = Sim::new(AmdIommuModel::new(mcfg), DMA_BASE);
    sim.set_tracing(false);
    let cfg = Config::for_pci(hw::PciKey::read_from(&cs), Cpu::default())
        .expect("an IOMMU function")
        .with_ivrs(&ivrs, &unit_desc)
        .expect("IVRS facts");
    // A small segment keeps the demo's device table at 8 KiB.
    let cfg = Config {
        last_devid: 0xff,
        ..cfg
    };
    let mut ctrl = Controller::new(sim.mmio(), cfg).expect("IOMMU");
    ctrl.init_pci(&sim, &cs, u16::from(CAP_OFFSET))
        .expect("capability");
    let unit = ctrl.unit();
    println!(
        "AMD-Vi: EFR {:#x}, {} host levels, {:?}-bit IOVAs, invalidate-all {}, NpCache {}",
        ctrl.features().raw(),
        ctrl.features().host_levels().unwrap(),
        unit.va_bits,
        unit.features.invalidate_all(),
        unit.np_cache
    );
    sim.run(ctrl.handoff(&sim)).expect("handoff");
    let mut dt = DeviceTable::new(sim.alloc(8192, 4096), unit.last_devid, false).expect("table");
    let mut cmd = CmdBuffer::new(
        sim.mmio(),
        sim.alloc(8192, 4096),
        sim.alloc(8, 8),
        cfg.timeouts,
    )
    .expect("command buffer");
    let mut log = EventLog::new(sim.mmio(), sim.alloc(8192, 4096)).expect("event log");
    sim.run(ctrl.enable(&sim, &dt, &mut cmd, &mut log))
        .expect("enable");

    let dev = devid(0, 4, 0);
    let mut dom = Domain::new(sim.alloc(8 * 4096, 4096), 2, 3, &unit).expect("domain");
    let data = sim.alloc(4096, 4096);
    let iova = 0xdead_0000;
    let f = dom
        .map(&sim, iova, data.bus_addr().0, 4096, Perms::RW)
        .expect("map")
        .unwrap_or(Flush::NONE);
    let f = f
        .merge(
            dt.attach(&sim, dev, dom.domid(), dom.mode(), dom.root())
                .expect("attach"),
        )
        .unwrap_or(Flush::dte(dev));
    sim.run(cmd.invalidate(&sim, &f)).expect("flush");

    sim.with_device(|m, cx| m.dma_write(cx, dev, iova + 0x10, b"hello through AMD-Vi"))
        .expect("translated DMA");
    let mut got = [0u8; 20];
    data.sync_for_cpu(0x10, 20);
    data.read_bytes(0x10, &mut got);
    println!(
        "device {} wrote via IOVA {iova:#x} -> {:#x}: {:?}",
        amd_iommu::wire::Bdf(dev),
        data.bus_addr().0 + 0x10,
        core::str::from_utf8(&got).unwrap()
    );
    let _ = sim.with_device(|m, cx| m.dma_write(cx, dev, 0xbad_0000, b"x"));
    log.drain(&sim, |e| println!("{e}")).expect("event log");
    sim.run(ctrl.disable(&sim)).expect("disable");
    println!("disabled; state {:?}", ctrl.state());
}
