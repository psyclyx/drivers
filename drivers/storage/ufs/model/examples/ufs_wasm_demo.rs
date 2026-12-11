//! The whole stack with no operating system underneath: `pure-ufs` driving
//! the UFS host controller and device model through `pure-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p pure-ufs-model --example ufs_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ufs_wasm_demo.wasm

use core::time::Duration;

use scsi::Command;
use sim::{DMA_BASE, DmaBuffer, Sim};
use ufs::ctrl::{Config, Controller, McqQueues};
use ufs::quirks::QEMU_UFS;
use ufs::{DevCmdSlot, PciKey, Queue, Quirks, Segment, TaskList, TransferList, utmrl_bytes};
use ufs_model::{ModelConfig, UfsModel};

fn main() {
    // Legacy single-doorbell controller.
    let sim = Sim::new(UfsModel::new(ModelConfig::default()), DMA_BASE);
    sim.set_tracing(false);
    let cfg = Config {
        use_mcq: false,
        ..Config::for_pci(PciKey::new(QEMU_UFS)).expect("in ufshcd_pci_tbl")
    };
    let mut ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    let lc = ctrl.list_config(8).expect("legacy doorbell");
    let mut list = TransferList::new(
        lc,
        sim.mmio(),
        sim.alloc(lc.utrl_bytes(), 1024),
        sim.alloc(lc.ucd_bytes(), 128),
    )
    .expect("list");
    let n = ctrl.nutmrs();
    let mut tasks = TaskList::new(
        n,
        ctrl.quirks(),
        sim.mmio(),
        sim.alloc(utmrl_bytes(n), 1024),
    )
    .expect("tasks");
    let mut dev = ctrl
        .dev_cmd_slot(sim.alloc(DevCmdSlot::<sim::SimDma<UfsModel>>::BYTES, 128))
        .expect("dev slot");
    let info = sim
        .run(ctrl.bring_up(&sim, &mut list, &mut dev, &mut tasks))
        .expect("bring up");
    println!(
        "UFSHCI {:#x}: device {:?} spec {:#06x}, link gear {} x{} after {:?} virtual",
        ctrl.version(),
        info.model(),
        info.device.spec_version,
        ctrl.pwr_info().gear_rx,
        ctrl.pwr_info().lane_rx,
        sim.now().since(sim::Instant::ZERO)
    );

    let mut out = sim.alloc(4096, 4096);
    let pattern: Vec<u8> = (0..4096u32).map(|i| (i * 7 + 3) as u8).collect();
    out.write_bytes(0, &pattern);
    let back = sim.alloc(4096, 4096);
    for cmd in [
        (Command::write10(8, 1, false, 4096), &out),
        (Command::read10(8, 1, false, 4096), &back),
    ] {
        let tag = list.reserve().expect("tag");
        list.issue(
            &sim,
            tag,
            0,
            &cmd.0,
            false,
            &[Segment::new(cmd.1.bus_addr(), 4096)],
        )
        .expect("issue");
        sim.advance(Duration::from_millis(1));
        let c = list.take(&sim, tag).expect("completion");
        assert!(c.outcome(Quirks::NONE).is_good(), "{c:?}");
    }
    let mut got = vec![0u8; 4096];
    back.read_bytes(0, &mut got);
    assert_eq!(got, pattern);
    println!("legacy: wrote and read back 4 KiB at LBA 8: equal");

    // MCQ controller, two hardware queues.
    let sim = Sim::new(UfsModel::new(ModelConfig::mcq()), DMA_BASE);
    sim.set_tracing(false);
    let mut ctrl = Controller::new(
        sim.mmio(),
        Config::for_pci(PciKey::new(QEMU_UFS)).expect("in table"),
    )
    .expect("attach");
    let mut qs: Vec<_> = (0..2u8)
        .map(|i| {
            let c = ctrl.mcq_queue_config(i, i * 8, 8, 8).expect("queue config");
            ufs::HwQueue::new(
                c,
                sim.mmio(),
                sim.alloc(c.sq_bytes(), 1024),
                sim.alloc(c.cq_bytes(), 1024),
                sim.alloc(c.ucd_bytes(), 128),
            )
            .expect("queue")
        })
        .collect();
    let mut tasks = TaskList::new(
        n,
        ctrl.quirks(),
        sim.mmio(),
        sim.alloc(utmrl_bytes(n), 1024),
    )
    .expect("tasks");
    let mut dev = ctrl
        .dev_cmd_slot(sim.alloc(DevCmdSlot::<sim::SimDma<UfsModel>>::BYTES, 128))
        .expect("dev slot");
    sim.run(ctrl.bring_up(
        &sim,
        &mut McqQueues { queues: &mut qs },
        &mut dev,
        &mut tasks,
    ))
    .expect("mcq bring up");
    let back = sim.alloc(4096, 4096);
    let tag = qs[1].reserve().expect("tag");
    qs[1]
        .issue(
            &sim,
            tag,
            0,
            &Command::read10(0, 1, false, 4096),
            false,
            &[Segment::new(back.bus_addr(), 4096)],
        )
        .expect("issue");
    sim.advance(Duration::from_millis(1));
    let c: Vec<_> = qs[1].completions(&sim).collect();
    assert_eq!(c.len(), 1);
    assert!(c[0].outcome(Quirks::NONE).is_good());
    println!("mcq: read on hardware queue 1, tag {}: good", c[0].tag.0);
}
