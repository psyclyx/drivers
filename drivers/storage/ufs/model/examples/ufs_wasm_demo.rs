//! The whole stack with no operating system underneath: `halos-ufs` driving
//! the UFS host controller and device model through `halos-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-ufs-model --example ufs_wasm_demo --target wasm32-wasip1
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
    let sim = Sim::new(
        UfsModel::new(ModelConfig {
            rpmb_units: [1, 0, 0, 0],
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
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

    maintenance(&sim, &ctrl, &mut list, &mut dev, &info);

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

fn maintenance<M: hw::Mmio>(
    s: &Sim<UfsModel>,
    c: &Controller<M>,
    q: &mut impl ufs::service::ScsiQueue,
    dev: &mut DevCmdSlot<sim::SimDma<UfsModel>>,
    info: &ufs::DeviceInfo,
) {
    use rpmb::Frame;
    use rpmb_model::fixture_tag;
    use ufs::service::{Power, Slot};
    let mut slot = Slot::new(s.alloc(4096, 4096));
    let mut units = [scsi::Lun::default(); 8];
    assert_eq!(s.run(slot.report_luns(c, s, q, &mut units)).unwrap(), 1);
    let unit = s.run(c.read_unit_desc(s, dev, q, 0)).unwrap();
    let disk = s.run(slot.probe_disk(c, s, q, info, &unit)).unwrap();
    s.run(slot.unmap(c, s, q, &disk, &[scsi::unmap::Extent { lba: 8, blocks: 1 }]))
        .unwrap();
    s.run(slot.flush(c, s, q, 0)).unwrap();
    let regions = s.run(c.rpmb_regions(s, dev, q, info)).unwrap();
    let geometry = regions.geometry(0).unwrap();
    s.with_device(|m, _| m.rpmb(0).unwrap().set_provider(fixture_tag));
    let request = [Frame::counter_request([1; 16])];
    let mut response = [Frame::EMPTY];
    let plan = s
        .run(slot.route_rpmb(c, s, q, geometry, &request, &mut response))
        .unwrap();
    assert_eq!(
        plan.verify(&response, |f, t| fixture_tag(f) == *t)
            .unwrap()
            .counter,
        Some(0)
    );
    let mut device = c.maintenance(s, dev, q, info).unwrap();
    assert_eq!(s.run(device.health()).unwrap().pre_eol, 1);
    s.run(device.set_auto_bkops(true)).unwrap();
    let mut time = ufs::maintenance::Rtc::new(info);
    s.run(device.update_rtc(&mut time, 1_710_000_000)).unwrap();
    s.run(slot.set_power(c, s, q, Power::Sleep)).unwrap();
    s.run(slot.set_power(c, s, q, Power::Active)).unwrap();
    println!("legacy LU and discard verified, RPMB counter checked, sleep and resume completed");
}
