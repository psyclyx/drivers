//! The whole stack with no operating system underneath: `halos-megaraid-sas`
//! driving the controller model through `halos-sim` (gen2 MFI, then an
//! Aero Fusion controller with two reply queues), built for
//! `wasm32-wasip1` and run under wasmtime (or natively).
//!
//!     cargo build -p halos-megaraid-sas-model --example megaraid_sas_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/megaraid_sas_wasm_demo.wasm

#![allow(clippy::many_single_char_names)]

use core::time::Duration;

use hw::{PciId, PciKey, Segment};
use megaraid_sas::ctrl::{Config, Controller};
use megaraid_sas::io::{IoQueue, Request, Target, frame_pool_bytes};
use megaraid_sas::quirks::{LSI_LOGIC, id};
use megaraid_sas::regs::FwState;
use megaraid_sas::wire::dcmd::LD_LIST_SIZE;
use megaraid_sas_model::{BootStep, MegasasModel, ModelConfig};
use scsi::{Command, Inquiry, ReadCapacity10};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn main() {
    let m = ModelConfig {
        boot: vec![
            BootStep {
                state: FwState::FwInit,
                lasts: Duration::from_millis(300),
            },
            BootStep {
                state: FwState::Operational,
                lasts: Duration::from_millis(10),
            },
        ],
        ..ModelConfig::default()
    };
    let sim = Sim::new(MegasasModel::new(m), DMA_BASE);
    sim.set_tracing(false);
    let cfg = Config::for_pci(PciKey::new(PciId::new(LSI_LOGIC, id::SAS0079GEN2))).expect("binds");
    let mut ctrl = Controller::new(sim.mmio(), sim.alloc(256, 256), cfg).expect("attach");
    sim.run(ctrl.make_ready(&sim)).expect("ready");
    let geo = ctrl.geometry();
    println!(
        "firmware READY after {:?}: {} commands, {} SGEs, {:?} SGLs",
        sim.now().since(sim::Instant::ZERO),
        geo.fw_cmds,
        geo.max_sge,
        geo.sge
    );
    let mut q = IoQueue::new(
        ctrl.mmio_handle(),
        sim.alloc(frame_pool_bytes(16), 256),
        sim.alloc(geo.reply_queue_bytes(), 64),
        &geo,
        16,
    )
    .expect("queue");
    sim.run(ctrl.init_firmware(&sim, q.reset())).expect("init");
    let mut buf = sim.alloc(LD_LIST_SIZE.max(8192), 4096);
    let info = sim.run(ctrl.ctrl_info(&sim, &mut buf)).expect("ctrl info");
    println!("controller: {}", String::from_utf8_lossy(info.product()));
    ctrl.start(&sim).expect("start");
    let lds = sim.run(ctrl.ld_list(&sim, &mut buf)).expect("ld list");
    println!("logical drives: {:?}", lds.iter().collect::<Vec<_>>());

    let mut io = |cmd: Command, data: &sim::SimDma<MegasasModel>, len: u32| {
        let seg = [Segment::new(data.bus_addr(), len)];
        let tag = q
            .submit(
                &sim,
                &Request {
                    target: Target::Logical(0),
                    lun: 0,
                    command: cmd,
                    data: &seg,
                },
            )
            .expect("submit");
        sim.advance(Duration::from_millis(1));
        let c = q.completions(&sim).next().expect("completion");
        assert_eq!(c.tag, tag);
        assert!(c.outcome.is_good(), "{c:?}");
    };
    let d = sim.alloc(4096, 4096);
    io(Command::inquiry(36), &d, 36);
    d.sync_for_cpu(0, 36);
    let mut b = [0u8; 36];
    d.read_bytes(0, &mut b);
    let inq = Inquiry::parse(&b[..]).expect("inquiry");
    println!(
        "LD 0: {} {}",
        String::from_utf8_lossy(&inq.vendor),
        String::from_utf8_lossy(&inq.product)
    );
    io(Command::read_capacity10(), &d, 8);
    d.sync_for_cpu(0, 8);
    let mut c = [0u8; 8];
    d.read_bytes(0, &mut c);
    let cap = ReadCapacity10::parse(&c[..]).expect("capacity");
    println!(
        "LD 0: {} blocks of {}",
        u64::from(cap.last_lba) + 1,
        cap.block_len
    );

    let mut w = sim.alloc(4096, 4096);
    let pattern: Vec<u8> = (0..4096u32).map(|i| (i * 13) as u8).collect();
    w.write_bytes(0, &pattern);
    w.sync_for_device(0, 4096);
    io(Command::write10(100, 8, false, 512), &w, 4096);
    let r = sim.alloc(4096, 4096);
    io(Command::read10(100, 8, false, 512), &r, 4096);
    r.sync_for_cpu(0, 4096);
    let mut back = vec![0u8; 4096];
    r.read_bytes(0, &mut back);
    assert_eq!(back, pattern);
    println!("wrote and read back 8 blocks at LBA 100: ok");
    fusion();
}

/// The same over the Fusion interface: IOC INIT, two reply queues, one
/// command on each.
fn fusion() {
    use megaraid_sas::fusion::{FusionGeometry, FusionQueue, FusionQueues, QueueShape};
    use megaraid_sas::quirks::AdapterType;
    use megaraid_sas::transport::{FIRST_QUEUE_SMID, FUSION_CONTROL_BYTES, SMID_HEAD_BYTES};
    use megaraid_sas_model::FusionModel;

    let sim = Sim::new(
        MegasasModel::new(ModelConfig::fusion(FusionModel::new(AdapterType::Aero))),
        DMA_BASE,
    );
    sim.set_tracing(false);
    let cfg = Config::for_pci(PciKey::new(PciId::new(LSI_LOGIC, 0x10e2))).expect("binds");
    let control = sim.alloc(FUSION_CONTROL_BYTES, 4096);
    let head = sim.alloc(SMID_HEAD_BYTES, 256);
    let mut ctrl = Controller::fusion(sim.mmio(), head, control, cfg).expect("attach");
    sim.run(ctrl.make_ready(&sim)).expect("ready");
    let geo = ctrl.geometry().expect("geometry");
    let frames: Vec<_> = (0..2)
        .map(|_| sim.alloc(FusionGeometry::frames_bytes(8), 256))
        .collect();
    assert_eq!(frames[0].bus_addr(), geo.frames_at(FIRST_QUEUE_SMID));
    let mut qs: Vec<_> = frames
        .into_iter()
        .enumerate()
        .map(|(i, f)| {
            let shape = QueueShape {
                msix: i as u8,
                slots: 8,
                timeout_s: 90,
            };
            let sgl = sim.alloc(FusionGeometry::sgl_bytes(8), 64);
            let reply = sim.alloc(geo.reply_queue_bytes(), 16);
            FusionQueue::new(ctrl.mmio_handle(), f, sgl, reply, &geo, shape).expect("queue")
        })
        .collect();
    let mut all = FusionQueues::new(&mut qs, true);
    sim.run(ctrl.init_firmware(&sim, all.reset()))
        .expect("IOC INIT");
    all.set_atomic(ctrl.atomic_descriptors());
    ctrl.start(&sim).expect("start");
    println!(
        "Fusion (Aero): {} commands, reply depth {}, {} queues, RDPQ {}, atomic descriptors {}",
        geo.max_fw_cmds,
        geo.reply_depth,
        geo.reply_queues,
        geo.rdpq,
        ctrl.atomic_descriptors()
    );
    let d = sim.alloc(4096, 4096);
    for q in &mut qs {
        let seg = [Segment::new(d.bus_addr(), 4096)];
        let req = Request {
            target: Target::Logical(0),
            lun: 0,
            command: Command::read10(0, 8, false, 512),
            data: &seg,
        };
        let tag = q.submit(&sim, &req).expect("submit");
        sim.advance(Duration::from_millis(1));
        let c = q.completions(&sim).next().expect("completion");
        assert_eq!((c.tag, c.queue), (tag, q.msix()));
        assert!(c.outcome.is_good(), "{c:?}");
    }
    println!("one read on each reply queue: ok");
}
