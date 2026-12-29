//! The whole stack with no operating system underneath: `halos-smartpqi`
//! driving the PQI controller model through `halos-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively).
//!
//!     cargo build -p halos-smartpqi-model --example smartpqi_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/smartpqi_wasm_demo.wasm

#![allow(clippy::many_single_char_names)]

use hw::bytes::DmaBytes;
use hw::{DmaBuffer, PciId, PciKey, Segment};
use scsi::{Command, Inquiry};
use sim::{DMA_BASE, Sim};
use smartpqi::ctrl::{CONTROLLER_MEMORY, Config, Controller, FlushEvent};
use smartpqi::io::{CONTROL_IDS, ErrorBuffer, IoQueue, Request};
use smartpqi::quirks::PQI;
use smartpqi::wire::ERROR_ELEMENT_BYTES;
use smartpqi::wire::bmic::{Device, LunList};
use smartpqi_model::{BAR_LEN, ModelConfig, PqiModel};

fn main() {
    let sim = Sim::new(PqiModel::new(ModelConfig::default()), DMA_BASE);
    sim.set_tracing(false);
    let key = PciKey::new(PQI).with_subsystem(PciId::new(0x9005, 0x0800));
    let cfg = Config::for_pci(key, BAR_LEN).expect("pqi_pci_id_table binds");
    let mut ctrl =
        Controller::new(sim.mmio(), sim.alloc(CONTROLLER_MEMORY, 4096), cfg).expect("attach");
    sim.run(ctrl.handoff(&sim)).expect("SIS handoff");
    let d = *ctrl.detected();
    println!(
        "SIS ready after {:?}: product {:#x} rev {}, {} outstanding, {} SG entries",
        sim.now().since(sim::Instant::ZERO),
        d.product_id,
        d.product_revision,
        d.max_outstanding,
        d.io.sg_tablesize
    );
    let errs = ErrorBuffer::new(sim.alloc(128 * ERROR_ELEMENT_BYTES, 4096), 128).expect("errors");
    sim.run(ctrl.enter_pqi_mode(&sim, &errs)).expect("PQI mode");
    let mut buf = sim.alloc(8192, 4096);
    let cap = sim
        .run(ctrl.report_device_capability(&sim, &mut buf))
        .expect("capability");
    println!(
        "PQI mode: {} IQs, {} OQs, IU up to {} bytes",
        cap.max_inbound_queues, cap.max_outbound_queues, cap.max_inbound_iu_length
    );
    sim.run(ctrl.create_control_queues(&sim))
        .expect("control queues");
    let f = sim
        .run(ctrl.process_config_table(&sim))
        .expect("config table");
    println!("firmware features enabled: {:#x}", f.0);
    let geo = ctrl.geometry();
    let mut q = IoQueue::new(
        ctrl.mmio_handle(),
        sim.alloc(geo.layout(32, 16).bytes(), 4096),
        &geo,
        32,
        16,
        0,
        CONTROL_IDS,
    )
    .expect("queue");
    let c = sim
        .run(ctrl.create_queue_group(&sim, &mut q))
        .expect("queue group");
    println!(
        "queue group: RAID IQ {}, AIO IQ {}, OQ {} ({} + {} elements)",
        c.raid_iq, c.aio_iq, c.oq, geo.iq_elements, geo.oq_elements
    );
    sim.run(ctrl.start(&sim, 0)).expect("start");
    let routed = sim
        .run(ctrl.enable_events(&sim, &errs, &mut buf))
        .expect("events");
    println!("{routed} event types routed to the event queue");

    let mut devices = Vec::new();
    for physical in [false, true] {
        let fmt = sim
            .run(ctrl.report_luns(&sim, &errs, &mut buf, physical))
            .expect("report luns");
        buf.sync_for_cpu(0, buf.len());
        let bytes = DmaBytes(&buf);
        let l = LunList::new(&bytes, fmt);
        devices.extend(l.iter().filter_map(Device::from_entry));
    }
    for dev in &devices {
        let d = sim.alloc(512, 512);
        let tag = q
            .submit(
                &sim,
                &Request::to(
                    dev,
                    0,
                    30,
                    Command::inquiry(36),
                    &[Segment::new(d.bus_addr(), 36)],
                ),
            )
            .expect("submit");
        sim.advance(core::time::Duration::from_millis(1));
        let done: Vec<_> = q.completions(&sim, &errs).collect();
        assert_eq!(done.len(), 1);
        assert_eq!(done[0].tag, tag);
        d.sync_for_cpu(0, 36);
        let inq = Inquiry::parse(&DmaBytes(&d)).expect("inquiry");
        println!(
            "  bus {} {:#018x}: {} {} via {}",
            dev.bus,
            dev.addr.as_u64(),
            String::from_utf8_lossy(&inq.vendor).trim(),
            String::from_utf8_lossy(&inq.product).trim(),
            if dev.aio_handle().is_some() {
                "AIO"
            } else {
                "RAID"
            }
        );
    }

    // A block written and read back on each device.
    for (i, dev) in devices.iter().enumerate() {
        let mut src = sim.alloc(4096, 4096);
        let pattern: Vec<u8> = (0..4096u32).map(|b| (b as u8) ^ (i as u8)).collect();
        src.write_bytes(0, &pattern);
        src.sync_for_device(0, 4096);
        q.submit(
            &sim,
            &Request::to(
                dev,
                0,
                30,
                Command::write10(64, 8, false, 512),
                &[Segment::new(src.bus_addr(), 4096)],
            ),
        )
        .expect("write");
        sim.advance(core::time::Duration::from_millis(1));
        assert!(q.completions(&sim, &errs).all(|c| c.outcome.is_good()));
        let dst = sim.alloc(4096, 4096);
        q.submit(
            &sim,
            &Request::to(
                dev,
                0,
                30,
                Command::read10(64, 8, false, 512),
                &[Segment::new(dst.bus_addr(), 4096)],
            ),
        )
        .expect("read");
        sim.advance(core::time::Duration::from_millis(1));
        assert!(q.completions(&sim, &errs).all(|c| c.outcome.is_good()));
        dst.sync_for_cpu(0, 4096);
        let mut back = vec![0u8; 4096];
        dst.read_bytes(0, &mut back);
        assert_eq!(back, pattern);
    }
    println!("4 KiB written and read back on {} devices", devices.len());
    sim.run(ctrl.shutdown(&sim, &errs, &mut buf, FlushEvent::Shutdown))
        .expect("shutdown");
    println!("cache flushed, PQI reset; {:?}", ctrl.state());
}
