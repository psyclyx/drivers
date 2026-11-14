//! The whole stack with no operating system underneath: `pure-ahci` driving
//! the HBA model through `pure-sim`, built for `wasm32-wasip1` and run under
//! wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p pure-ahci-model --example ahci_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ahci_wasm_demo.wasm

use core::time::Duration;
use pure_ahci::ctrl::{Config, Controller, DebounceTiming};
use pure_ahci::port::{Port, Segment};
use pure_ahci::quirks::{self, PciIdentity, QEMU_ICH9};
use pure_ahci::wire::ata;
use pure_ahci_model::{AhciModel, ModelConfig};
use pure_sim::{BusAddr, DmaBuffer, Sim};

fn main() {
    let sim = Sim::new(
        AhciModel::new(ModelConfig {
            ncq_reverse: true,
            ..ModelConfig::default()
        }),
        BusAddr(0x1000_0000),
    );
    sim.set_tracing(false);
    let board = quirks::board_for(&PciIdentity::from_id(QEMU_ICH9)).expect("ICH9");
    let ctrl = Controller::new(sim.mmio(), Config::for_board(&board)).expect("attach");
    println!(
        "hba: AHCI {}.{:x}, {} ports (map {:#x}), {} slots, quirks {:?}",
        ctrl.version() >> 16,
        ctrl.version() & 0xffff,
        ctrl.port_map().count_ones(),
        ctrl.port_map(),
        ctrl.nr_cmd_slots(),
        ctrl.quirks()
    );

    let handoff = sim.run(ctrl.bios_handoff(&sim)).expect("handoff");
    sim.run(ctrl.reset(&sim)).expect("hba reset");
    println!(
        "hba reset done ({handoff:?}) after {:?} virtual",
        sim.now().since(pure_sim::Instant::ZERO)
    );

    let cfg = ctrl.port_config(0).expect("port 0");
    let l = cfg.layout;
    let cmd_list = sim.alloc(l.cmd_list_bytes(), 1024);
    let rx_fis = sim.alloc(l.rx_fis_bytes(), 256);
    let tables = sim.alloc(l.cmd_tables_bytes(), 128);
    let mut port = Port::new(cfg, sim.mmio(), cmd_list, rx_fis, tables).expect("port");
    sim.run(port.init(&sim)).expect("port init");

    let class = sim
        .run(port.reset_link(&sim, DebounceTiming::NORMAL))
        .expect("link reset");
    println!(
        "port 0: link {} (SStatus {:#x}), signature {:#010x} -> {class:?}",
        if port.link_online() { "up" } else { "down" },
        port.sstatus().raw(),
        port.signature()
    );

    let mut idbuf = sim.alloc(512, 512);
    let id = sim
        .run(port.identify(&sim, &mut idbuf, class))
        .expect("identify");
    println!(
        "identify: model {:?} serial {:?} fw {:?}, {} sectors of {} B, ATA-{}, LBA48 {}, NCQ depth {}, TRIM {}",
        String::from_utf8_lossy(id.model_str()),
        String::from_utf8_lossy(id.serial_str()),
        String::from_utf8_lossy(id.firmware_str()),
        id.sectors,
        id.logical_sector_size,
        id.major_version,
        id.lba48,
        id.queue_depth,
        id.trim
    );
    let dev = sim
        .run(port.configure(&sim, &id, quirks::vendor::INTEL))
        .expect("configure");
    println!(
        "configured: NCQ {} depth {}, FUA {}, max {} sectors, xfer {:#x}, quirks {:?}",
        dev.ncq, dev.queue_depth, dev.fua, dev.max_sectors, dev.xfer_mode, dev.quirks
    );
    port.thaw();

    // Four NCQ writes with distinct patterns, completed out of order by
    // the model, then read back and compared.
    let mut wbufs = Vec::new();
    for i in 0..4u32 {
        let mut b = sim.alloc(4096, 4096);
        let payload: Vec<u8> = (0..4096u32)
            .map(|k| ((k * 7 + i * 131) % 251) as u8)
            .collect();
        b.write_bytes(0, &payload);
        wbufs.push((b, payload));
    }
    let mut slots = Vec::new();
    for (i, (b, _)) in wbufs.iter().enumerate() {
        let cmd = ata::write_fpdma(64 + i as u64 * 8, 8, false).expect("cmd");
        let slot = port.reserve().expect("slot");
        port.issue(&sim, slot, &cmd, &[Segment::new(b.bus_addr(), 4096)])
            .expect("issue");
        slots.push(slot);
    }
    println!(
        "issued 4 NCQ writes on tags {:?}",
        slots.iter().map(|s| s.0).collect::<Vec<_>>()
    );
    let mut done = Vec::new();
    while done.len() < 4 {
        sim.tick();
        done.extend(port.completions(&sim));
        sim.advance(Duration::from_micros(50));
    }
    for c in &done {
        println!("  write tag {} status {:#04x}", c.slot.0, c.status.0);
    }

    let mut rbufs = Vec::new();
    for i in 0..4u32 {
        let b = sim.alloc(4096, 4096);
        let cmd = ata::read_fpdma(64 + u64::from(i) * 8, 8).expect("cmd");
        let slot = port.reserve().expect("slot");
        port.issue(&sim, slot, &cmd, &[Segment::new(b.bus_addr(), 4096)])
            .expect("issue");
        rbufs.push(b);
    }
    let mut done = 0;
    while done < 4 {
        sim.tick();
        done += port
            .completions(&sim)
            .filter(pure_ahci::Completion::is_ok)
            .count();
        sim.advance(Duration::from_micros(50));
    }
    let mut all_equal = true;
    for ((_, payload), r) in wbufs.iter().zip(rbufs.iter()) {
        let mut back = vec![0u8; 4096];
        r.read_bytes(0, &mut back);
        all_equal &= back == *payload;
    }
    println!("read back matches: {all_equal}");

    sim.run(port.flush(&sim, dev.flush_ext)).expect("flush");
    println!("flush ok");

    let mut page = sim.alloc(512, 512);
    let mut bytes = [0u8; 512];
    ata::encode_trim_ranges(&mut bytes, 64, 32).expect("ranges");
    page.write_bytes(0, &bytes);
    let slot = port.reserve().expect("slot");
    port.issue(
        &sim,
        slot,
        &ata::dsm_trim(1).expect("trim"),
        &[Segment::new(page.bus_addr(), 512)],
    )
    .expect("issue");
    let mut trimmed = false;
    while !trimmed {
        sim.tick();
        trimmed = port.completions(&sim).any(|c| c.is_ok());
        sim.advance(Duration::from_micros(50));
    }
    println!("trim ok");

    sim.with_device(|m, _| {
        println!(
            "model: {} commands fetched, {} completed, {} NCQ, {} SDB FISes",
            m.stats.fetched, m.stats.completed, m.stats.ncq, m.stats.sdb_fises
        );
    });
    println!(
        "done, {:?} virtual elapsed",
        sim.now().since(pure_sim::Instant::ZERO)
    );
    assert!(all_equal);
}
