//! The whole driver with no operating system underneath: `halos-ice`'s
//! controller, admin queue and LAN queues driving the E810 model and its
//! minimal firmware through `halos-sim`, built for `wasm32-wasip1` and run
//! under wasmtime (or natively). Reset, discovery, a DDP package
//! download, the PF VSI and its Tx scheduler branch, a queue pair, link
//! events, then a frame each way and a cable pull.
//!
//!     cargo build -p halos-ice-model --example ice_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ice_wasm_demo.wasm

use core::time::Duration;

use hw::{PciKey, Segment};
use ice::cq::ControlQueue;
use ice::ctrl::{Config, Controller, LinkEvent};
use ice::regs::ADMINQ;
use ice::rx::{Rx, RxOptions, RxQueue};
use ice::tx::{TxFlags, TxQueue};
use ice_model::{IceModel, ModelConfig, pci_id, pkg};
use libie::cq::Geometry;
use sim::{DmaBuffer, Instant, Sim};

const RING: u32 = 64;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn main() {
    let mcfg = ModelConfig::default();
    let sim: Sim<IceModel> = Sim::new(IceModel::new(mcfg.clone()), sim::DMA_BASE);
    let cfg = Config::for_pci(PciKey::new(pci_id(mcfg.device))).expect("an E810");
    let geo = Geometry {
        sq_len: 32,
        rq_len: 32,
        sq_buf: 4096,
        rq_buf: 1024,
        ..ice::cq::ADMIN
    };
    let aq = ControlQueue::new(
        ADMINQ,
        sim.alloc(geo.sq_bytes(), 4096),
        sim.alloc(geo.rq_bytes(), 4096),
        geo,
    )
    .expect("admin queue");
    let mut ctrl = Controller::new(sim.mmio(), aq, cfg).expect("attach");
    sim.run(ctrl.reset(&sim)).expect("reset");
    let fw = ctrl.detected().fw;
    println!(
        "firmware {}.{}.{} API {}.{}",
        fw.fw_major, fw.fw_minor, fw.fw_patch, fw.api_major, fw.api_minor
    );
    sim.run(ctrl.discover(&sim)).expect("discover");
    let d = ctrl.detected();
    println!(
        "PF {} port {} MAC {} | {} queues, {} vectors | scheduler {} layers, entry {}",
        d.pf_id,
        d.port.lport,
        mac_str(&d.mac),
        d.func_caps.common.num_txq,
        d.func_caps.common.num_msix_vectors,
        d.sched.res.layers,
        d.sched.sw_entry_layer
    );
    let blob = pkg::default_package();
    let load = sim.run(ctrl.load_package(&sim, &blob)).expect("package");
    println!(
        "DDP package {} active ({:?}, {} buffers)",
        load.active.ver, load.state, load.buffers
    );
    let v = sim.run(ctrl.add_vsi(&sim, 0, 1)).expect("vsi");
    println!("VSI {} with queue group node {:#x}", v.num, v.qgrp);

    let mut tx = TxQueue::new(
        sim.alloc(RING as usize * 16, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.max_ring(),
    )
    .expect("tx");
    let node = sim
        .run(ctrl.start_tx_queue(&sim, &mut tx))
        .expect("tx queue");
    println!("Tx queue 0 is scheduler leaf {:#x}", node.teid);
    let mut rx = RxQueue::new(
        sim.alloc(RING as usize * 32, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.max_ring(),
        RxOptions::default(),
    )
    .expect("rx");
    ctrl.configure_rx_queue(&sim, &rx).expect("rx context");
    let bufs: Vec<_> = (0..RING - 1).map(|_| sim.alloc(2048, 128)).collect();
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(&sim);
    sim.run(ctrl.enable_rx_queue(&sim, 0)).expect("rx enable");
    ctrl.map_queue_irq(0, 0, 1).expect("queue irq");
    ctrl.enable_misc_irq(0).expect("misc irq");
    let mut status = sim.run(ctrl.enable_link_events(&sim)).expect("link events");
    let setup = sim
        .run(ctrl.configure_link(&sim, true))
        .expect("PHY configuration");
    println!(
        "VLAN mode {}, RSS {:?}, PHY {setup:?}",
        if ctrl.detected().vlan.dvm {
            "double"
        } else {
            "single"
        },
        ctrl.detected().rss
    );
    while !status.up() {
        sim.advance(Duration::from_millis(10));
        if let LinkEvent::Up { .. } = ctrl.service(&sim).expect("service").link {
            status = ctrl.detected().link;
        }
    }
    println!(
        "link up at {} Mb/s, {:?} virtual",
        status.speed().map_or(0, ice::wire::link::Speed::mbps),
        sim.now().since(Instant::ZERO)
    );

    let mut frame = vec![0u8; 64];
    frame[0..6].copy_from_slice(&[0x52, 0x55, 0x0a, 0, 2, 2]);
    frame[6..12].copy_from_slice(&ctrl.detected().mac);
    frame[12..14].copy_from_slice(&0x88B5u16.to_be_bytes());
    let mut fb = sim.alloc(64, 64);
    fb.write_bytes(0, &frame);
    fb.sync_for_device(0, 64);
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(fb.bus_addr(), 64)),
            TxFlags::default(),
        )
        .expect("transmit");
    let out = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("on the wire");
    println!(
        "sent {} bytes; reclaimed: {}",
        out.bytes.len(),
        tx.reclaim(&sim, &h)
    );

    let mut reply = frame.clone();
    reply[0..6].copy_from_slice(&ctrl.detected().mac);
    reply[6..12].copy_from_slice(&[0x52, 0x55, 0x0a, 0, 2, 2]);
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &reply)));
    if let Some(Rx::Frame(f)) = rx.receive(&sim) {
        println!("received {} bytes in slot {}", f.len, f.slot.0);
    }

    sim.with_device(|m, cx| m.set_partner(cx, false));
    let irq = ctrl.irq_handle(0);
    if sim.asserted_vectors().contains(&0) {
        let ev = ctrl.on_irq(irq.take_irq());
        if ev.control_queues {
            let s = ctrl.service(&sim).expect("service");
            println!("misc interrupt: {} event(s), link {:?}", s.events, s.link);
        }
        irq.rearm();
    }
    sim.run(ctrl.shutdown(&sim));
    println!("admin queue shut down");
}
