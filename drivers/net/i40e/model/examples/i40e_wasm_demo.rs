//! The whole driver with no operating system underneath: `pure-i40e`'s
//! controller and queues driving the XL710 model and its firmware through
//! `pure-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively). Reset, the Admin Queue (firmware version, capabilities),
//! the HMC, the switch and main VSI, a queue pair, link up through an
//! Admin Queue event, a frame each way, then the partner pulled.
//!
//!     cargo build -p pure-i40e-model --example i40e_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/i40e_wasm_demo.wasm

use core::time::Duration;

use hw::{PciKey, Segment};
use i40e::AdminQueue;
use i40e::ctrl::{AqMemory, Config, Controller, LinkChange, MacAddr, RxMode, default_filters};
use i40e::irq::IntMode;
use i40e::rx::{Rx, RxQueue};
use i40e::tx::{TxFlags, TxQueue, ring_bytes};
use i40e_model::{I40eModel, ModelConfig, pci_id};
use sim::{DmaBuffer, Instant, Sim, SimDma, SimMmio};

const RING: u32 = 64;
const AQ_LEN: u16 = 32;

type S = Sim<I40eModel>;
type Mm = SimMmio<I40eModel>;
type Dma = SimDma<I40eModel>;
type Ctl = Controller<Mm, Dma>;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn until_link(sim: &S, ctrl: &mut Ctl) -> LinkChange {
    let irq = ctrl.irq_handle();
    for _ in 0..400 {
        if sim.irq_asserted() && ctrl.on_irq(irq.take_irq()) {
            let (rep, _) = sim.run(ctrl.service(sim)).expect("service");
            irq.rearm();
            if let Some(l) = rep.link {
                return l;
            }
        }
        sim.advance(Duration::from_millis(5));
    }
    panic!("no link event");
}

fn main() {
    let mcfg = ModelConfig::default();
    let sim: S = Sim::new(I40eModel::new(mcfg.clone()), sim::DMA_BASE);
    let mut cfg = Config::for_pci(PciKey::new(pci_id(mcfg.device))).expect("XL710");
    cfg.int_mode = IntMode::Legacy;
    cfg.aq_len = AQ_LEN;
    let ring = AdminQueue::<Dma>::ring_bytes(AQ_LEN);
    let mem = AqMemory {
        asq: sim.alloc(ring, 4096),
        asq_buf: sim.alloc(4096, 4096),
        arq: sim.alloc(ring, 4096),
        arq_bufs: sim.alloc(usize::from(AQ_LEN) * 4096, 4096),
    };
    let mut ctrl = Controller::new(sim.mmio(), mem, cfg).expect("attach");
    sim.run(ctrl.reset(&sim)).expect("reset");
    let fw = sim.run(ctrl.init_adminq(&sim)).expect("admin queue");
    let caps = sim.run(ctrl.discover(&sim)).expect("capabilities");
    let mac = sim.run(ctrl.read_mac_addr(&sim)).expect("address");
    let sum = sim
        .run(ctrl.validate_nvm_checksum(&sim))
        .expect("NVM checksum");
    println!(
        "{:?} PF {}: fw {}.{} api {}.{}, {} queue pairs from {}, {} vectors, {} NVM checksum {sum:#06x}",
        ctrl.mac(),
        ctrl.detected().pf_id,
        fw.fw_major,
        fw.fw_minor,
        fw.api_major,
        fw.api_minor,
        caps.num_tx_qp,
        caps.base_queue,
        caps.num_msix_vectors,
        mac_str(&mac),
    );
    let l = ctrl.hmc_layout().expect("hmc layout");
    ctrl.init_hmc(&sim, sim.alloc(l.fpm_size as usize, 4096))
        .expect("hmc");
    let vsi = sim.run(ctrl.setup_switch(&sim)).expect("switch");
    println!(
        "HMC: {} bytes of contexts; main VSI seid {} (#{}), queue set {:#x}",
        l.fpm_size, vsi.seid, vsi.id, vsi.info.qs_handle[0]
    );
    // i40e_config_netdev()'s filters: our address and broadcast (the
    // NVM's default filter went in setup_switch).
    let mut filters = default_filters(MacAddr(mac));
    let s = sim
        .run(ctrl.sync_filters(&sim, &mut filters, RxMode::default()))
        .expect("filters");
    println!(
        "filters: {} added, {} in firmware's table; RSS key/table {}",
        s.added,
        sim.with_device(|m, _| m.filters().len()),
        if ctrl.rss_by_aq() {
            "through the admin queue"
        } else {
            "in PFQF registers"
        },
    );
    let mut tx: TxQueue<Mm, Dma> = TxQueue::new(
        sim.alloc(ring_bytes(RING), 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.max_ring(),
    )
    .expect("tx ring");
    let mut rx: RxQueue<Mm, Dma> = RxQueue::new(
        sim.alloc(RING as usize * 16, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.max_ring(),
        ctrl.config().rx_options(),
    )
    .expect("rx ring");
    ctrl.configure_tx_ring(&sim, &tx).expect("tx context");
    ctrl.configure_rx_ring(&sim, &rx).expect("rx context");
    let bufs: Vec<Dma> = (0..RING - 1).map(|_| sim.alloc(2048, 128)).collect();
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(&sim);
    sim.run(ctrl.up(&sim)).expect("up");
    let l = until_link(&sim, &mut ctrl);
    println!(
        "link {:?} at {:?} virtual",
        l,
        sim.now().since(Instant::ZERO)
    );

    let mut frame = vec![0xffu8; 6];
    frame.extend_from_slice(&mac);
    frame.extend_from_slice(&[0x88, 0xB5]);
    frame.extend((0..100u8).collect::<Vec<_>>());
    let mut buf = sim.alloc(frame.len(), 64);
    buf.write_bytes(0, &frame);
    buf.sync_for_device(0, frame.len());
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(buf.bus_addr(), frame.len() as u32)),
            TxFlags::default(),
        )
        .expect("transmit");
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("on the wire");
    println!(
        "sent {} bytes on queue {}, reclaimed: {}",
        sent.bytes.len(),
        sent.queue,
        tx.reclaim(&sim, &h)
    );
    let mut back = mac.to_vec();
    back.extend_from_slice(&[0x52, 0x55, 0x0a, 0, 2, 2, 0x88, 0xB5]);
    back.extend([7u8; 64]);
    sim.with_device(|m, cx| m.inject_frame(cx, &back));
    match rx.receive(&sim) {
        Some(Rx::Frame(f)) => println!("received {} bytes in slot {}", f.len, f.slot.0),
        other => panic!("no frame: {other:?}"),
    }
    sim.with_device(|m, cx| m.set_partner(cx, false));
    println!("partner pulled: {:?}", until_link(&sim, &mut ctrl));
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.shutdown(&sim));
    println!("down and shut down: {:?}", ctrl.state());
}
