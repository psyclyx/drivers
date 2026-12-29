//! The whole driver with no operating system underneath: `halos-igb`'s
//! controller, Tx and Rx queues driving the 82576 model through
//! `halos-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively; it is ordinary Rust). Probe, reset, configure, link up,
//! transmit, receive, then a Tx hang and the recovery Linux's reset task
//! would do.
//!
//!     cargo build -p halos-igb-model --example igb_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/igb_wasm_demo.wasm

use hw::PciKey;
use hw::Segment;
use igb::ctrl::{Config, Controller, LinkEvent, RxMode};
use igb::irq::IntMode;
use igb::rx::{Rx, RxQueue};
use igb::tx::{TxFlags, TxQueue};
use igb_model::{Fault, IgbModel, ModelConfig, pci_config};
use sim::{DmaBuffer, Instant, Sim, SimDma, SimMmio};

const RING: u32 = 64;
const BUF: usize = 2048;

type S = Sim<IgbModel>;
type Mm = SimMmio<IgbModel>;
type Dma = SimDma<IgbModel>;
type Ctl = Controller<Mm>;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn rings(sim: &S, ctrl: &Ctl) -> (TxQueue<Mm, Dma>, RxQueue<Mm, Dma>) {
    let bytes = Ctl::ring_bytes(RING);
    let tx = TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, RING).expect("tx ring");
    let rx = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.rx_options(),
    )
    .expect("rx ring");
    (tx, rx)
}

fn bring_up_link(sim: &S, ctrl: &mut Ctl) {
    for _ in 0..100 {
        if let LinkEvent::Up { speed, duplex } = sim.run(ctrl.watchdog(sim)).expect("watchdog").0 {
            println!(
                "link up: {} Mbps {duplex:?}, flow control {:?}, at {:?} virtual",
                speed.mbps(),
                ctrl.mac().fc.current,
                sim.now().since(Instant::ZERO)
            );
            return;
        }
        sim.advance(core::time::Duration::from_millis(100));
    }
    panic!("no link");
}

fn main() {
    let model = ModelConfig::default();
    let pci = pci_config(&model);
    let sim = Sim::new(IgbModel::new(model), sim::DMA_BASE);
    sim.set_tracing(false);

    // probe
    let mut cfg = Config::for_pci(PciKey::read_from(&pci)).expect("82576 is in igb_pci_tbl");
    cfg.int_mode = IntMode::Legacy;
    let mut ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    ctrl.init_pci(&pci);
    sim.run(ctrl.reset(&sim)).expect("reset");
    sim.run(ctrl.validate_nvm_checksum(&sim)).expect("nvm");
    let mac = sim.run(ctrl.read_mac_addr(&sim)).expect("mac");
    println!(
        "probe: {:?} PHY {:?} id {:#010x}, NVM {} words, MAC {}, PBA {} KiB",
        ctrl.mac().mac_type,
        ctrl.phy().kind,
        ctrl.phy().id,
        ctrl.nvm().word_size,
        mac_str(&mac),
        ctrl.pba_kb()
    );

    // open
    let (mut tx, mut rx) = rings(&sim, &ctrl);
    sim.run(ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default()))
        .expect("configure");
    let bufs: Vec<_> = (0..RING as usize - 1)
        .map(|_| sim.alloc(BUF, 128))
        .collect();
    let posted = rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(&sim);
    ctrl.up(&sim);
    println!("rings configured: {RING} descriptors each, {posted} rx buffers posted");
    bring_up_link(&sim, &mut ctrl);

    // Transmit a broadcast ARP request.
    let mut frame = vec![0u8; 60];
    frame[..6].copy_from_slice(&[0xff; 6]);
    frame[6..12].copy_from_slice(&mac);
    frame[12..14].copy_from_slice(&0x0806u16.to_be_bytes());
    let mut fbuf = sim.alloc(frame.len(), 64);
    fbuf.write_bytes(0, &frame);
    let seg = Segment::new(fbuf.bus_addr(), 60);
    let h = tx
        .transmit(&sim, core::iter::once(seg), TxFlags::default())
        .expect("transmit");
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("on the wire");
    println!(
        "tx: {} bytes in {} descriptor(s), reclaimed {}, matches {}",
        frame.len(),
        h.count,
        tx.reclaim(&sim, &h),
        sent == frame
    );

    // Receive a frame from the wire.
    let mut reply = vec![0u8; 300];
    reply[..6].copy_from_slice(&mac);
    reply[6..12].copy_from_slice(&[0x52, 0x55, 0x0a, 0x00, 0x02, 0x02]);
    reply[12..14].copy_from_slice(&0x88B5u16.to_be_bytes());
    for (i, b) in reply[14..].iter_mut().enumerate() {
        *b = i as u8;
    }
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &reply)));
    let irq = ctrl.irq_handle();
    let ev = irq.take_irq();
    ctrl.on_irq(ev);
    match rx.receive(&sim) {
        Some(Rx::Frame(f)) => {
            let mut got = vec![0u8; usize::from(f.len)];
            bufs[f.slot.0 as usize].read_bytes(0, &mut got);
            println!(
                "rx: {} bytes in slot {} (ICR rx {} tx {}), matches {}",
                f.len,
                f.slot.0,
                ev.rx,
                ev.tx,
                got == reply
            );
            rx.post(bufs[f.slot.0 as usize].bus_addr());
            rx.ring_doorbell(&sim);
        }
        other => panic!("unexpected {other:?}"),
    }
    irq.rearm_queue(1);

    // A fault: the Tx engine stops; the frame is never written back. The
    // caller's timer notices and does what igb_reset_task() does.
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let h = tx
        .transmit(&sim, core::iter::once(seg), TxFlags::default())
        .expect("transmit");
    sim.advance(core::time::Duration::from_secs(5));
    println!("tx hang: done {} after 5 s", tx.is_done(&sim, &h));
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.reset(&sim)).expect("reset");
    let (mut tx, mut rx) = rings(&sim, &ctrl);
    sim.run(ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default()))
        .expect("configure");
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(&sim);
    ctrl.up(&sim);
    bring_up_link(&sim, &mut ctrl);
    let h = tx
        .transmit(&sim, core::iter::once(seg), TxFlags::default())
        .expect("transmit");
    println!("after recovery: reclaimed {}", tx.reclaim(&sim, &h));
}
