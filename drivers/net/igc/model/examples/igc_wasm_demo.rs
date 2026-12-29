//! The whole driver with no operating system underneath: `halos-igc`'s
//! controller, Tx and Rx queues driving the I225 model through
//! `halos-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively). Probe, open, a 2.5 Gb/s link, transmit, receive with an RSS
//! hash, the I225 link debounce, then a Tx hang and Linux's recovery.
//!
//!     cargo build -p halos-igc-model --example igc_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/igc_wasm_demo.wasm

use core::time::Duration;

use hw::Segment;
use igc::ctrl::{Config, Controller, LinkEvent, RxMode};
use igc::irq::IntMode;
use igc::rx::{Rx, RxQueue};
use igc::tx::{TxFlags, TxQueue};
use igc_model::{Fault, IgcModel, ModelConfig, pci_config};
use sim::{DmaBuffer, Instant, Sim};

const RING: u32 = 64;
const BUF: usize = 2048;

type S = Sim<IgcModel>;
type M = sim::SimMmio<IgcModel>;
type Dma = sim::SimDma<IgcModel>;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn rings(sim: &S, ctrl: &Controller<M>) -> (TxQueue<M, Dma>, RxQueue<M, Dma>) {
    let bytes = Controller::<M>::ring_bytes(RING);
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

fn watch_link(sim: &S, ctrl: &mut Controller<M>) -> LinkEvent {
    for _ in 0..100 {
        let ev = sim.run(ctrl.watchdog(sim)).expect("watchdog").event;
        if ev != LinkEvent::NoChange {
            return ev;
        }
        sim.advance(Duration::from_millis(100));
        let irq = ctrl.irq_handle();
        ctrl.on_irq(irq.take_irq());
        irq.rearm_queue(1);
    }
    LinkEvent::NoChange
}

fn open(
    sim: &S,
    ctrl: &mut Controller<M>,
    bufs: &[sim::SimDma<IgcModel>],
) -> (TxQueue<M, Dma>, RxQueue<M, Dma>) {
    let (mut tx, mut rx) = rings(sim, ctrl);
    sim.run(ctrl.power_up_link(sim)).expect("power up");
    sim.run(ctrl.configure(sim, &mut tx, &mut rx, RxMode::default()))
        .expect("configure");
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(sim);
    ctrl.up(sim);
    match watch_link(sim, ctrl) {
        LinkEvent::Up { speed, duplex } => println!(
            "link up: {} Mb/s {duplex:?}, flow control {:?}, at {:?} virtual",
            speed.mbps(),
            ctrl.mac().fc.current,
            sim.now().since(Instant::ZERO)
        ),
        other => panic!("no link: {other:?}"),
    }
    (tx, rx)
}

fn main() {
    let model = ModelConfig::default();
    let pci = pci_config(&model);
    let sim = Sim::new(IgcModel::new(model), sim::DMA_BASE);
    sim.set_tracing(false);

    // probe
    let mut cfg = Config::for_pci(hw::PciKey::read_from(&pci)).expect("I225 is in igc_pci_tbl");
    cfg.int_mode = IntMode::Legacy;
    let mut ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    ctrl.init_pci(&pci);
    let mac = sim.run(ctrl.identify(&sim, None)).expect("identify");
    println!(
        "probe: {:?} PHY id {:#010x} rev {}, NVM {} words (flash {}), MAC {}, quirks {:?}",
        ctrl.board().family,
        ctrl.phy().id,
        ctrl.phy().revision,
        ctrl.nvm().word_size,
        ctrl.nvm().flash,
        mac_str(&mac),
        ctrl.quirks()
    );

    // open
    let bufs: Vec<_> = (0..RING as usize - 1)
        .map(|_| sim.alloc(BUF, 128))
        .collect();
    let (mut tx, mut rx) = open(&sim, &mut ctrl, &bufs);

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

    // Receive an IPv4 frame from the wire: hashed for RSS.
    let mut reply = vec![0u8; 100];
    reply[..6].copy_from_slice(&mac);
    reply[6..12].copy_from_slice(&[0x52, 0x55, 0x0a, 0x00, 0x02, 0x02]);
    reply[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
    reply[14] = 0x45;
    reply[16..18].copy_from_slice(&86u16.to_be_bytes());
    reply[22] = 64;
    reply[23] = 253;
    reply[26..30].copy_from_slice(&[66, 9, 149, 187]);
    reply[30..34].copy_from_slice(&[161, 142, 100, 80]);
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &reply)));
    let irq = ctrl.irq_handle();
    let ev = irq.take_irq();
    ctrl.on_irq(ev);
    match rx.receive(&sim) {
        Some(Rx::Frame(f)) => {
            let mut got = vec![0u8; usize::from(f.len)];
            bufs[f.slot.0 as usize].read_bytes(0, &mut got);
            println!(
                "rx: {} bytes in slot {} (ICR rx {}), RSS {:?} {:#010x}, matches {}",
                f.len,
                f.slot.0,
                ev.rx,
                f.rss_type,
                f.rss,
                got == reply
            );
            rx.post(bufs[f.slot.0 as usize].bus_addr());
            rx.ring_doorbell(&sim);
        }
        other => panic!("unexpected {other:?}"),
    }
    irq.rearm_queue(1);

    // The I225 debounce: a link change while up keeps the carrier off a
    // second.
    sim.with_device(|m, _| {
        m.set_link(false);
        m.set_link(true);
    });
    sim.advance(Duration::from_millis(600));
    ctrl.on_irq(irq.take_irq());
    let t0 = sim.now();
    let down = sim.run(ctrl.watchdog(&sim)).expect("watchdog").event;
    let up = watch_link(&sim, &mut ctrl);
    println!(
        "link flap: {down:?}, then {:?} after {:?}",
        up,
        sim.now().since(t0)
    );

    // A Tx hang and what igc_reset_task() does about it.
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let h = tx
        .transmit(&sim, core::iter::once(seg), TxFlags::default())
        .expect("transmit");
    sim.advance(Duration::from_secs(5));
    println!("tx hang: done {} after 5 s", tx.is_done(&sim, &h));
    sim.with_device(|m, _| m.clear_faults());
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.reset(&sim)).expect("reset");
    ctrl.disable_tx_ring_hw(0);
    let (mut tx, _rx) = open(&sim, &mut ctrl, &bufs);
    let h = tx
        .transmit(&sim, core::iter::once(seg), TxFlags::default())
        .expect("transmit");
    println!("after recovery: reclaimed {}", tx.reclaim(&sim, &h));
    let s = ctrl.stats();
    println!(
        "counters: gptc {} gprc {} gotc {} gorc {}",
        s.gptc, s.gprc, s.gotc, s.gorc
    );
}
