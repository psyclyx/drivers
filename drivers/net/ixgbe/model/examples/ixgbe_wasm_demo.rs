//! The whole driver with no operating system underneath: `halos-ixgbe`'s
//! controller and queues driving the 82599 SFP+ model through
//! `halos-sim`, built for `wasm32-wasip1` and run under wasmtime (or
//! natively). Probe (the SFP+ module identified over the bit-banged I2C
//! bus, its init sequence run), configure, link up, a frame each way,
//! then the module pulled and a direct-attach cable plugged in.
//!
//!     cargo build -p halos-ixgbe-model --example ixgbe_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/ixgbe_wasm_demo.wasm

use core::time::Duration;

use hw::{PciKey, Segment};
use ixgbe::ctrl::{Config, Controller, LinkEvent, RxMode};
use ixgbe::irq::IntMode;
use ixgbe::rx::{Rx, RxQueue};
use ixgbe::tx::{TxFlags, TxQueue};
use ixgbe_model::{IxgbeModel, ModelConfig, pci_id};
use sim::{DmaBuffer, Instant, Sim, SimDma, SimMmio};

const RING: u32 = 64;

type S = Sim<IxgbeModel>;
type Mm = SimMmio<IxgbeModel>;
type Dma = SimDma<IxgbeModel>;
type Ctl = Controller<Mm>;

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn until_link(sim: &S, ctrl: &mut Ctl) {
    let irq = ctrl.irq_handle();
    for _ in 0..100 {
        let (ev, _) = sim.run(ctrl.watchdog(sim)).expect("watchdog");
        if let LinkEvent::Up { speed } = ev {
            println!(
                "link up: {} Mb/s at {:?} virtual",
                speed.map_or(0, eth::Speed::mbps),
                sim.now().since(Instant::ZERO)
            );
            return;
        }
        sim.advance(Duration::from_millis(100));
        ctrl.on_irq(irq.take_irq());
        irq.rearm_other(ctrl.lsc_armed());
    }
    panic!("no link");
}

fn main() {
    let mcfg = ModelConfig::default();
    let sim: S = Sim::new(IxgbeModel::new(mcfg.clone()), sim::DMA_BASE);
    let mut cfg = Config::for_pci(PciKey::new(pci_id(mcfg.device))).expect("82599 SFP+");
    cfg.int_mode = IntMode::Legacy;
    let mut ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    sim.run(ctrl.reset(&sim)).expect("reset");
    let sum = sim
        .run(ctrl.validate_nvm_checksum(&sim))
        .expect("NVM checksum");
    let mac = ctrl.read_mac_addr(&sim).expect("address");
    let m = ctrl.phy().sfp.expect("module");
    println!(
        "{:?} port {}: {} NVM checksum {sum:#06x}, module type {} ({:?}, {:?}){}",
        ctrl.info().mac,
        ctrl.detected().lan_id,
        mac_str(&mac),
        m.sfp_type(),
        m.kind,
        m.vendor,
        if m.multispeed { ", dual rate" } else { "" }
    );
    let bytes = Ctl::ring_bytes(RING);
    let mut tx: TxQueue<Mm, Dma> = TxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.max_ring(),
    )
    .unwrap();
    let mut rx: RxQueue<Mm, Dma> = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.max_ring(),
        ctrl.rx_options(),
    )
    .unwrap();
    sim.run(ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default()))
        .expect("configure");
    let bufs: Vec<Dma> = (0..16).map(|_| sim.alloc(2048, 128)).collect();
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(&sim);
    sim.run(ctrl.up(&sim)).expect("up");
    until_link(&sim, &mut ctrl);

    let mut frame = vec![0u8; 128];
    frame[..6].copy_from_slice(&[0xff; 6]);
    frame[6..12].copy_from_slice(&mac);
    frame[12..14].copy_from_slice(&0x88B5u16.to_be_bytes());
    let mut buf = sim.alloc(frame.len(), 64);
    buf.write_bytes(0, &frame);
    buf.sync_for_device(0, frame.len());
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(buf.bus_addr(), 128)),
            TxFlags::default(),
        )
        .expect("transmit");
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("on the wire");
    println!(
        "sent {} bytes, reclaimed: {}",
        sent.len(),
        tx.reclaim(&sim, &h)
    );
    let mut reply = frame.clone();
    reply[..6].copy_from_slice(&mac);
    sim.with_device(|m, bus| m.inject_frame(bus, &reply));
    if let Some(Rx::Frame(f)) = rx.receive(&sim) {
        println!("received {} bytes in slot {}", f.len, f.slot.0);
    }

    println!("pulling the module, plugging a direct-attach cable");
    sim.with_device(|m, _| m.set_sfp(None));
    let irq = ctrl.irq_handle();
    ctrl.on_irq(irq.take_irq());
    let (ev, _) = sim.run(ctrl.watchdog(&sim)).expect("watchdog");
    println!("watchdog: {ev:?}");
    sim.with_device(|m, _| m.set_sfp(Some(ixgbe_model::sfp_da_passive())));
    ctrl.on_irq(irq.take_irq());
    until_link(&sim, &mut ctrl);
    println!("module now: {:?}", ctrl.phy().sfp.map(|m| m.kind));
    ctrl.update_stats().expect("stats");
    println!(
        "stats: {:?} tx, {:?} rx",
        ctrl.stats().gptc,
        ctrl.stats().gprc
    );
}
