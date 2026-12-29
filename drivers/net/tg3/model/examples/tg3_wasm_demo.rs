//! The whole stack with no operating system underneath: `halos-tg3`
//! driving the BCM5720/5761/5751 (and older, and the phylib 5785/57780) models through `halos-sim`, built for
//! `wasm32-wasip1` and run under wasmtime (or natively; it is ordinary
//! Rust).
//!
//!     cargo build -p halos-tg3-model --example tg3_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/tg3_wasm_demo.wasm

use eth::MacAddr;
use eth::frame::{ETH_P_IP, write};
use hw::{PciKey, Window};
use sim::{DMA_BASE, DmaBuffer, Sim};
use tg3::ctrl::{Config, Controller};
use tg3::status::StatusBlock;
use tg3::tx::Segment;
use tg3::{Rx, RxVerdict, TxOpts};
use tg3_model::{APE_BASE, Chip, ConfigSpace, ModelConfig, Tg3Model};

fn mac_str(m: &[u8]) -> String {
    m.iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}

fn main() {
    for chip in [
        Chip::Bcm5720,
        Chip::Bcm5761,
        Chip::Bcm5751,
        Chip::Bcm5704S,
        Chip::Bcm5714S,
        Chip::Bcm5906,
        Chip::Bcm5785,
        Chip::Bcm57780,
    ] {
        run(chip);
    }
}

#[allow(clippy::many_single_char_names)]
fn run(chip: Chip) {
    let sim = Sim::new(
        Tg3Model::new(ModelConfig {
            chip,
            ape: chip == Chip::Bcm5720,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let pci = ConfigSpace(&sim);
    let mut cfg = Config::for_pci(PciKey::read_from(&pci)).expect("in tg3_pci_tbl");
    cfg.rx_pending = 16;
    let mut ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Some(Window::new(sim.mmio(), APE_BASE)),
        cfg,
    )
    .expect("attach");
    ctrl.init_pci(&pci).expect("init_pci");
    sim.run(ctrl.probe(&sim, &pci)).expect("probe");
    let mac = sim
        .run(ctrl.read_mac_addr(&sim))
        .expect("mac")
        .expect("valid");
    ctrl.set_mac_addr(mac);
    println!(
        "{}: rev {:#x}, PHY {:#010x}, MAC {}, NVRAM {} KiB, APE {}",
        ctrl.chip().info.name,
        ctrl.chip().rev.0,
        ctrl.phy().map_or(0, |p| p.id),
        mac_str(&mac),
        ctrl.detected().nvram.size / 1024,
        ctrl.detected().ape.is_some()
    );

    let mut sb = StatusBlock::new(sim.alloc(0x50, 64)).expect("status block");
    if !ctrl.chip().has(tg3::chip::Class::PLUS_5705) {
        // Parts before the 5705 DMA their statistics.
        sb = sb
            .with_stats(sim.alloc(tg3::wire::stats::HW_STATS_SIZE, 64))
            .expect("stats block");
    }
    let mut tx = ctrl.tx_queue(sim.alloc(8192, 64)).expect("tx");
    let r = ctrl.chip().rings;
    let mut rx = ctrl
        .rx_queue(
            sim.alloc(r.std as usize * 32, 64),
            sim.alloc(r.ret as usize * 32, 64),
        )
        .expect("rx");
    let bufs: Vec<_> = (0..16).map(|_| sim.alloc(1600, 64)).collect();
    rx.fill(bufs.iter().map(DmaBuffer::bus_addr));
    sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .expect("up");
    let irq = ctrl.irq_handle();
    // The poll loop's link half: on SD_STATUS_LINK_CHG, tg3_poll_link();
    // once a second the timer's (a TBI SerDes is polled).
    for i in 0..60 {
        if ctrl.link().up {
            break;
        }
        if i % 20 == 19 {
            sim.run(ctrl.poll_link(&sim, &pci)).expect("poll");
        }
        sim.advance(hw::time::ms(50));
        sim.tick();
        let s = sb.read(&sim);
        if s.link_changed() {
            sb.ack_link_change(&sim);
            sim.run(ctrl.check_link(&sim, &pci)).expect("link");
        }
        irq.enable(s.tag);
    }
    println!(
        "  up: link {:?} {:?} {:?}",
        ctrl.link().speed,
        ctrl.link().duplex,
        ctrl.link().flowctrl
    );

    // Transmit a frame.
    let mut f = vec![0u8; 64];
    write(
        &mut f,
        MacAddr([0x52, 0x55, 0, 0, 0, 2]),
        MacAddr(mac),
        ETH_P_IP,
        &[0x45; 50],
    )
    .unwrap();
    let mut buf = sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    buf.sync_for_device(0, f.len());
    let h = tx
        .transmit(
            &sim,
            core::iter::once(Segment::new(buf.bus_addr(), 64)),
            TxOpts::default(),
        )
        .expect("transmit");
    let s = sb.read(&sim);
    tx.complete(s.tx_consumer);
    println!(
        "  sent {} frame(s), handle done: {}",
        sim.with_device(|m, _| m.take_transmitted()).len(),
        tx.done(&h)
    );

    // Receive one.
    let mut g = vec![0u8; 64];
    write(
        &mut g,
        MacAddr(mac),
        MacAddr([0x52, 0x55, 0, 0, 0, 2]),
        ETH_P_IP,
        &[0x11; 50],
    )
    .unwrap();
    sim.with_device(|m, cx| m.inject_frame(cx, &g));
    let ev = irq.take_irq();
    let s = sb.read(&sim);
    if let Some(Rx::Frame {
        addr,
        verdict: RxVerdict::Deliver { len, .. },
        ..
    }) = rx.receive(&sim, s.rx_producer)
    {
        println!("  irq {ev:?}; received {len} bytes at {addr:?}");
        rx.post(&sim, addr);
    }
    rx.finish(&sim);
    irq.enable(s.tag);
    sim.run(ctrl.down(&sim, &pci)).expect("down");
    println!("  down; {} events", sim.events().len());
}
