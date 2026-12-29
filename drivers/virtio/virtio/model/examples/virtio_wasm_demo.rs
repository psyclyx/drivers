//! The whole stack with no operating system underneath: `halos-virtio`
//! driving the virtio model through `halos-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-virtio-model --example virtio_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/virtio_wasm_demo.wasm
//!
//! A virtio-blk device: discover the capabilities, bring the device up,
//! write a pattern, read it back. Then a virtio-net device: transmit a frame
//! through a loopback model and receive it through mergeable buffers.

use hw::{DmaBuffer, DmaBytes, Segment, Window};
use sim::Sim;
use virtio::blk::{self, BlkDevice, ReqBuf, Request, Transfer};
use virtio::ctrl::{Config, Controller};
use virtio::features::Features;
use virtio::net::rx::{Reassembler, RxStep};
use virtio::net::tx::{TxOffload, tx_header};
use virtio::net::wire::NetHdr;
use virtio::net::{self, NetDevice};
use virtio::pci::cap::discover;
use virtio::pci::modern::Modern;
use virtio::ring::layout::{MODERN_ALIGN, SplitLayout};
use virtio::ring::split::SplitQueue;
use virtio::ring::{QueueOptions, Virtqueue};
use virtio_model::{ModelConfig, VirtioModel};

type S = Sim<VirtioModel>;
type Q = SplitQueue<sim::SimDma<VirtioModel>, Window<sim::SimMmio<VirtioModel>>, u32, 128>;

fn attach(sim: &S) -> Controller<Modern<Window<sim::SimMmio<VirtioModel>>>> {
    let pci = sim.with_device(|m, _| m.pci_config());
    let mut cfg = Config::for_pci(hw::PciKey::read_from(&pci)).expect("a virtio function");
    cfg.transport_features = cfg.transport_features.without(Features::RING_PACKED);
    let layout = discover(&pci)
        .expect("capabilities")
        .expect("modern device");
    println!(
        "  caps: common bar{}+{:#x} notify bar{}+{:#x} (x{}) isr +{:#x} device +{:#x}",
        layout.common.bar,
        layout.common.offset,
        layout.notify.bar,
        layout.notify.offset,
        layout.notify_off_multiplier,
        layout.isr.offset,
        layout.device.map_or(0, |d| d.offset)
    );
    let xport =
        Modern::map(&layout, |c| Window::new(sim.mmio(), c.offset as usize)).expect("transport");
    println!(
        "  {} {:?} transitional={} timeouts reset {:?}",
        cfg.pci_id,
        cfg.device_type(),
        cfg.identity.transitional,
        cfg.timeouts.reset
    );
    Controller::new(xport, cfg).expect("attach")
}

fn queue(
    sim: &S,
    ctrl: &Controller<Modern<Window<sim::SimMmio<VirtioModel>>>>,
    index: u16,
    size: u16,
) -> Q {
    let buf = sim.alloc(SplitLayout::size(size, MODERN_ALIGN), 4096);
    SplitQueue::new(
        size,
        buf,
        MODERN_ALIGN,
        ctrl.notifier(index).unwrap(),
        QueueOptions::from_features(ctrl.features()),
    )
    .unwrap()
}

fn blk_demo() {
    println!("virtio-blk:");
    let mut cfg = ModelConfig::blk();
    cfg.capacity = 2048;
    let sim = Sim::new(VirtioModel::new(cfg), sim::DMA_BASE);
    sim.set_tracing(false);
    let mut ctrl = attach(&sim);
    sim.run(ctrl.reset(&sim)).expect("reset");
    let f = ctrl
        .negotiate(&sim, blk::wanted(ctrl.kind()))
        .expect("negotiate");
    ctrl.features_ok(&sim).expect("features ok");
    println!("  features {f:?}");
    let mut vq = queue(&sim, &ctrl, 0, 64);
    ctrl.setup_queue(&sim, 0, 64, &vq.addrs()).expect("setup");
    let dev = BlkDevice::identify(&ctrl, 64).expect("identify");
    let l = dev.limits();
    println!(
        "  capacity {} sectors, block {} B, {} segments, {} queue(s), writeback={}, discard={}",
        l.capacity,
        l.logical_block_size,
        l.max_segments,
        l.num_queues,
        l.writeback,
        l.has_discard()
    );
    ctrl.enable_queue(0);
    ctrl.driver_ok(&sim).expect("driver ok");
    let mut hdrs = sim.alloc(ReqBuf::LEN * 2, 64);
    let mut wbuf = sim.alloc(4096, 512);
    let pattern: Vec<u8> = (0..4096u32)
        .map(|i| (i.wrapping_mul(2_654_435_761) >> 24) as u8)
        .collect();
    wbuf.write_bytes(0, &pattern);
    let seg = [Segment::new(wbuf.bus_addr(), 4096)];
    let area = ReqBuf { offset: 0 };
    let t = *ctrl.timeouts();
    sim.run(blk::exec(
        &sim,
        &mut vq,
        &Transfer::new(Request::Out { sector: 16 }, &seg),
        &area,
        &mut hdrs,
        1u32,
        &t,
    ))
    .expect("write");
    sim.run(blk::exec(
        &sim,
        &mut vq,
        &Transfer::new(Request::Flush, &[]),
        &area,
        &mut hdrs,
        2u32,
        &t,
    ))
    .expect("flush");
    let rbuf = sim.alloc(4096, 512);
    let seg = [Segment::new(rbuf.bus_addr(), 4096)];
    let len = sim
        .run(blk::exec(
            &sim,
            &mut vq,
            &Transfer::new(Request::In { sector: 16 }, &seg),
            &area,
            &mut hdrs,
            3u32,
            &t,
        ))
        .expect("read");
    let mut back = vec![0u8; 4096];
    rbuf.read_bytes(0, &mut back);
    assert_eq!(back, pattern, "read back what was written");
    println!(
        "  wrote 4096 B at sector 16, flushed, read {len} B back: equal; {} free descriptors",
        vq.free()
    );
}

fn net_demo() {
    println!("virtio-net:");
    let mut cfg = ModelConfig::net();
    cfg.loopback = true;
    let sim = Sim::new(VirtioModel::new(cfg), sim::DMA_BASE);
    sim.set_tracing(false);
    let mut ctrl = attach(&sim);
    sim.run(ctrl.reset(&sim)).expect("reset");
    ctrl.negotiate(&sim, net::wanted(ctrl.kind()))
        .expect("negotiate");
    net::validate(&mut ctrl).expect("validate");
    ctrl.features_ok(&sim).expect("features ok");
    let dev = NetDevice::identify(&ctrl).expect("identify");
    println!(
        "  mac {:02x?} mtu {} hdr {} B {:?} pairs {} link {} {} Mb/s {:?}",
        dev.mac().unwrap_or([0; 6]),
        dev.mtu(),
        dev.hdr_len(),
        dev.rx_mode(),
        dev.max_queue_pairs(),
        dev.link_up(),
        dev.speed(),
        dev.duplex()
    );
    let mut rx = queue(&sim, &ctrl, NetDevice::rx_queue(0), 64);
    let mut tx = queue(&sim, &ctrl, NetDevice::tx_queue(0), 64);
    ctrl.setup_queue(&sim, rx.index(), 64, &rx.addrs())
        .expect("rx");
    ctrl.setup_queue(&sim, tx.index(), 64, &tx.addrs())
        .expect("tx");
    ctrl.enable_queue(rx.index());
    ctrl.enable_queue(tx.index());
    ctrl.driver_ok(&sim).expect("driver ok");
    // Receive buffers.
    let blen = dev.rx_buf_len(64);
    let bufs: Vec<_> = (0..8).map(|_| sim.alloc(blen as usize, 64)).collect();
    for (i, b) in bufs.iter().enumerate() {
        rx.add(&sim, &[], &[Segment::new(b.bus_addr(), blen)], i as u32)
            .unwrap();
    }
    rx.kick(&sim);
    // A frame out: header then payload.
    let frame: Vec<u8> = {
        let mut f = vec![0xff; 6];
        f.extend_from_slice(&dev.mac().unwrap_or([2, 0, 0, 0, 0, 1]));
        f.extend_from_slice(&0x0806u16.to_be_bytes());
        f.extend((0..600u32).map(|i| i as u8));
        f
    };
    let mut hbuf = sim.alloc(12, 16);
    hbuf.write_bytes(0, &tx_header(TxOffload::None).encode());
    let mut fbuf = sim.alloc(frame.len(), 64);
    fbuf.write_bytes(0, &frame);
    net::tx::transmit(
        &mut tx,
        &sim,
        Segment::new(hbuf.bus_addr(), 12),
        &[Segment::new(fbuf.bus_addr(), frame.len() as u32)],
        99,
    )
    .expect("transmit");
    tx.kick(&sim);
    sim.tick();
    let sent = tx.poll_used(&sim).expect("tx used");
    println!(
        "  transmitted {} B (token {}), device saw {} frame(s)",
        frame.len(),
        sent.token,
        sim.with_device(|m, _| m.transmitted().len())
    );
    // ... and back in through loopback.
    let mut re = Reassembler::<u32, 16>::new(dev.hdr_len(), dev.mergeable());
    let mut got = Vec::new();
    while let Some(u) = rx.poll_used(&sim) {
        let step = re.used(u.token, u.len, || {
            NetHdr::decode(&DmaBytes(&bufs[u.token as usize]), dev.hdr_len() as usize)
        });
        if let RxStep::Packet(p) = step {
            for (i, (t, l)) in p.bufs.iter().enumerate() {
                let mut b = vec![0u8; *l as usize];
                bufs[*t as usize].read_bytes(0, &mut b);
                let skip = if i == 0 { dev.hdr_len() as usize } else { 0 };
                got.extend_from_slice(&b[skip..]);
            }
            println!(
                "  received {} B in {} buffer(s), num_buffers {}",
                p.len - dev.hdr_len(),
                p.bufs.len(),
                p.hdr.num_buffers
            );
            break;
        }
    }
    assert_eq!(got, frame, "loopback frame intact");
    println!("  frame intact; virtual time {:?}", sim.now());
}

fn main() {
    println!("halos-virtio on halos-sim (wasm demo)");
    blk_demo();
    net_demo();
    println!("ok");
}
