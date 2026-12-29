//! The whole stack with no operating system underneath: `halos-mhi`
//! booting the MHI device model in `halos-sim` the way ath11k does (SBL
//! over BHI, the firmware over BHIe once the device reports SBL), opening
//! the two IPCR channels and echoing a message through the loopback
//! firmware; built for `wasm32-wasip1` and run under wasmtime (or
//! natively; it is ordinary Rust).
//!
//!     cargo build -p halos-mhi-model --example mhi_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/mhi_wasm_demo.wasm

use hw::{DmaBuffer, Segment};
use mhi::config::{ChannelConfig, ControllerConfig, Dir, ErType, EventConfig, FwLoad, ee_mask};
use mhi::host::{CMD_ELEMENTS, Config, CtxLayout, Host};
use mhi::image::{Bhie, Image};
use mhi::ring::{ring_align, ring_bytes};
use mhi::{Channel, TreFlags};
use mhi_model::{MhiModel, ModelConfig};
use sim::{DMA_BASE, Sim};

const CHANNELS: &[ChannelConfig] = &[
    ChannelConfig {
        num: 20,
        name: "IPCR",
        num_elements: 64,
        event_ring: 1,
        dir: Dir::ToDevice,
        ee_mask: ee_mask::AMSS,
        ..ChannelConfig::DEFAULT
    },
    ChannelConfig {
        num: 21,
        name: "IPCR",
        num_elements: 64,
        event_ring: 1,
        dir: Dir::FromDevice,
        ee_mask: ee_mask::AMSS,
        ..ChannelConfig::DEFAULT
    },
];
const EVENTS: &[EventConfig] = &[
    EventConfig {
        num_elements: 32,
        irq: 1,
        data_type: ErType::Ctrl,
        ..EventConfig::DEFAULT
    },
    EventConfig {
        num_elements: 256,
        irq_moderation_ms: 1,
        irq: 2,
        ..EventConfig::DEFAULT
    },
];
/// ath11k's QCA6390 controller (`ath11k_mhi_config_qca6390`).
const QCA6390: ControllerConfig = ControllerConfig {
    max_channels: 128,
    timeout_ms: 2000,
    ready_timeout_ms: None,
    buf_len: 8192,
    m2_no_db: false,
    channels: CHANNELS,
    events: EVENTS,
};

fn main() {
    let sbl: Vec<u8> = (0..4096u32).map(|i| i as u8).collect();
    let amss: Vec<u8> = (0..10000u32).map(|i| (i * 3) as u8).collect();
    let mc = ModelConfig {
        sbl: Some(sbl.clone()),
        amss: Some(amss.clone()),
        ..ModelConfig::default()
    };
    let sim = Sim::new(MhiModel::new(mc), DMA_BASE);
    let cfg = Config {
        fw_load: FwLoad::Fbc,
        sbl_size: 4096,
        seg_len: 4096,
        ..Config::new(&QCA6390, 0x1000)
    };
    let ctx = sim.alloc(CtxLayout::of(&QCA6390).len, 64);
    let cmd = sim.alloc(ring_bytes(CMD_ELEMENTS), ring_align(CMD_ELEMENTS));
    let ers = [32, 256].map(|n| sim.alloc(ring_bytes(n), ring_align(n)));
    let mut host = Host::new(sim.mmio(), ctx, cmd, ers, cfg).expect("host");

    // The firmware file, in DMA memory: the SBL, then the image in segments.
    let mut sbl_buf = sim.alloc(sbl.len(), 4096);
    sbl_buf.write_bytes(0, &sbl);
    sbl_buf.sync_for_device(0, sbl.len());
    let mut bufs = Vec::new();
    let mut segments = Vec::new();
    for chunk in amss.chunks(4096) {
        let mut b = sim.alloc(4096, 4096);
        b.write_bytes(0, chunk);
        b.sync_for_device(0, chunk.len());
        segments.push(Segment::new(b.bus_addr(), chunk.len() as u32));
        bufs.push(b);
    }
    let mut vector = sim.alloc(16 * segments.len(), 64);
    let mut image = Image {
        sbl: Some(Segment::new(sbl_buf.bus_addr(), sbl.len() as u32)),
        amss: Some(Bhie {
            segments: &segments,
            vector: &mut vector,
        }),
    };

    host.prepare(&sim).expect("prepare");
    let ee = sim.run(host.power_up(&sim, &mut image)).expect("power up");
    println!(
        "device in {ee}, PM {}, serial {:#x}, {} M0 transitions",
        host.pm_state(),
        host.detected().serial,
        host.detected().m0
    );

    let mut ul = Channel::new(sim.alloc(1024, 1024), &CHANNELS[0]).expect("ul");
    let mut dl = Channel::new(sim.alloc(1024, 1024), &CHANNELS[1]).expect("dl");
    sim.run(host.start_channel(&sim, &mut ul))
        .expect("start 20");
    sim.run(host.start_channel(&sim, &mut dl))
        .expect("start 21");
    let rx = sim.alloc(256, 64);
    host.queue(
        &sim,
        &mut dl,
        Segment::new(rx.bus_addr(), 256),
        TreFlags::EOT,
    )
    .expect("rx");
    let mut tx = sim.alloc(256, 64);
    let msg = b"QRTR hello over MHI";
    tx.write_bytes(0, msg);
    tx.sync_for_device(0, msg.len());
    host.queue(
        &sim,
        &mut ul,
        Segment::new(tx.bus_addr(), msg.len() as u32),
        TreFlags::EOT,
    )
    .expect("tx");
    sim.advance(hw::time::ms(1));
    while let Some(t) = host.poll_data(&sim, 1).expect("events") {
        let ch = if t.chan == 20 { &mut ul } else { &mut dl };
        host.complete(&sim, ch, &t, |x| {
            if t.chan == 21 {
                rx.sync_for_cpu(0, x.len as usize);
                let mut b = vec![0; x.len as usize];
                rx.read_bytes(0, &mut b);
                println!(
                    "channel 21 slot {}: {:?}",
                    x.slot.0,
                    String::from_utf8_lossy(&b)
                );
            } else {
                println!("channel 20 slot {}: {} bytes sent", x.slot.0, x.len);
            }
        })
        .expect("complete");
    }
    sim.run(host.power_down(&sim, true)).expect("power down");
    println!(
        "powered down: {:?}, {} register accesses",
        host.state(),
        sim.trace().len()
    );
}
