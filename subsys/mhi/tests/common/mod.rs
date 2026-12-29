//! Shared scaffolding: a simulated MHI device behind the host, the
//! ath11k-like channel table, an FBC firmware image in DMA memory, and
//! the one set of shortened bounds the scenario tests run with.
#![allow(dead_code, unreachable_pub)]

use hw::time::{ms, us};
use hw::wait::Bound;
use hw::{DmaBuffer, Segment};
use mhi::config::{ChannelConfig, ControllerConfig, Dir, ErType, EventConfig, FwLoad, ee_mask};
use mhi::host::{CMD_ELEMENTS, Config, CtxLayout, Host, Timeouts};
use mhi::image::{Bhie, Image};
use mhi::ring::{ring_align, ring_bytes};
use mhi::{Channel, Ee, TreFlags};
use mhi_model::{MhiModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<MhiModel>;
pub type Dma = SimDma<MhiModel>;
pub type H = Host<SimMmio<MhiModel>, Dma, 2>;
pub type Chan = Channel<Dma>;

/// ath11k's QCA6390 channels (`ath11k_mhi_channels_qca6390`), with
/// shorter rings.
pub const CHANNELS: &[ChannelConfig] = &[
    ChannelConfig {
        num: 20,
        name: "IPCR",
        num_elements: 8,
        event_ring: 1,
        dir: Dir::ToDevice,
        ee_mask: ee_mask::AMSS,
        ..ChannelConfig::DEFAULT
    },
    ChannelConfig {
        num: 21,
        name: "IPCR",
        num_elements: 8,
        event_ring: 1,
        dir: Dir::FromDevice,
        ee_mask: ee_mask::AMSS,
        ..ChannelConfig::DEFAULT
    },
];

/// Its event rings (`ath11k_mhi_events_qca6390`), shorter.
pub const EVENTS: &[EventConfig] = &[
    EventConfig {
        num_elements: 32,
        irq: 1,
        data_type: ErType::Ctrl,
        ..EventConfig::DEFAULT
    },
    EventConfig {
        num_elements: 32,
        irq_moderation_ms: 1,
        irq: 2,
        ..EventConfig::DEFAULT
    },
];

pub const CONTROLLER: ControllerConfig = ControllerConfig {
    max_channels: 128,
    timeout_ms: 2000,
    ready_timeout_ms: None,
    buf_len: 8192,
    m2_no_db: false,
    channels: CHANNELS,
    events: EVENTS,
};

pub const SEG_LEN: usize = 256;

/// Linux's bounds shortened so fault tests run fast in virtual time.
pub fn fast() -> Timeouts {
    let b = Bound::new(ms(5), us(50));
    Timeouts {
        reset: b,
        ready: b,
        bhi: b,
        bhie: b,
        mission_mode: Bound::new(ms(20), us(50)),
        cmd: b,
        m0: b,
        rddm: b,
    }
}

/// The configuration ath11k would pick (FBC, RDDM), with [`fast`] bounds.
pub fn config() -> Config {
    Config {
        fw_load: FwLoad::Fbc,
        sbl_size: 512,
        seg_len: SEG_LEN as u32,
        rddm: true,
        iova_stop: (1 << 36) - 1,
        timeouts: fast(),
        ..Config::new(&CONTROLLER, 0x1000)
    }
}

/// The SBL and AMSS bytes the model expects.
pub fn sbl_bytes() -> Vec<u8> {
    (0..512u32).map(|i| (i * 7) as u8).collect()
}
pub fn amss_bytes() -> Vec<u8> {
    (0..700u32).map(|i| (i * 13 + 1) as u8).collect()
}

pub fn model_config() -> ModelConfig {
    ModelConfig {
        sbl: Some(sbl_bytes()),
        amss: Some(amss_bytes()),
        rddm: true,
        ..ModelConfig::default()
    }
}

/// The firmware in DMA memory: the SBL buffer, the AMSS segments, the
/// vector table.
pub struct Fw {
    pub sbl: Dma,
    pub segs: Vec<Dma>,
    pub vector: Dma,
    pub segments: Vec<Segment>,
}

impl Fw {
    pub fn load(sim: &S) -> Self {
        let mut sbl = sim.alloc(512, 4096);
        sbl.write_bytes(0, &sbl_bytes());
        sbl.sync_for_device(0, 512);
        let amss = amss_bytes();
        let mut segs = Vec::new();
        let mut segments = Vec::new();
        for chunk in amss.chunks(SEG_LEN) {
            let mut b = sim.alloc(SEG_LEN, 4096);
            b.write_bytes(0, chunk);
            b.sync_for_device(0, chunk.len());
            segments.push(Segment::new(b.bus_addr(), chunk.len() as u32));
            segs.push(b);
        }
        let vector = sim.alloc(16 * segments.len(), 64);
        Self {
            sbl,
            segs,
            vector,
            segments,
        }
    }

    pub fn image(&mut self) -> Image<'_, Dma> {
        Image {
            sbl: Some(Segment::new(self.sbl.bus_addr(), 512)),
            amss: Some(Bhie {
                segments: &self.segments,
                vector: &mut self.vector,
            }),
        }
    }
}

pub fn buffers(sim: &S, c: &ControllerConfig) -> (Dma, Dma, [Dma; 2]) {
    let ctx = sim.alloc(CtxLayout::of(c).len, 64);
    let cmd = sim.alloc(ring_bytes(CMD_ELEMENTS), ring_align(CMD_ELEMENTS));
    let ers = core::array::from_fn(|i| {
        let n = c.events[i].num_elements;
        sim.alloc(ring_bytes(n), ring_align(n))
    });
    (ctx, cmd, ers)
}

/// A simulation around a model built from `cfg`, the host attached with
/// [`config`] (nothing touched).
pub fn world(cfg: ModelConfig) -> (S, H) {
    world_with(cfg, config())
}

#[allow(clippy::large_types_passed_by_value)] // the shared `world_with(ModelConfig, Config)` shape
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, H) {
    let sim = Sim::new(MhiModel::new(cfg), DMA_BASE);
    let (ctx, cmd, ers) = buffers(&sim, config.controller);
    let host = Host::new(sim.mmio(), ctx, cmd, ers, config).expect("host attaches");
    (sim, host)
}

/// Prepare and power up to mission mode.
pub fn bring_up(sim: &S, host: &mut H, fw: &mut Fw) -> Ee {
    host.prepare(sim).expect("prepare");
    sim.run(host.power_up(sim, &mut fw.image()))
        .expect("power up")
}

/// A channel for table row `i` over fresh ring memory.
pub fn channel(sim: &S, i: usize) -> Chan {
    let c = &CHANNELS[i];
    let buf = sim.alloc(ring_bytes(c.num_elements), ring_align(c.num_elements));
    Channel::new(buf, c).expect("channel")
}

/// Start both IPCR channels and queue `n` 64-byte receive buffers.
pub fn ipcr(sim: &S, host: &mut H, n: usize) -> (Chan, Chan, Vec<Dma>) {
    let mut ul = channel(sim, 0);
    let mut dl = channel(sim, 1);
    sim.run(host.start_channel(sim, &mut ul)).expect("start ul");
    sim.run(host.start_channel(sim, &mut dl)).expect("start dl");
    let mut rx = Vec::new();
    for _ in 0..n {
        let b = sim.alloc(64, 64);
        host.queue(sim, &mut dl, Segment::new(b.bus_addr(), 64), TreFlags::EOT)
            .expect("queue rx");
        rx.push(b);
    }
    (ul, dl, rx)
}

/// Let the device run, then drain event ring 1 into the channels;
/// returns `(chan, slot, len)` per completed buffer.
pub fn drain(sim: &S, host: &mut H, ul: &mut Chan, dl: &mut Chan) -> Vec<(u32, u32, u32)> {
    sim.advance(ms(1));
    let mut out = Vec::new();
    while let Some(t) = host.poll_data(sim, 1).expect("poll data") {
        let ch = if u32::from(t.chan) == ul.num() {
            &mut *ul
        } else {
            &mut *dl
        };
        let n = ch.num();
        host.complete(sim, ch, &t, |x| out.push((n, x.slot.0, x.len)))
            .expect("complete");
    }
    out
}

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};
