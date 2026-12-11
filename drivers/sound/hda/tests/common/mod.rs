//! Shared scaffolding for the scenario tests: a simulated controller with
//! a virtual codec, helpers to bring it up, parse the codec, build a
//! stream, and assertions over the access trace.
#![allow(dead_code, unreachable_pub)]

use hda::codec::init;
use hda::codec::path::{self, InputPaths, OutputPaths};
use hda::codec::{AutoPinConfig, Codec, ParseFlags, Paths};
use hda::ctrl::{Config, Controller, Timeouts};
use hda::stream::{Direction, PeriodGeometry, Stream};
use hda::wire::PowerState;
use hda::{PciId, Segment, StreamFormat};
use hda_model::{HdaModel, ModelConfig};
use hw::Bound;
use hw::pci::PciKey;
use sim::{DmaBuffer, Sim, SimDma, SimMmio};

pub type S = Sim<HdaModel>;
pub type Mmio = SimMmio<HdaModel>;
pub type Ctrl = Controller<Mmio, Dma>;
pub type Dma = SimDma<HdaModel>;
pub type Strm = Stream<Mmio, Dma>;
pub type Cdc = Codec<16>;
pub type Pths = Paths<16>;

/// QEMU's `-device intel-hda`: ICH6.
pub const QEMU_ID: PciId = PciId::new(0x8086, 0x2668);
/// Ring page bytes.
pub const RB: usize = 4096;
/// Position buffer bytes for 8 streams.
pub const POSBUF: usize = 64;

pub use hw::time::{ms, us};

/// Linux's bounds with the long ones shortened so fault tests run fast
/// in virtual time (the simulator jumps time, so this is about iteration
/// counts, not wall time).
pub fn fast() -> Timeouts {
    Timeouts {
        response: Bound::new(ms(20), ms(2)),
        response_fast: Bound::new(ms(2), us(10)),
        link_reset: Bound::new(ms(5), us(500)),
        cmd_dma_stop: Bound::new(ms(2), us(10)),
        power_state: Bound::new(ms(20), ms(1)),
        ..Timeouts::LINUX
    }
}

/// A simulation with a model built from `cfg` and a controller attached
/// with Linux's defaults for QEMU's ICH6.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, qemu_config())
}

/// Linux's defaults for QEMU's ICH6.
pub fn qemu_config() -> Config {
    Config::for_pci(PciKey::new(QEMU_ID)).expect("ICH6 is in azx_ids")
}

#[allow(clippy::large_types_passed_by_value)] // by value in every crate (cohesion D7.6)
pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(HdaModel::new(cfg), sim::DMA_BASE);
    let rb = sim.alloc(RB, 4096);
    let posbuf = sim.alloc(POSBUF, 128);
    let ctrl = Controller::new(sim.mmio(), rb, Some(posbuf), config).expect("controller attaches");
    (sim, ctrl)
}

/// `azx_first_init` + `azx_probe_codecs`: chip up, codecs probed. Returns the codec mask.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> u16 {
    sim.run(ctrl.init_chip(sim, true)).expect("init_chip");
    sim.run(ctrl.detect_codecs(sim)).expect("detect_codecs")
}

/// Enumerate codec `cad`.
pub fn probe_codec(sim: &S, ctrl: &mut Ctrl, cad: u8) -> Cdc {
    sim.run(Codec::<16>::identify(sim, ctrl, cad))
        .expect("codec probe")
}

/// Parse the codec into outputs and inputs (`snd_hda_gen_parse_auto_config`'s scoped core).
pub fn parse(codec: &Cdc) -> (AutoPinConfig, Pths, OutputPaths, InputPaths) {
    let mut cfg = AutoPinConfig::parse(codec, &[], ParseFlags::default());
    cfg.prefer_hp_primary();
    let mut paths = Paths::new();
    let out = path::parse_output_paths(codec, &cfg, &mut paths, None).expect("output paths");
    let inp = path::parse_input_paths(codec, &cfg, &mut paths, None).expect("input paths");
    (cfg, paths, out, inp)
}

/// `snd_hda_gen_init`'s scoped core: D0, outputs unmuted, first input path up.
pub fn init_codec(
    sim: &S,
    ctrl: &mut Ctrl,
    codec: &Cdc,
    cfg: &AutoPinConfig,
    out: &OutputPaths,
    inp: &InputPaths,
    paths: &mut Pths,
) {
    sim.run(init::set_power_state(sim, ctrl, codec, PowerState::D0))
        .expect("D0");
    sim.run(init::init_outputs(sim, ctrl, codec, cfg, out, paths))
        .expect("outputs");
    if let Some(idx) = inp.path(0, 0) {
        let is_mic =
            cfg.inputs()[usize::from(inp.imux[0])].kind == Some(hda::codec::InputType::Mic);
        sim.run(init::init_input_path(sim, ctrl, codec, paths, idx, is_mic))
            .expect("input");
    }
}

/// A stream over the first descriptor of `dir` with a fresh 4 KiB BDL.
pub fn stream(sim: &S, ctrl: &Ctrl, dir: Direction, n: u8) -> Strm {
    let idx = ctrl.stream_index(dir, n).expect("stream index");
    ctrl.stream(sim.mmio(), idx, sim.alloc(4096, 128))
        .expect("stream")
}

/// A cyclic buffer of `periods` × `period_bytes`, filled with a 1 kHz-ish
/// sine for playback, as one segment.
pub fn buffer(sim: &S, periods: u32, period_bytes: u32) -> (Dma, Vec<Segment>, PeriodGeometry) {
    let bytes = periods * period_bytes;
    let mut buf = sim.alloc(bytes as usize, 128);
    let samples: Vec<u8> = sine(bytes as usize);
    buf.write_bytes(0, &samples);
    buf.sync_for_device(0, bytes as usize);
    let segs = vec![Segment::new(buf.bus_addr(), bytes)];
    (
        buf,
        segs,
        PeriodGeometry {
            buffer_bytes: bytes,
            period_bytes,
        },
    )
}

/// 16-bit stereo sine wave bytes (48 samples per cycle = 1 kHz at 48 kHz).
pub fn sine(bytes: usize) -> Vec<u8> {
    let table: [i16; 48] = core::array::from_fn(|i| {
        let x = f64::from(i as u8) * core::f64::consts::TAU / 48.0;
        (x.sin() * 12000.0) as i16
    });
    let mut v = Vec::with_capacity(bytes);
    let mut i = 0;
    while v.len() < bytes {
        let s = table[i % 48].to_le_bytes();
        v.extend_from_slice(&[s[0], s[1], s[0], s[1]]);
        i += 1;
    }
    v.truncate(bytes);
    v
}

pub const FMT_48K_16_2: StreamFormat = match StreamFormat::pcm(2, 16, 48000) {
    Some(f) => f,
    None => StreamFormat(0),
};

#[allow(unused_imports)]
pub use sim::trace::find_write;

#[allow(unused_imports)]
pub use sim::trace::count_writes;

#[allow(unused_imports)]
pub use sim::trace::writes;
