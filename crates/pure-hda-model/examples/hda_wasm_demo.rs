//! The whole stack with no operating system underneath: `pure-hda` driving
//! the HD Audio model through `pure-sim`, built for `wasm32-wasip1` and run
//! under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p pure-hda-model --example hda_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/hda_wasm_demo.wasm

use core::time::Duration;

use pure_hda::codec::init;
use pure_hda::codec::path;
use pure_hda::codec::{AutoPinConfig, Codec, ParseFlags, Paths};
use pure_hda::ctrl::{Config, Controller, IrqStatus};
use pure_hda::stream::{Direction, PeriodGeometry};
use pure_hda::wire::PowerState;
use pure_hda::{PciId, Segment, StreamFormat};
use pure_hda_model::{Fault, HdaModel, ModelConfig};
use pure_sim::{BusAddr, DmaBuffer, Instant, Sim};

fn main() {
    let sim = Sim::new(HdaModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let config = Config::for_pci(PciId::new(0x8086, 0x2668)).expect("ICH6");
    println!(
        "config: {:?} {:?} position fix {:?} bdl_pos_adj {} frames",
        config.board.driver,
        config.board.caps,
        config.position_fix(),
        config.bdl_pos_adj_frames()
    );
    let rb = sim.alloc(4096, 4096);
    let posbuf = sim.alloc(64, 128);
    let mut ctrl = Controller::new(sim.mmio(), rb, Some(posbuf), config).expect("attach");
    println!(
        "attached: HDA {}.{}, {} capture + {} playback streams, 64-bit {}",
        ctrl.version().0,
        ctrl.version().1,
        ctrl.stream_layout().capture_streams,
        ctrl.stream_layout().playback_streams,
        ctrl.dma64()
    );

    sim.run(ctrl.init_chip(&sim, true)).expect("init_chip");
    let mask = sim.run(ctrl.probe_codecs(&sim)).expect("probe_codecs");
    println!(
        "chip up after {:?} virtual: codec mask {mask:#x}, {:?}",
        sim.now().since(Instant::ZERO),
        ctrl.cmd_mode()
    );

    let codec = sim
        .run(Codec::<16>::probe(&sim, &mut ctrl, 0))
        .expect("codec");
    println!(
        "codec #0: vendor {:#010x} ({}) subsystem {:#010x} rev {:#010x}, AFG {:?}, {} widgets:",
        codec.vendor_id,
        codec.vendor_name().unwrap_or("?"),
        codec.subsystem_id,
        codec.revision_id,
        codec.afg,
        codec.widgets().len()
    );
    for w in codec.widgets() {
        println!(
            "  nid {:#04x} {:?} caps {:#010x} conns {:?} pincfg {:#010x}",
            w.nid,
            w.kind(),
            w.caps.0,
            w.conns(),
            w.pin_cfg.0
        );
    }
    let mut cfg = AutoPinConfig::parse(&codec, &[], ParseFlags::default());
    cfg.prefer_hp_primary();
    let mut paths = Paths::<16>::new();
    let out = path::parse_output_paths(&codec, &cfg, &mut paths, None).expect("output paths");
    let inp = path::parse_input_paths(&codec, &cfg, &mut paths, None).expect("input paths");
    println!(
        "parsed: {:?} outs {:?} hp {:?} speakers {:?}; DAC {:#x} path {:?}; ADCs {:?}",
        cfg.line_out_type,
        cfg.line_outs(),
        cfg.headphones(),
        cfg.speakers(),
        out.dacs[0],
        paths.get(out.out_paths[0]).map(|p| p.nids().to_vec()),
        inp.adcs()
    );
    sim.run(init::set_power_state(
        &sim,
        &mut ctrl,
        &codec,
        PowerState::D0,
    ))
    .expect("D0");
    sim.run(init::init_outputs(
        &sim, &mut ctrl, &codec, &cfg, &out, &mut paths,
    ))
    .expect("outputs");
    println!("outputs initialised: pin controls, amps at 0 dB, EAPD on, D0");

    // Playback: two 4 KiB periods of a sine wave at 48 kHz 16-bit stereo.
    let fmt = StreamFormat::pcm(2, 16, 48000).expect("format");
    let period = 4096u32;
    let mut buf = sim.alloc(2 * period as usize, 128);
    let mut wave = Vec::with_capacity(2 * period as usize);
    for i in 0..(2 * period / 4) {
        let x = (f64::from(i)) * core::f64::consts::TAU / 48.0;
        let s = ((x.sin() * 12000.0) as i16).to_le_bytes();
        wave.extend_from_slice(&[s[0], s[1], s[0], s[1]]);
    }
    buf.write_bytes(0, &wave);
    let segs = [Segment::new(buf.bus_addr(), 2 * period)];
    let idx = ctrl
        .stream_index(Direction::Playback, 0)
        .expect("playback descriptor");
    let mut s = ctrl
        .stream(sim.mmio(), idx, sim.alloc(4096, 128))
        .expect("stream");
    let frags = sim
        .run(ctrl.prepare_stream(
            &sim,
            &mut s,
            &segs,
            PeriodGeometry {
                buffer_bytes: 2 * period,
                period_bytes: period,
            },
            fmt,
            false,
        ))
        .expect("prepare");
    sim.run(init::setup_stream(
        &sim,
        &mut ctrl,
        0,
        out.dacs[0],
        s.tag(),
        0,
        fmt,
        false,
    ))
    .expect("codec stream");
    sim.run(ctrl.start_streams(&sim, &mut [&mut s]))
        .expect("start");
    println!(
        "stream {} (tag {}) started: {frags} BDL entries, FIFO {} bytes, format {:#06x}",
        s.index(),
        s.tag(),
        s.fifo_size(),
        fmt.0
    );
    let mut completions = 0;
    for _ in 0..50 {
        sim.advance(Duration::from_millis(1));
        if let IrqStatus::Handled { streams, .. } = ctrl.handle_irq(&sim)
            && streams & s.int_mask() != 0
        {
            let irq = s.ack_irq();
            if irq.completed {
                completions += 1;
                let verdict = s.position_ok(
                    ctrl.wallclk(),
                    ctrl.posbuf(),
                    false,
                    ctrl.bdl_pos_adj_active(),
                );
                let (pos, delay) = s.position(ctrl.posbuf());
                println!(
                    "  period irq at {:?}: position {pos} bytes, delay {delay}, {verdict:?}",
                    sim.now().since(Instant::ZERO)
                );
            }
        }
    }
    let played = sim.with_device(|m, _| m.played(idx).len());
    println!(
        "{completions} completions, {played} bytes played, position method {:?}",
        s.info().position
    );
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s]))
        .expect("stop");
    sim.run(init::cleanup_stream(&sim, &mut ctrl, 0, out.dacs[0]))
        .expect("cleanup");
    let sts = s.ack_irq();
    println!(
        "stopped: running {}, fifo error {}, desc error {}",
        s.is_running(),
        sts.fifo_error,
        sts.desc_error
    );

    // A fault: the codec stops answering; Linux's fallback chain runs.
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, 0));
    println!(
        "codec silent: {} after {:?}; command mode now {:?}",
        r.err().map_or("ok".into(), |e| e.to_string()),
        sim.now().since(t0),
        ctrl.cmd_mode()
    );
    sim.run(ctrl.shutdown(&sim)).expect("shutdown");
    println!(
        "shut down after {:?} virtual",
        sim.now().since(Instant::ZERO)
    );
}
