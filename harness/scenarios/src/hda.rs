//! Intel HD Audio through `halos-hda` against QEMU's
//! `-device intel-hda` with an `hda-duplex` codec attached.
//!
//! The crate's "wiring it into a kernel" sequence, polled, no interrupts:
//! attach, link reset and chip init, codec detection, enumerate the codec
//! (printing every parameter in the fixture format the host tests check
//! in), parse an output path, set up a 48 kHz 16-bit stereo playback
//! stream with a two-period BDL of a sine wave, start it, poll until the
//! position has advanced past a period and a buffer completion was seen,
//! stop, and check no FIFO or descriptor error was raised.

use core::fmt;
use core::time::Duration;
use halos::pure::drivers::hda;

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hda::codec::init;
use halos::pure::drivers::hda::codec::path;
use halos::pure::drivers::hda::codec::{AutoPinConfig, Codec, ParseFlags, Paths};
use halos::pure::drivers::hda::stream::{Direction, PeriodGeometry};
use halos::pure::drivers::hda::wire::verb::{param, verb};
use halos::pure::drivers::hda::wire::{PowerState, WidgetType};
use halos::pure::drivers::hda::{Config, Controller, PciId, Segment, StreamFormat};
use halos::pure::drivers::hw::pci::vendor;
use halos::pure::drivers::hw::{DmaBuffer, PciConfig, PciKey, hal::block_on};

use crate::bus::FunctionConfig;
use crate::bus::bar0;
use crate::ctx::Ctx;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// QEMU `-device intel-hda` is an ICH6 (`PCI_DEVICE_ID_INTEL_HDA_ICH6`).
const DEVICE_INTEL_HDA_ICH6: u16 = 0x2668;
/// Period size in bytes (`azx_pcm_hw.period_bytes_min` is 128; 4 KiB is a
/// typical ALSA period).
const PERIOD: u32 = 4096;
/// Periods in the cyclic buffer.
const PERIODS: u32 = 2;
/// How long to poll for the stream to move.
const PLAY_WAIT: Duration = Duration::from_millis(500);

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// 16-bit stereo sine, 48 samples per cycle (1 kHz at 48 kHz), without
/// floating point: a quarter-wave table.
fn fill_sine(buf: &mut CoherentDma, bytes: usize) {
    const QUARTER: [i16; 13] = [
        0, 1567, 3105, 4583, 5970, 7243, 8373, 9339, 10121, 10703, 11071, 11216, 11216,
    ];
    let sample = |i: usize| -> i16 {
        let p = i % 48;
        match p {
            0..=12 => QUARTER[p],
            13..=24 => QUARTER[24 - p],
            25..=36 => -QUARTER[p - 24],
            _ => -QUARTER[48 - p],
        }
    };
    let mut chunk = [0u8; 64];
    let mut off = 0;
    while off < bytes {
        for (k, frame) in chunk.chunks_mut(4).enumerate() {
            let s = sample((off / 4) + k).to_le_bytes();
            frame.copy_from_slice(&[s[0], s[1], s[0], s[1]]);
        }
        let n = chunk.len().min(bytes - off);
        buf.write_bytes(off, &chunk[..n]);
        off += n;
    }
    buf.sync_for_device(0, bytes);
}

/// Bring the controller up, enumerate the codec, play two periods.
pub fn playback(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx
        .pci
        .find(PciId::new(vendor::INTEL, DEVICE_INTEL_HDA_ICH6))
        .copied()
    else {
        skip!("no Intel HDA controller on the bus");
    };
    let regs = bar0(&func)?;
    let Some(cfg) = Config::for_pci(PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)))
    else {
        fail!(
            "snd-hda-intel would not bind {:04x}:{:04x}",
            func.id().vendor,
            func.id().device
        );
    };
    println!(
        "  config: {:?} {:?} subsystem {} position fix {:?} bdl_pos_adj {} frames ssync {:#x}",
        cfg.board.driver,
        cfg.board.caps,
        cfg.pci.subsystem,
        cfg.position_fix(),
        cfg.bdl_pos_adj_frames(),
        cfg.ssync_reg().offset
    );

    let rb = alloc(ctx, 4096)?;
    let posbuf = alloc(ctx, 4096)?;
    let mut ctrl = Controller::new(regs, rb, Some(posbuf), cfg).map_err(err)?;
    // azx_init_pci: TCSEL bits 0-2 (QEMU leaves the byte read-only; the
    // read-back shows what the device does with it).
    {
        let cfgsp = FunctionConfig::new(&ctx.cfg, func.bdf);
        let sch_snoop = ctrl.init_pci(&cfgsp);
        println!(
            "  init_pci: TCSEL {:#04x}, SCH snoop {:?}",
            cfgsp.read8(hda::regs::PCIREG_TCSEL),
            sch_snoop
        );
    }
    println!(
        "  attached: HDA {}.{} GCAP {:#06x}: {} capture + {} playback streams, 64-bit {}",
        ctrl.version().0,
        ctrl.version().1,
        ctrl.gcap().0,
        ctrl.stream_layout().capture_streams,
        ctrl.stream_layout().playback_streams,
        ctrl.dma64()
    );

    let hal = &ctx.hal;
    let t0 = hal.now();
    block_on(ctrl.init_chip(hal, true), || {}).map_err(err)?;
    println!(
        "  chip initialised in {:?}: codec mask {:#x}, {:?}",
        hal.now() - t0,
        ctrl.codec_mask(),
        ctrl.cmd_mode()
    );
    ensure!(
        ctrl.codec_mask() != 0,
        "no codecs in STATESTS (is hda-duplex attached?)"
    );
    let mask = block_on(ctrl.detect_codecs(hal), || {}).map_err(err)?;
    println!("  codecs probed: mask {mask:#x}");
    let cad = mask.trailing_zeros() as u8;

    // Raw parameter dump in the host tests' fixture format.
    println!("  --- fixture begin ---");
    let dump = |ctrl: &mut Controller<Mapped, CoherentDma>,
                nid: u8,
                params: &[u8]|
     -> core::result::Result<(), Failure> {
        for &p in params {
            let v = block_on(ctrl.read_parm(hal, cad, nid, p), || {}).map_err(err)?;
            println!("  param {nid:#04x} {p:#04x} {v:#010x}");
        }
        Ok(())
    };
    dump(
        &mut ctrl,
        0,
        &[
            param::VENDOR_ID,
            param::SUBSYSTEM_ID,
            param::REV_ID,
            param::NODE_COUNT,
        ],
    )?;
    let root = hda::wire::NodeCount(
        block_on(ctrl.read_parm(hal, cad, 0, param::NODE_COUNT), || {}).map_err(err)?,
    );
    let (fg_start, fg_count) = root.sub_nodes();
    let mut widgets_range = None;
    for fg in fg_start..fg_start + fg_count as u8 {
        dump(
            &mut ctrl,
            fg,
            &[
                param::FUNCTION_TYPE,
                param::SUBSYSTEM_ID,
                param::NODE_COUNT,
                param::PCM,
                param::STREAM,
                param::AMP_IN_CAP,
                param::AMP_OUT_CAP,
                param::GPIO_CAP,
                param::AUDIO_FG_CAP,
                param::POWER_STATE,
            ],
        )?;
        let nc = hda::wire::NodeCount(
            block_on(ctrl.read_parm(hal, cad, fg, param::NODE_COUNT), || {}).map_err(err)?,
        );
        widgets_range = Some(nc.sub_nodes());
    }
    let Some((wstart, wcount)) = widgets_range else {
        fail!("no function group");
    };
    for nid in wstart..wstart + wcount as u8 {
        dump(
            &mut ctrl,
            nid,
            &[
                param::AUDIO_WIDGET_CAP,
                param::PCM,
                param::STREAM,
                param::PIN_CAP,
                param::AMP_IN_CAP,
                param::CONNLIST_LEN,
                param::POWER_STATE,
                param::AMP_OUT_CAP,
            ],
        )?;
    }
    for nid in wstart..wstart + wcount as u8 {
        let caps = hda::wire::WidgetCaps(
            block_on(
                ctrl.read_parm(hal, cad, nid, param::AUDIO_WIDGET_CAP),
                || {},
            )
            .map_err(err)?,
        );
        if caps.widget_type() == Some(WidgetType::Pin) {
            let c = block_on(
                ctrl.codec_read(hal, cad, nid, verb::GET_CONFIG_DEFAULT, 0),
                || {},
            )
            .map_err(err)?;
            println!("  config {nid:#04x} {c:#010x}");
        }
    }
    println!("  --- fixture end (conns below) ---");

    // The driver's own enumeration.
    let codec = block_on(Codec::<16>::identify(hal, &mut ctrl, cad), || {}).map_err(err)?;
    println!(
        "  codec #{cad}: vendor {:#010x} ({}) subsystem {:#010x} rev {:#010x} AFG {:?} widgets {:#x}..+{}",
        codec.vendor_id,
        codec.vendor_name().unwrap_or("?"),
        codec.subsystem_id,
        codec.revision_id,
        codec.afg,
        codec.start_nid,
        codec.num_nodes
    );
    for w in codec.widgets() {
        if !w.conns().is_empty() {
            print_conns(w.nid, w.conns());
        }
        println!(
            "    nid {:#04x} {:?} caps {:#010x} pincaps {:#010x} pincfg {:#010x} amp out {:#010x} in {:#010x}",
            w.nid,
            w.kind(),
            w.caps.0,
            w.pin_caps.0,
            w.pin_cfg.0,
            w.amp_out.0,
            w.amp_in.0
        );
    }
    ensure!(
        codec.vendor_id >> 16 == 0x1af4,
        "expected a QEMU codec (vendor 0x1af4), got {:#x}",
        codec.vendor_id
    );

    let mut acfg = AutoPinConfig::parse(&codec, &[], ParseFlags::default());
    acfg.prefer_hp_primary();
    let mut paths = Paths::<16>::new();
    let out = path::parse_output_paths(&codec, &acfg, &mut paths, None).map_err(err)?;
    let inp = path::parse_input_paths(&codec, &acfg, &mut paths, None).map_err(err)?;
    let out_path = paths
        .get(out.out_paths[0])
        .ok_or_else(|| err("no output path"))?;
    println!(
        "  parsed: {:?} outs {:?} hp {:?} spk {:?} inputs {}; DAC {:#x} path {:?}; ADCs {:?}",
        acfg.line_out_type,
        acfg.line_outs(),
        acfg.headphones(),
        acfg.speakers(),
        acfg.num_inputs,
        out.dacs[0],
        out_path.nids(),
        inp.adcs()
    );
    let dac = out.dacs[0];
    ensure!(dac != 0, "no DAC assigned");

    block_on(
        init::set_power_state(hal, &mut ctrl, &codec, PowerState::D0),
        || {},
    )
    .map_err(err)?;
    block_on(
        init::init_outputs(hal, &mut ctrl, &codec, &acfg, &out, &mut paths),
        || {},
    )
    .map_err(err)?;
    println!("  codec initialised: D0, output path active, pin control set");

    // Playback stream.
    let fmt = StreamFormat::pcm(2, 16, 48000).ok_or_else(|| err("format"))?;
    ensure!(
        fmt.is_supported(
            codec.widget(dac).map_or(0, |w| w.pcm.0),
            codec.widget(dac).map_or(0, |w| w.stream.0)
        ),
        "DAC does not support 48 kHz 16-bit"
    );
    let bytes = (PERIODS * PERIOD) as usize;
    let mut audio = alloc(ctx, bytes)?;
    fill_sine(&mut audio, bytes);
    let bdl = alloc(ctx, 4096)?;
    let Some(idx) = ctrl.stream_index(Direction::Playback, 0) else {
        fail!("no playback descriptor");
    };
    let mut s = ctrl.stream(regs, idx, bdl).map_err(err)?;
    let segs = [Segment::new(audio.bus_addr(), bytes as u32)];
    let geom = PeriodGeometry {
        buffer_bytes: bytes as u32,
        period_bytes: PERIOD,
    };
    let hal = &ctx.hal;
    let frags = block_on(
        ctrl.prepare_stream(hal, &mut s, &segs, geom, fmt, false),
        || {},
    )
    .map_err(err)?;
    block_on(
        init::setup_stream(hal, &mut ctrl, cad, dac, s.tag(), 0, fmt, false),
        || {},
    )
    .map_err(err)?;
    println!(
        "  stream {} (tag {}) prepared: {frags} BDL entries, CBL {} bytes, FIFO {} bytes, format {:#06x}, LPIB {}",
        s.index(),
        s.tag(),
        s.buffer_bytes(),
        s.fifo_size(),
        fmt.0,
        s.lpib()
    );
    let t0 = hal.now();
    block_on(ctrl.start_streams(hal, &mut [&mut s]), || {}).map_err(err)?;
    println!(
        "  started: SD_CTL {:#010x} WALLCLK {}",
        s.ctl().0,
        s.start_wallclk()
    );

    // Poll until a buffer completion was seen and the position passed a period.
    let mut completions = 0u32;
    let mut max_pos = 0u32;
    let mut passed_period = false;
    let mut last_report = hal.now();
    while hal.now() - t0 < PLAY_WAIT {
        let taken = ctrl.take_irq();
        let _ = ctrl.on_irq(hal, taken);
        if let Some(irq) = s.on_irq(taken) {
            if irq.is_error() {
                fail!(
                    "stream error: fifo {} desc {}",
                    irq.fifo_error,
                    irq.desc_error
                );
            }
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
                    "  BCIS #{completions} at {:?}: position {pos} (LPIB {}) delay {delay} {verdict:?}",
                    hal.now() - t0,
                    s.lpib()
                );
            }
        }
        let lpib = s.lpib();
        max_pos = max_pos.max(lpib);
        if lpib > PERIOD {
            passed_period = true;
        }
        if completions >= 2 && passed_period {
            break;
        }
        if hal.now() - last_report >= Duration::from_millis(50) {
            last_report = hal.now();
            println!(
                "  ... LPIB {lpib} posbuf {} at {:?}",
                s.posbuf_position(ctrl.posbuf().ok_or_else(|| err("posbuf"))?),
                hal.now() - t0
            );
        }
        block_on(hal.sleep(Duration::from_micros(500)), || {});
    }
    println!(
        "  after {:?}: {completions} completions, max LPIB {max_pos}, position method {:?}",
        hal.now() - t0,
        s.info().position
    );
    ensure!(
        completions >= 1,
        "no buffer completion interrupt status seen"
    );
    ensure!(
        passed_period,
        "LPIB never passed one period ({max_pos} max)"
    );

    block_on(ctrl.stop_streams(hal, &mut [&mut s]), || {}).map_err(err)?;
    let final_sts = s.ack_irq();
    ensure!(!final_sts.fifo_error, "FIFOE after stop");
    ensure!(!final_sts.desc_error, "DESE after stop");
    ensure!(
        !s.ctl().is_set(hda::regs::SdCtl::RUN),
        "RUN still set after stop"
    );
    block_on(init::cleanup_stream(hal, &mut ctrl, cad, dac), || {}).map_err(err)?;
    s.cleanup();
    println!("  stopped cleanly: no FIFOE/DESE, converter detached");

    block_on(ctrl.shutdown(hal), || {}).map_err(err)?;
    println!("  controller shut down (link in reset)");
    // Leave it usable for a re-run.
    block_on(ctrl.init_chip(hal, true), || {}).map_err(err)?;
    Ok(())
}

fn print_conns(nid: u8, conns: &[u8]) {
    // One line per widget: "conn <nid> a,b,c" (fixture format).
    match conns {
        [a] => println!("  conn {nid:#04x} {a:#04x}"),
        [a, b] => println!("  conn {nid:#04x} {a:#04x},{b:#04x}"),
        [a, b, c] => println!("  conn {nid:#04x} {a:#04x},{b:#04x},{c:#04x}"),
        [a, b, c, d] => println!("  conn {nid:#04x} {a:#04x},{b:#04x},{c:#04x},{d:#04x}"),
        _ => println!("  conn {nid:#04x} {conns:?}"),
    }
}
