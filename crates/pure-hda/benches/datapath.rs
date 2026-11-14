//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What
//! remains is the driver's own work: one CORB entry (a `CORBWP` read, a
//! `CORBRP` read, a 4-byte store, a fence, a 16-bit `CORBWP` store); one
//! RIRB update (a `RIRBWP` read, a fence, an 8-byte entry read and the
//! per-codec match); a position read (one `LPIB` load, or one position
//! buffer load plus the LPIB delay); building a two-period BDL.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hda::Segment;
use pure_hda::cmd::{CommandIo, RIRB_OFFSET};
use pure_hda::quirks::{DelayMethod, PositionMethod};
use pure_hda::stream::{BdlOptions, Direction, PeriodGeometry, Stream, StreamInfo, build_bdl};
use pure_hda::wire::verb::param;
use pure_hda::wire::{Response, Verb};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, DmaBuffer, Mmio, NopHal};

/// BAR0 registers end below 0x200.
type BenchHal = NopHal<ArrayMmio<0x80>, HostDma<Vec<u8>>>;

fn command_io() -> CommandIo<HostDma<Vec<u8>>> {
    CommandIo::new(HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000))).unwrap()
}

/// What a reader inspects with `cargo asm`: one verb into the CORB and the
/// write pointer store.
#[inline(never)]
pub fn probe_send(
    io: &mut CommandIo<HostDma<Vec<u8>>>,
    hal: &BenchHal,
    mmio: &ArrayMmio<0x80>,
    verb: Verb,
) -> bool {
    io.send(hal, mmio, verb).is_ok()
}

fn bench(c: &mut Criterion) {
    let hal = BenchHal::new();
    let mmio = ArrayMmio::<0x80>::new();
    let verb = Verb::get_parameter(0, 0, param::VENDOR_ID).unwrap();

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("corb_send_wp_write", |b| {
        let mut io = command_io();
        b.iter(|| {
            // Keep the ring from filling: the device "consumes" by mirroring WP into RP.
            let wp = mmio.word(0x48) & 0xff;
            mmio.set_word(0x48, wp | (wp << 16));
            black_box(probe_send(&mut io, &hal, &mmio, black_box(verb)))
        });
    });

    g.bench_function("rirb_update_one_response", |b| {
        let mut io = command_io();
        let mut wp = 0u32;
        b.iter(|| {
            // outstanding verb for codec 0, then the device's answer
            let rp = mmio.word(0x48) & 0xff;
            mmio.set_word(0x48, rp | (rp << 16));
            io.send(&hal, &mmio, verb).unwrap();
            wp = (wp + 1) % 256;
            io.buffer_mut().write_bytes(
                RIRB_OFFSET + wp as usize * 8,
                &Response::solicited(0, 0x1af4_0022).to_le_bytes(),
            );
            mmio.set_word(0x58, wp);
            let u = io.update_rirb(&hal, &mmio).unwrap();
            black_box((u.matched, io.response(0)))
        });
    });

    g.bench_function("rirb_poll_empty", |b| {
        let mut io = command_io();
        b.iter(|| black_box(io.update_rirb(&hal, &mmio).unwrap().consumed));
    });

    let info = |position, delay| StreamInfo {
        index: 4,
        tag: 5,
        direction: Direction::Playback,
        position,
        delay,
        sdnctl_dword: false,
        traffic_priority: false,
        dma_stop_delay: core::time::Duration::ZERO,
    };
    let posbuf = HostDma::new(vec![0u8; 64], BusAddr(0x20_0000));

    g.bench_function("position_lpib", |b| {
        let mut s = Stream::new(
            ArrayMmio::<0x80>::new(),
            info(PositionMethod::Lpib, DelayMethod::None),
            HostDma::new(vec![0u8; 256], BusAddr(0x30_0000)),
        )
        .unwrap();
        s.regs().write32(0x04, 2048);
        b.iter(|| black_box(s.position(Some(&posbuf))));
    });

    g.bench_function("position_posbuf_lpib_delay", |b| {
        let mut s = Stream::new(
            ArrayMmio::<0x80>::new(),
            info(PositionMethod::Posbuf, DelayMethod::FromLpib),
            HostDma::new(vec![0u8; 256], BusAddr(0x30_0000)),
        )
        .unwrap();
        let segs = [Segment::new(BusAddr(0x40_0000), 8192)];
        s.set_params(
            &segs,
            PeriodGeometry {
                buffer_bytes: 8192,
                period_bytes: 4096,
            },
            pure_hda::StreamFormat::pcm(2, 16, 48000).unwrap(),
            BdlOptions::default(),
        )
        .unwrap();
        let mut pb = HostDma::new(vec![0u8; 64], BusAddr(0x20_0000));
        pb.write_u32_le(4 * 8, 2048);
        s.regs().write32(0x04, 2000);
        b.iter(|| black_box(s.position(Some(&pb))));
    });

    g.bench_function("bdl_build_2_periods", |b| {
        let mut bdl = HostDma::new(vec![0u8; 4096], BusAddr(0x30_0000));
        let segs = [Segment::new(BusAddr(0x40_0000), 8192)];
        let geom = PeriodGeometry {
            buffer_bytes: 8192,
            period_bytes: 4096,
        };
        let opts = BdlOptions {
            pos_adj_bytes: 4,
            ..BdlOptions::default()
        };
        b.iter(|| black_box(build_bdl(&mut bdl, black_box(&segs), geom, opts).unwrap()));
    });

    g.bench_function("ack_irq", |b| {
        let s = Stream::new(
            ArrayMmio::<0x80>::new(),
            info(PositionMethod::Lpib, DelayMethod::None),
            HostDma::new(vec![0u8; 256], BusAddr(0x30_0000)),
        )
        .unwrap();
        b.iter(|| {
            s.regs().write8(0x03, 0x04);
            black_box(s.ack_irq())
        });
    });

    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
