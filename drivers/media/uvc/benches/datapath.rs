//! Data-path cost of the UVC driver against `hw::NopHal` with `HostDma`
//! memory and a host whose submits only accept: what remains is the
//! crate's own work per packet (the HCD's queue/doorbell half is
//! `halos-xhci`'s bench).
//!
//! Measured:
//!
//! * `payload_header`: one payload header decode (PTS and SCR present).
//! * `reassemble_isoch`: one isochronous packet through the reassembler
//!   (header decode, FID/EOF tracking, the copy event).
//! * `capture_isoch_packet`: one packet's whole data path: post the slot
//!   (sync, submit), its completion (sync, fence, header read, reassembly),
//!   release.
//! * `capture_bulk_transfer`: the same for one 16 KiB bulk transfer.
//! * `parse_function`: the control-path parse of the model camera's
//!   configuration (VideoControl side and chain), for scale.

#![allow(missing_docs, clippy::many_single_char_names)]

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{BusAddr, DmaBuffer, NopHal};
use usb::config::{Configuration, ParseContext};
use usb::host::{Completion, DeviceHandle};
use usb::wire::ch9::Speed;
use uvc::function::ParseInfo;
use uvc::wire::payload::{self, Scr, bfh};
use uvc::{
    Capture, FourCc, FrameBuffer, Reassembler, ReassemblyParams, Started, Transport, UvcQuirks,
    VideoFunction,
};
use uvc_model::{ModelConfig, camera};

#[path = "../tests/common/null_host.rs"]
mod null_host;
use null_host::NullHost;

type Dma = HostDma<Vec<u8>>;

fn params(max_payload: u32) -> ReassemblyParams {
    ReassemblyParams {
        no_fid: false,
        mjpeg_no_eof: false,
        compressed: true,
        max_frame_size: 1 << 30,
        nodrop: true,
        max_payload,
    }
}

fn started(transport: Transport) -> Started {
    Started {
        endpoint: 0x81,
        transport,
        max_frame_size: 1 << 20,
        compressed: true,
        fourcc: FourCc::MJPEG,
    }
}

fn bench(c: &mut Criterion) {
    let mut hdr = [0u8; 12];
    let n = payload::encode(
        bfh::FID,
        Some(1234),
        Some(Scr { stc: 5678, sof: 99 }),
        &mut hdr,
    );
    c.bench_function("payload_header", |b| {
        b.iter(|| black_box(payload::decode(black_box(&hdr[..n]), 3072)));
    });

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));
    let mut r: Reassembler<4> = Reassembler::new(params(0));
    let pkt = [2u8, 0x80];
    g.bench_function("reassemble_isoch", |b| {
        b.iter(|| {
            if r.queued() == 0 {
                let _ = r.queue(FrameBuffer {
                    id: 0,
                    len: 1 << 30,
                });
            }
            black_box(r.isoch(true, black_box(&pkt), false, 3072, 0))
        });
    });

    let hal = NopHal::new();
    let dev = DeviceHandle(1);
    for (name, t, len) in [
        (
            "capture_isoch_packet",
            Transport::Isoch {
                alt: 5,
                packet: 3072,
                packets_per_urb: 32,
            },
            3072u32,
        ),
        (
            "capture_bulk_transfer",
            Transport::Bulk {
                max_packet: 512,
                max_payload: 16_384,
                transfer: 16_384,
            },
            16_384,
        ),
    ] {
        let s = started(t);
        let mut buf: Dma = HostDma::new(vec![0u8; len as usize * 4], BusAddr(0x10_0000));
        for k in 0..4 {
            buf.write_bytes(k * len as usize, &[2, 0x80]);
        }
        let max_payload = match t {
            Transport::Bulk { max_payload, .. } => max_payload,
            Transport::Isoch { .. } => 0,
        };
        let mut cap: Capture<Dma, 4> = Capture::new(&s, dev, buf, params(max_payload)).unwrap();
        let mut host = NullHost;
        let mut token = 0u32;
        g.bench_function(name, |b| {
            b.iter(|| {
                if cap.reassembler().queued() == 0 {
                    let _ = cap.queue(FrameBuffer {
                        id: 0,
                        len: 1 << 30,
                    });
                }
                cap.fill(&mut host, &hal).unwrap();
                let c = Completion {
                    device: dev,
                    endpoint: 0x81,
                    token,
                    transferred: len,
                    status: Ok(()),
                };
                token = token.wrapping_add(1);
                let done = cap.complete(&hal, black_box(&c)).unwrap();
                cap.release(done.slot);
                black_box(done.events);
            });
        });
    }
    g.finish();

    let blob = camera(ModelConfig::new()).config_descriptor();
    let cfg: Configuration<16, 32, 2048> =
        Configuration::parse(&blob[..], blob.len(), ParseContext::new(Speed::High, 0x200)).unwrap();
    let info = ParseInfo {
        vendor: 0x1209,
        speed: Speed::High,
        quirks: UvcQuirks::NONE,
        uvc_version: 0,
    };
    c.bench_function("parse_function", |b| {
        b.iter(|| black_box(VideoFunction::parse(black_box(&cfg), info, 0)));
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
