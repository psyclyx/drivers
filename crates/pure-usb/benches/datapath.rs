//! Data-path cost of the USB core and class drivers against
//! `pure_hw::NopHal` with `HostDma` memory: what remains is the crate's
//! own work per report or per command, without a host controller
//! (`pure-xhci`'s bench measures the queue/doorbell/event half).
//!
//! Measured:
//!
//! * `kbd_report`: a boot keyboard interrupt report from DMA memory to
//!   key events (`sync_for_cpu`, 8-byte decode, the `usb_kbd_irq` diff).
//! * `bot_cbw`: building a READ(10) CBW into the 32-byte iobuf and
//!   handing it to the device (`write_bytes`, `sync_for_device`).
//! * `bot_csw`: reading a CSW back from the iobuf and judging it (tag,
//!   learnt signature, residue rules).
//! * `hub_status`: decoding a GET_STATUS(port) reply.
//! * `config_parse`: the control-path configuration parser over a
//!   storage-class blob and over a 3-interface composite one, for scale.

#![allow(missing_docs)]

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, DmaBuffer, DmaBytes, NopHal};
use pure_usb::class::hid::Keyboard;
use pure_usb::class::storage::BulkOnly;
use pure_usb::config::{Configuration, ParseContext};
use pure_usb::scsi::Command;
use pure_usb::wire::bot::{Cbw, Csw};
use pure_usb::wire::ch9::Speed;
use pure_usb::wire::hub::parse_port_status;

type Dma = HostDma<Vec<u8>>;
type Hal = NopHal<ArrayMmio<4>, Dma>;

fn storage_blob() -> Vec<u8> {
    let mut v = vec![9, 2, 32, 0, 1, 1, 0, 0x80, 50];
    v.extend_from_slice(&[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
    v.extend_from_slice(&[7, 5, 0x81, 2, 0, 2, 0]);
    v.extend_from_slice(&[7, 5, 0x02, 2, 0, 2, 0]);
    v
}

fn composite_blob() -> Vec<u8> {
    let mut v = vec![9, 2, 0, 0, 3, 1, 0, 0x80, 50];
    // Keyboard with HID descriptor.
    v.extend_from_slice(&[9, 4, 0, 0, 1, 3, 1, 1, 0]);
    v.extend_from_slice(&[9, 0x21, 0x11, 1, 0, 1, 0x22, 63, 0]);
    v.extend_from_slice(&[7, 5, 0x81, 3, 8, 0, 7]);
    // Mouse.
    v.extend_from_slice(&[9, 4, 1, 0, 1, 3, 1, 2, 0]);
    v.extend_from_slice(&[9, 0x21, 0x11, 1, 0, 1, 0x22, 50, 0]);
    v.extend_from_slice(&[7, 5, 0x82, 3, 4, 0, 7]);
    // Storage with an alternate setting.
    v.extend_from_slice(&[9, 4, 2, 0, 2, 8, 6, 0x50, 0]);
    v.extend_from_slice(&[7, 5, 0x83, 2, 0, 2, 0]);
    v.extend_from_slice(&[7, 5, 0x04, 2, 0, 2, 0]);
    v.extend_from_slice(&[9, 4, 2, 1, 2, 8, 6, 0x62, 0]);
    v.extend_from_slice(&[7, 5, 0x83, 2, 0, 2, 0]);
    v.extend_from_slice(&[7, 5, 0x04, 2, 0, 2, 0]);
    let t = (v.len() as u16).to_le_bytes();
    v[2] = t[0];
    v[3] = t[1];
    v
}

fn bench(c: &mut Criterion) {
    let hal = Hal::new();
    let _ = &hal;

    let mut g = c.benchmark_group("usb");
    g.throughput(Throughput::Elements(1));

    // Keyboard: alternate two reports so every iteration has transitions.
    let mut reports = [
        HostDma::new(vec![0x02u8, 0, 4, 5, 0, 0, 0, 0], BusAddr(0x1000)),
        HostDma::new(vec![0x00u8, 0, 5, 6, 0, 0, 0, 0], BusAddr(0x2000)),
    ];
    let _ = &mut reports;
    let mut kb = Keyboard::new();
    let mut i = 0usize;
    g.bench_function("kbd_report", |b| {
        b.iter(|| {
            let r = &reports[i & 1];
            i += 1;
            r.sync_for_cpu(0, 8);
            let ev = kb.report(&DmaBytes(r));
            black_box(ev.len())
        });
    });

    let mut iobuf: Dma = HostDma::new(vec![0u8; 32], BusAddr(0x3000));
    let mut tag = 0u32;
    g.bench_function("bot_cbw", |b| {
        b.iter(|| {
            tag = tag.wrapping_add(1);
            // READ(10) of 8 blocks built with pure-scsi, wrapped in a CBW.
            let cmd = black_box(Command::read10(0x10, 8, false, 512));
            let cbw = Cbw::new(tag, 0, cmd.cdb.as_bytes(), cmd.data_len, true).unwrap();
            iobuf.write_bytes(0, &cbw.to_bytes());
            iobuf.sync_for_device(0, Cbw::SIZE);
            black_box(iobuf.bus_addr())
        });
    });

    // A Bulk-Only binding whose next tag is 1, judging the matching CSW.
    let blob = storage_blob();
    let cfg: Configuration<4, 8> =
        Configuration::parse(&blob[..], blob.len(), ParseContext::new(Speed::High, 0x200)).unwrap();
    let bo = BulkOnly::probe(&cfg).unwrap();
    let csw = HostDma::new(
        vec![0x55, 0x53, 0x42, 0x53, 1, 0, 0, 0, 0, 0, 0, 0, 0],
        BusAddr(0x4000),
    );
    let read10 = Command::read10(0x10, 8, false, 512);
    g.bench_function("bot_csw", |b| {
        b.iter(|| {
            let mut s = bo;
            // `judge` compares against the last tag sent: send one.
            let _ = black_box(s.next_tag());
            csw.sync_for_cpu(0, Csw::SIZE);
            let c = Csw::parse(&DmaBytes(&csw)).unwrap();
            let mut c = c;
            c.tag = 0;
            black_box(s.judge(&c, read10.cdb.as_bytes(), 4096, 0, 4096, false))
        });
    });

    let st = [0x03u8, 0x05, 0x01, 0x00];
    g.bench_function("hub_status", |b| {
        b.iter(|| black_box(parse_port_status(black_box(&st[..]))));
    });

    let comp = composite_blob();
    g.bench_function("config_parse_storage", |b| {
        b.iter(|| {
            let c: Configuration<4, 8> = Configuration::parse(
                black_box(&blob[..]),
                blob.len(),
                ParseContext::new(Speed::High, 0x200),
            )
            .unwrap();
            black_box(c.endpoints().len())
        });
    });
    g.bench_function("config_parse_composite", |b| {
        b.iter(|| {
            let c: Configuration<8, 16> = Configuration::parse(
                black_box(&comp[..]),
                comp.len(),
                ParseContext::new(Speed::High, 0x200),
            )
            .unwrap();
            black_box(c.endpoints().len())
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
