//! Data-path cost: reassembly of events and ACL packets from transfer
//! buffers (`HostDma`, as the DMA memory a transfer lands in), and the
//! id-table lookup a probe does.

#![allow(missing_docs, clippy::many_single_char_names)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_bt_hci::wire::PacketType;
use pure_btusb::quirks::{DeviceIds, InterfaceIds, match_interface};
use pure_btusb::{Fed, Reassembler};
use pure_hw::dma::HostDma;
use pure_hw::{BusAddr, DmaBytes};

/// What a reader inspects with `cargo asm`: one event fed and released.
#[inline(never)]
pub fn probe_event_feed(r: &mut Reassembler<260>, src: &[u8]) -> usize {
    let (n, f) = r.feed(src, 0, src.len());
    if f == Fed::Complete {
        r.consume();
    }
    n
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    // A Command Complete for Read BD_ADDR, from a DMA buffer.
    let cc = HostDma::new(
        vec![
            0x0e, 0x0a, 0x01, 0x09, 0x10, 0x00, 0x13, 0x71, 0xda, 0x7d, 0x1a, 0x00,
        ],
        BusAddr(0x1000),
    );
    g.bench_function("reasm_event", |b| {
        let mut r: Reassembler<260> = Reassembler::new(PacketType::Event);
        b.iter(|| {
            let (n, f) = r.feed(&DmaBytes(&cc), 0, 12);
            debug_assert_eq!(f, Fed::Complete);
            black_box(r.frame().map(<[u8]>::len));
            r.consume();
            black_box(n)
        });
    });

    // A full 1021-byte ACL packet in one bulk transfer.
    let mut acl = vec![0x42, 0x20, 0xfd, 0x03];
    acl.resize(4 + 1021, 0x5a);
    let acl = HostDma::new(acl, BusAddr(0x2000));
    g.throughput(Throughput::Bytes(1025));
    g.bench_function("reasm_acl_1021", |b| {
        let mut r: Reassembler<1028> = Reassembler::new(PacketType::Acl);
        b.iter(|| {
            let (n, _) = r.feed(&DmaBytes(&acl), 0, 1025);
            black_box(r.frame().map(<[u8]>::len));
            r.consume();
            black_box(n)
        });
    });

    // The same packet arriving as 64-byte full-speed bulk transfers.
    g.bench_function("reasm_acl_1021_in_64b_transfers", |b| {
        let mut r: Reassembler<1028> = Reassembler::new(PacketType::Acl);
        b.iter(|| {
            let mut off = 0;
            while off < 1025 {
                let len = (1025 - off).min(64);
                let (n, _) = r.feed(&DmaBytes(&acl), off, len);
                off += n;
            }
            black_box(r.frame().map(<[u8]>::len));
            r.consume();
        });
    });

    // Probe: an unlisted generic dongle scans all 32 + 376 rows.
    g.throughput(Throughput::Elements(1));
    let d = DeviceIds {
        vendor: 0x1d6b,
        product: 0x0b7e,
        bcd_device: 0x0100,
        class: 0xe0,
        sub_class: 1,
        protocol: 1,
    };
    let i = InterfaceIds {
        number: 0,
        class: 0xe0,
        sub_class: 1,
        protocol: 1,
    };
    g.bench_function("match_interface_generic", |b| {
        b.iter(|| black_box(match_interface(black_box(&d), black_box(&i))));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
