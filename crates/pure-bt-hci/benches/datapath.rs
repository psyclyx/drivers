//! Data-path cost: event decoding, header codecs, the credit accounting,
//! and `Controller::poll`/`send_data` over a transport that hands back a
//! fixed packet (`pure_hw::NopHal` with `ArrayMmio`/`HostDma` as the
//! environment).

#![allow(missing_docs, clippy::unused_async_trait_impl)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_bt_hci::flow::{DataFlow, LinkType};
use pure_bt_hci::transport::{Packet, Transport, XportError};
use pure_bt_hci::wire::data::{ACL_START, AclHeader};
use pure_bt_hci::{Config, Controller, Event, LeEvent, PacketType};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, Instant, NopHal, Segment};

type H = NopHal<ArrayMmio<1>, HostDma<Vec<u8>>>;

/// A transport that always has `pkt` ready and accepts every send.
struct Fixed {
    kind: PacketType,
    pkt: Vec<u8>,
}

impl Transport for Fixed {
    async fn open<Hh: pure_hw::Hal>(&mut self, _: &Hh) -> Result<(), XportError> {
        Ok(())
    }
    async fn close<Hh: pure_hw::Hal>(&mut self, _: &Hh) -> Result<(), XportError> {
        Ok(())
    }
    async fn send_command<Hh: pure_hw::Hal>(&mut self, _: &Hh, _: &[u8]) -> Result<(), XportError> {
        Ok(())
    }
    #[inline]
    fn send_data<Hh: pure_hw::Hal>(
        &mut self,
        _: &Hh,
        _: PacketType,
        _: Segment,
        _: u32,
    ) -> Result<(), XportError> {
        Ok(())
    }
    #[inline]
    fn recv<Hh: pure_hw::Hal>(&mut self, _: &Hh) -> Result<Option<Packet<'_>>, XportError> {
        Ok(Some(Packet {
            kind: self.kind,
            bytes: &self.pkt,
        }))
    }
    fn take_sent(&mut self) -> Option<(u32, Result<(), XportError>)> {
        None
    }
}

/// What a reader inspects with `cargo asm`: parse one event packet.
#[inline(never)]
pub fn probe_event_parse(p: &[u8]) -> bool {
    matches!(Event::parse(p), Ok(Event::NumCompPkts(_)))
}

fn bench(c: &mut Criterion) {
    let hal = H::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let cc = [
        0x0e, 0x0c, 0x01, 0x09, 0x10, 0x00, 0x13, 0x71, 0xda, 0x7d, 0x1a, 0x00, 0, 0,
    ];
    g.bench_function("event_parse_cmd_complete", |b| {
        b.iter(|| black_box(Event::parse(black_box(&cc[..12]))).is_ok());
    });
    let nocp = [0x13, 0x05, 0x01, 0x01, 0x00, 0x01, 0x00];
    g.bench_function("event_parse_nocp", |b| {
        b.iter(|| {
            let Ok(Event::NumCompPkts(n)) = Event::parse(black_box(&nocp)) else {
                unreachable!()
            };
            black_box(n.iter().map(|(_, c)| u32::from(c)).sum::<u32>())
        });
    });
    let mut adv = vec![0x3e, 0, 0x02, 1, 0x00, 0x01, 1, 2, 3, 4, 5, 6, 20];
    adv.extend_from_slice(&[0xaa; 20]);
    adv.push(0xc4);
    adv[1] = (adv.len() - 2) as u8;
    g.bench_function("event_parse_adv_report", |b| {
        b.iter(|| {
            let Ok(Event::Le(LeEvent::AdvertisingReport(r))) = Event::parse(black_box(&adv)) else {
                unreachable!()
            };
            black_box(r.iter().map(|a| a.data.len()).sum::<usize>())
        });
    });
    let hdr = AclHeader {
        handle: 0x42,
        pb: ACL_START,
        bc: 0,
        dlen: 1021,
    };
    g.bench_function("acl_header_roundtrip", |b| {
        b.iter(|| black_box(AclHeader::parse(&black_box(hdr).to_bytes())));
    });
    g.bench_function("flow_send_complete", |b| {
        let mut d: DataFlow<8> = DataFlow::new();
        d.configure(8, 0, 0, 0);
        d.add(0x42, LinkType::Acl).unwrap();
        b.iter(|| {
            black_box(d.try_send(0x42, Instant::ZERO)).ok();
            black_box(d.completed(0x42, 1))
        });
    });

    // Controller::poll of a Number Of Completed Packets: decode, credit
    // return, hand the event to the caller.
    let up = |kind, pkt: Vec<u8>| {
        let mut hci: Controller<Fixed> = Controller::new(Fixed { kind, pkt }, Config::LINUX);
        pure_hw::hal::block_on(hci.open(&hal), || {}).unwrap();
        hci
    };
    let mut hci = up(PacketType::Event, nocp.to_vec());
    g.bench_function("controller_poll_nocp", |b| {
        b.iter(|| black_box(matches!(hci.poll(&hal), Ok(Some(_)))));
    });
    let mut acl = hdr.to_bytes().to_vec();
    acl.resize(4 + 1021, 0x5a);
    let mut hci = up(PacketType::Acl, acl);
    g.bench_function("controller_poll_acl", |b| {
        b.iter(|| black_box(matches!(hci.poll(&hal), Ok(Some(_)))));
    });
    g.finish();
}

fn bench_tx(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(8));
    // Eight ACL credits taken, then one Number Of Completed Packets event
    // decoded and applied: the per-packet cost of the data-path
    // accounting with a controller that reports every eighth packet.
    let nocp = [0x13u8, 0x05, 0x01, 0x42, 0x00, 0x08, 0x00];
    let mut d: DataFlow<8> = DataFlow::new();
    d.configure(8, 0, 0, 0);
    d.add(0x42, LinkType::Acl).unwrap();
    g.bench_function("flow_send_8_then_nocp", |b| {
        b.iter(|| {
            for _ in 0..8 {
                black_box(d.try_send(0x42, Instant::ZERO)).ok();
            }
            if let Ok(Event::NumCompPkts(n)) = Event::parse(black_box(&nocp)) {
                for (h, c) in n.iter() {
                    d.completed(h, c);
                }
            }
        });
    });
    g.finish();
}

criterion_group!(benches, bench, bench_tx);
criterion_main!(benches);
