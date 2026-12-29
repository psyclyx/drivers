//! Data-path cost: the pure ring arithmetic and element codecs, queueing
//! a transfer element and completing it on a channel (`hw::NopHal` with
//! `ArrayMmio`/`HostDma`; the host is prepared but not powered up, so the
//! doorbell is skipped as Linux skips it outside M0), and for scale a
//! whole loopback exchange against the model in halos-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Segment};
use mhi::config::{ChannelConfig, ControllerConfig, Dir, ErType, EventConfig, ee_mask};
use mhi::host::{CMD_ELEMENTS, Config, CtxLayout, Host};
use mhi::ring::{MhiRing, ring_bytes};
use mhi::wire::{ChState, Element, EvCode, Event, Transfer, Tre};
use mhi::{Channel, ChannelState, TreFlags};

const CH: &[ChannelConfig] = &[ChannelConfig {
    num: 20,
    name: "IPCR",
    num_elements: 64,
    event_ring: 1,
    dir: Dir::ToDevice,
    ee_mask: ee_mask::AMSS,
    ..ChannelConfig::DEFAULT
}];
const EV: &[EventConfig] = &[
    EventConfig {
        num_elements: 32,
        irq: 1,
        data_type: ErType::Ctrl,
        ..EventConfig::DEFAULT
    },
    EventConfig {
        num_elements: 256,
        irq: 2,
        ..EventConfig::DEFAULT
    },
];
const CTRL: ControllerConfig = ControllerConfig {
    max_channels: 128,
    timeout_ms: 2000,
    ready_timeout_ms: None,
    buf_len: 8192,
    m2_no_db: false,
    channels: CH,
    events: EV,
};

type Buf = HostDma<Vec<u8>>;

fn buf(len: usize, at: u64) -> Buf {
    HostDma::new(vec![0; len], BusAddr(at))
}

/// What a reader inspects with `cargo asm`: the free-element count.
#[inline(never)]
pub fn probe_avail(r: &MhiRing) -> u32 {
    r.avail()
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let regs = ArrayMmio::<64>::new();
    let ctx = buf(CtxLayout::of(&CTRL).len, 0x10_0000);
    let cmd = buf(ring_bytes(CMD_ELEMENTS), 0x20_0000);
    let ers = [buf(512, 0x30_0000), buf(4096, 0x40_0000)];
    let mut host: Host<&ArrayMmio<64>, Buf, 2> =
        Host::new(&regs, ctx, cmd, ers, Config::new(&CTRL, 0x1000)).unwrap();
    host.prepare(&hal).unwrap();
    let state = ChannelState {
        rp: 0x50_0000,
        wp: 0x50_0000,
        ch: ChState::ENABLED,
        generation: host.generation(),
        db_mode: true,
    };
    let mut chan: Channel<Buf> = Channel::from_parts(buf(1024, 0x50_0000), &CH[0], state)
        .unwrap()
        .unwrap();

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));
    let mut r = MhiRing::new(0x1000, 64).unwrap();
    g.bench_function("ring_add_del", |b| {
        b.iter(|| {
            r.add();
            r.del();
            black_box(probe_avail(&r))
        });
    });
    let tre = Tre {
        ptr: 0x8000,
        len: 1500,
        ieot: true,
        ..Tre::default()
    };
    g.bench_function("tre_encode", |b| {
        b.iter(|| black_box(black_box(tre).encode().to_bytes()));
    });
    let ev = Event::Transfer(Transfer {
        chan: 21,
        ptr: 0x5000,
        len: 64,
        code: EvCode::EOT,
    })
    .encode()
    .to_bytes();
    g.bench_function("event_decode", |b| {
        b.iter(|| black_box(Event::decode(Element::from_bytes(black_box(&ev)))));
    });
    g.bench_function("queue_and_complete", |b| {
        b.iter(|| {
            let slot = host
                .queue(
                    &hal,
                    &mut chan,
                    Segment::new(BusAddr(0x9000), 1500),
                    TreFlags::EOT,
                )
                .unwrap();
            let t = Transfer {
                chan: 20,
                ptr: chan.ring().addr_of(slot.0),
                len: 1500,
                code: EvCode::EOT,
            };
            black_box(host.complete(&hal, &mut chan, &t, |x| {
                black_box(x);
            }))
        });
    });
    g.finish();
    let _ = chan.buffer().len();
}

criterion_group!(benches, bench);
criterion_main!(benches);
