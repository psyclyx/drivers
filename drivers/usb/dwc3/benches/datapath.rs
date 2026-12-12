//! Data-path cost against `hw::NopHal`, an `ArrayMmio` register block and
//! `HostDma` memory: queueing a request on an endpoint's TRB ring and
//! reaping it on its XferInProgress event, the No Response Update
//! Transfer kick (the `GUSB2PHYCFG` bracket included at USB 2 speeds), an
//! event batch, and the pure codecs.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use dwc3::ctrl::{Config, Controller};
use dwc3::ep::{Completion, Endpoint, Request};
use dwc3::event::EventBuffer;
use dwc3::gadget::Gadget;
use dwc3::quirks::Properties;
use dwc3::regs::{DEPCMD, GEVNTCOUNT, GHWPARAMS0, GHWPARAMS3, GSNPSID};
use dwc3::wire::event::{DepEvt, EpEvent, Event};
use dwc3::wire::trb::{RING_BYTES, Trb, TrbType};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Segment};
use usb::wire::ch9::EndpointDescriptor;

type Regs = ArrayMmio<16384>;

fn regs() -> Box<Regs> {
    let r = Box::new(Regs::new());
    r.set_word(GSNPSID.offset, 0x5533_330a);
    r.set_word(GHWPARAMS0.offset, 0x4000_4002);
    r.set_word(GHWPARAMS3.offset, 0x0021_0005);
    r
}

/// One request queued, the controller's completion faked in memory, the
/// event reaped: the whole per-transfer data path of an endpoint.
#[inline(never)]
pub fn probe_queue_and_reap(
    ep: &mut Endpoint<HostDma<Vec<u8>>, 16>,
    hal: &NopHal,
    seg: &[Segment; 1],
) -> u32 {
    ep.queue(hal, &Request::new(seg, 7)).unwrap();
    let ev = DepEvt {
        ep: ep.number(),
        kind: EpEvent::XferInProgress,
        status: 4,
        param: 0,
    };
    let mut actual = 0;
    ep.on_event(&ev, &mut |c: Completion| actual = c.actual);
    actual
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let r = regs();
    let ctrl = Controller::new(&*r, Config::new(Properties::LINUX)).unwrap();
    let mut g = Gadget::new(
        &*r,
        HostDma::new(vec![0u8; 2048], BusAddr(0x8000)),
        ctrl.gadget_info(),
    )
    .unwrap();
    let desc = EndpointDescriptor {
        address: 0x81,
        attributes: 2,
        max_packet_size: 512,
        interval: 0,
    };
    let mut ep: Endpoint<_, 16> = Endpoint::new(
        HostDma::new(vec![0u8; RING_BYTES], BusAddr(0x10000)),
        desc,
        1,
    )
    .unwrap();
    ep.reset_ring(&hal, g.bounce().addr.0);
    let seg = [Segment::new(BusAddr(0x4_0000), 512)];

    let mut grp = c.benchmark_group("datapath");
    grp.throughput(Throughput::Elements(1));
    grp.bench_function("queue_and_reap", |b| {
        b.iter(|| black_box(probe_queue_and_reap(&mut ep, &hal, black_box(&seg))));
    });

    // Start the endpoint's transfer once (Start Transfer submitted, its
    // completion faked), then measure the No Response Update Transfer.
    ep.queue(&hal, &Request::new(&seg, 1)).unwrap();
    g.kick(&hal, &mut ep).unwrap();
    r.set_word(DEPCMD.at(3, 0x10).offset, 0x6);
    g.poll_start(&mut ep).unwrap();
    grp.bench_function("kick_update_transfer", |b| {
        b.iter(|| black_box(g.kick(&hal, &mut ep).unwrap()));
    });

    // A batch of 16 events in the buffer.
    let mut buf = HostDma::new(vec![0u8; 4096], BusAddr(0x2_0000));
    let ev = Event::Endpoint(DepEvt {
        ep: 3,
        kind: EpEvent::XferInProgress,
        status: 4,
        param: 0,
    });
    for i in 0..16 {
        buf.write_u32_le(i * 4, ev.encode());
    }
    let mut evb = EventBuffer::new(&*r, buf, 0).unwrap();
    grp.throughput(Throughput::Elements(16));
    grp.bench_function("event_batch_16", |b| {
        b.iter(|| {
            r.set_word(GEVNTCOUNT.offset, 64);
            let mut n = 0u32;
            for e in evb.batch(&hal).unwrap() {
                if let Event::Endpoint(d) = e {
                    n += u32::from(d.ep);
                }
            }
            // Rewind for the next iteration (the buffer is a ring).
            black_box(n)
        });
    });
    grp.throughput(Throughput::Elements(1));
    grp.bench_function("event_decode", |b| {
        b.iter(|| black_box(Event::decode(black_box(0x0000_20c2))));
    });
    grp.bench_function("trb_encode", |b| {
        b.iter(|| black_box(Trb::new(black_box(0x1234_5000), 512, TrbType::Normal).to_bytes()));
    });
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
