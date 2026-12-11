//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per operation: descriptor stores, the
//! available-index (or flags) publish, the event-index check and the
//! notify store for an add+kick; the used-index (or flags) load, the used
//! element read and the free-list return for a poll; the 12-byte header
//! encode and chain assembly for a virtio-net transmit; the 16-byte request
//! header and chain assembly for a virtio-blk request.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, NopHal, Segment};
use pure_virtio::blk::wire::OutHdr;
use pure_virtio::blk::{ReqBuf, Request, Transfer};
use pure_virtio::net::tx::{TxOffload, transmit, tx_header};
use pure_virtio::ring::layout::{MODERN_ALIGN, PackedLayout, SplitLayout};
use pure_virtio::ring::packed::PackedQueue;
use pure_virtio::ring::split::SplitQueue;
use pure_virtio::ring::wire::{PackedDesc, UsedElem, packed_used_flags};
use pure_virtio::ring::{NotifyReg, QueueOptions, Virtqueue};

type BenchHal = NopHal<ArrayMmio<0x1000>, HostDma<Vec<u8>>>;
type Split = SplitQueue<HostDma<Vec<u8>>, ArrayMmio<0x1000>, u32, 256>;
type Packed = PackedQueue<HostDma<Vec<u8>>, ArrayMmio<0x1000>, u32, 256>;

const RING: u16 = 256;

fn split_opts() -> QueueOptions {
    QueueOptions {
        event_idx: true,
        indirect: false,
        order_platform: false,
        notification_data: false,
        packed: false,
        interrupts: true,
    }
}

fn split_queue() -> Split {
    let buf = HostDma::new(
        vec![0u8; SplitLayout::size(RING, MODERN_ALIGN)],
        BusAddr(0x10_0000),
    );
    SplitQueue::new(
        RING,
        buf,
        MODERN_ALIGN,
        NotifyReg::new(ArrayMmio::new(), 0x3000, 0, false),
        split_opts(),
    )
    .unwrap()
}

fn packed_queue() -> Packed {
    let buf = HostDma::new(vec![0u8; PackedLayout::size(RING)], BusAddr(0x20_0000));
    PackedQueue::new(
        RING,
        buf,
        NotifyReg::new(ArrayMmio::new(), 0x3000, 0, false),
        QueueOptions {
            packed: true,
            ..split_opts()
        },
    )
    .unwrap()
}

/// What a reader inspects with `cargo asm`: one two-segment chain, one kick.
#[inline(never)]
pub fn probe_split_add_kick(
    q: &mut Split,
    hal: &BenchHal,
    out: &[Segment],
    inp: &[Segment],
) -> bool {
    q.add(hal, out, inp, 1).is_ok() && q.kick(hal)
}

/// The device side of a split ring: use the chain at avail position `i`.
#[inline(always)]
fn split_device_use(q: &mut Split, i: u16) {
    let lay = *q.layout();
    let head = q.buffer().bytes()[lay.avail_ring(i & (RING - 1))];
    let used_idx = u16::from_le_bytes([
        q.buffer().bytes()[lay.used_idx()],
        q.buffer().bytes()[lay.used_idx() + 1],
    ]);
    let b = q.buffer_mut().bytes_mut();
    let e = UsedElem {
        id: u32::from(head),
        len: 0,
    }
    .encode();
    let off = lay.used_ring(used_idx & (RING - 1));
    b[off..off + 8].copy_from_slice(&e);
    b[lay.used_idx()..lay.used_idx() + 2].copy_from_slice(&used_idx.wrapping_add(1).to_le_bytes());
}

/// The device side of a packed ring: mark the chain at `pos` used.
#[inline(always)]
fn packed_device_use(q: &mut Packed, pos: u16, wrap: bool) {
    let lay = *q.layout();
    let off = lay.desc(pos);
    let d = PackedDesc::decode(&q.buffer().bytes()[off..off + 16]);
    let used = PackedDesc {
        addr: 0,
        len: 0,
        id: d.id,
        flags: packed_used_flags(0, wrap),
    };
    q.buffer_mut().bytes_mut()[off..off + 16].copy_from_slice(&used.encode());
}

fn bench(crit: &mut Criterion) {
    let hal = BenchHal::new();
    let out = [
        Segment::new(BusAddr(0x30_0000), 12),
        Segment::new(BusAddr(0x30_1000), 1514),
    ];
    let inp = [Segment::new(BusAddr(0x40_0000), 1536)];

    let mut group = crit.benchmark_group("datapath");
    group.throughput(Throughput::Elements(1));

    group.bench_function("split_add_kick", |bencher| {
        let mut q = split_queue();
        // The device asks for every kick: avail_event follows the index.
        bencher.iter(|| {
            if q.free() < 2 {
                q.reset();
            }
            let lay = *q.layout();
            let idx = q.avail_idx();
            q.buffer_mut().bytes_mut()[lay.avail_event(RING)..lay.avail_event(RING) + 2]
                .copy_from_slice(&idx.to_le_bytes());
            black_box(probe_split_add_kick(&mut q, &hal, black_box(&out), &[]))
        });
    });

    group.bench_function("split_poll_used", |bencher| {
        let mut q = split_queue();
        let mut i = 0u16;
        bencher.iter(|| {
            if q.free() < 1 {
                q.reset();
                i = 0;
            }
            q.add(&hal, &inp, &[], 7).unwrap();
            split_device_use(&mut q, i);
            i = i.wrapping_add(1);
            black_box(q.poll_used(&hal).map(|u| u.token))
        });
    });

    group.bench_function("split_poll_empty", |bencher| {
        let mut q = split_queue();
        q.add(&hal, &inp, &[], 7).unwrap();
        bencher.iter(|| black_box(q.poll_used(&hal).is_none()));
    });

    group.bench_function("packed_add_kick", |bencher| {
        let mut q = packed_queue();
        bencher.iter(|| {
            if q.free() < 2 {
                q.reset();
            }
            black_box(q.add(&hal, black_box(&out), &[], 1).is_ok() && q.kick(&hal))
        });
    });

    group.bench_function("packed_poll_used", |bencher| {
        let mut q = packed_queue();
        let mut pos = 0u16;
        let mut wrap = true;
        bencher.iter(|| {
            if q.free() < 1 {
                q.reset();
                pos = 0;
                wrap = true;
            }
            q.add(&hal, &inp, &[], 7).unwrap();
            packed_device_use(&mut q, pos, wrap);
            pos += 1;
            if pos == RING {
                pos = 0;
                wrap = !wrap;
            }
            black_box(q.poll_used(&hal).map(|u| u.token))
        });
    });

    group.bench_function("packed_poll_empty", |bencher| {
        let mut q = packed_queue();
        q.add(&hal, &inp, &[], 7).unwrap();
        bencher.iter(|| black_box(q.poll_used(&hal).is_none()));
    });

    group.bench_function("net_tx_hdr_segments", |bencher| {
        let mut q = split_queue();
        let mut hdr = HostDma::new(vec![0u8; 12], BusAddr(0x50_0000));
        let payload = [Segment::new(BusAddr(0x30_1000), 1514)];
        bencher.iter(|| {
            if q.free() < 2 {
                q.reset();
            }
            let h = tx_header(black_box(TxOffload::Csum {
                start: 34,
                offset: 16,
            }));
            pure_hw::DmaBuffer::write_bytes(&mut hdr, 0, &h.encode());
            black_box(
                transmit(
                    &mut q,
                    &hal,
                    Segment::new(BusAddr(0x50_0000), 12),
                    &payload,
                    3,
                )
                .is_ok(),
            )
        });
    });

    group.bench_function("blk_request_build", |bencher| {
        let mut area = HostDma::new(vec![0u8; ReqBuf::LEN], BusAddr(0x60_0000));
        let rb = ReqBuf { offset: 0 };
        let data = [
            Segment::new(BusAddr(0x70_0000), 4096),
            Segment::new(BusAddr(0x70_1000), 4096),
        ];
        let mut scratch = [Segment::default(); 4];
        bencher.iter(|| {
            let xfer = Transfer::new(black_box(Request::Out { sector: 8 }), &data);
            let (hdr, status) = rb.stage(&mut area, &xfer.req.header(0)).unwrap();
            let (out, inp) = xfer.req.chain(hdr, &data, status, &mut scratch).unwrap();
            black_box((out.len(), inp.len()))
        });
    });

    group.bench_function("blk_submit_kick", |bencher| {
        let mut q = split_queue();
        let mut area = HostDma::new(vec![0u8; ReqBuf::LEN], BusAddr(0x60_0000));
        let rb = ReqBuf { offset: 0 };
        let data = [Segment::new(BusAddr(0x70_0000), 4096)];
        let mut scratch = [Segment::default(); 4];
        bencher.iter(|| {
            if q.free() < 3 {
                q.reset();
            }
            let xfer = Transfer::new(Request::In { sector: 8 }, &data);
            pure_virtio::blk::submit(&mut q, &hal, &xfer, &rb, &mut area, 5u32, &mut scratch)
                .unwrap();
            black_box(q.kick(&hal))
        });
    });

    group.bench_function("scsi_read10_submit_kick", |bencher| {
        use pure_virtio::scsi::{self, Request as ScsiRequest, pure_scsi, wire::Lun};
        let mut q = split_queue();
        let mut area = HostDma::new(vec![0u8; scsi::ReqBuf::LEN], BusAddr(0x60_0000));
        let rb = scsi::ReqBuf { offset: 0 };
        let lun = Lun::new(0, 0).unwrap();
        let data = [Segment::new(BusAddr(0x70_0000), 4096)];
        let mut scratch = [Segment::default(); 4];
        bencher.iter(|| {
            if q.free() < 2 {
                q.reset();
            }
            let cmd = pure_scsi::Command::read10(black_box(8), 8, false, 512);
            let xfer = scsi::Transfer::read(ScsiRequest::new(lun, 9, cmd.cdb.as_bytes()), &data);
            scsi::submit(&mut q, &hal, &rb, &mut area, &xfer, 5u32, &mut scratch).unwrap();
            black_box(q.kick(&hal))
        });
    });

    group.bench_function("gpu_flush_submit_kick", |bencher| {
        use pure_virtio::gpu::wire::{Command, Rect};
        use pure_virtio::gpu::{self, CmdBuf};
        let mut q = split_queue();
        let mut area = HostDma::new(vec![0u8; CmdBuf::LEN], BusAddr(0x60_0000));
        let cb = CmdBuf { offset: 0 };
        let mut scratch = [Segment::default(); 2];
        bencher.iter(|| {
            if q.free() < 2 {
                q.reset();
            }
            let xfer = gpu::Transfer::new(Command::ResourceFlush {
                r: Rect::new(0, 0, black_box(1024), 768),
                resource_id: 1,
            });
            gpu::submit(&mut q, &hal, &cb, &mut area, &xfer, 5u32, &mut scratch).unwrap();
            black_box(q.kick(&hal))
        });
    });

    group.finish();
    let _ = OutHdr::default();
}

criterion_group!(benches, bench);
criterion_main!(benches);
