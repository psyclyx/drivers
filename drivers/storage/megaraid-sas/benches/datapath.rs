//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences are no-ops. What remains is the
//! driver's own work per I/O.
//!
//! * `encode_ld_read`: the LD I/O frame header and one IEEE SGE for a
//!   READ (10), into a stack buffer.
//! * `submit_complete_4k_read`: reserve a tag, build and copy the frame,
//!   fence, one queue port store; a fake firmware writes the status and
//!   posts the context; one producer load, a fence, the context, the
//!   24-byte header, the tag released, the consumer index written back.
//! * `poll_idle`: the completion check with a command in flight and
//!   nothing posted.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Segment};
use megaraid_sas::io::{REPLY_ENTRIES, REPLY_PRODUCER, frame_pool_bytes};
use megaraid_sas::quirks::{Chip, ChipInfo};
use megaraid_sas::wire::frame::{MFI_FRAME_BYTES, cmd};
use megaraid_sas::wire::{ScsiFrame, SgeFormat};
use megaraid_sas::{Geometry, IoQueue, Request, Target};
use scsi::Command;

type M = ArrayMmio<0x100>;
type Dma = HostDma<Vec<u8>>;

fn geo() -> Geometry {
    Geometry {
        fw_cmds: 1008,
        max_sge: 80,
        sge: SgeFormat::Skinny,
        chip: ChipInfo::of(Chip::Gen2).unwrap(),
    }
}

fn queue(regs: &M) -> IoQueue<&M, Dma> {
    let g = geo();
    let mut q = IoQueue::new(
        regs,
        HostDma::new(vec![0u8; frame_pool_bytes(32)], BusAddr(0x10_0000)),
        HostDma::new(vec![0u8; g.reply_queue_bytes()], BusAddr(0x20_0000)),
        &g,
        32,
    )
    .unwrap();
    q.reset();
    q
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let seg = [Segment::new(BusAddr(0x40_0000), 4096)];
    let cmd = Command::read10(100, 8, false, 512);

    let mut g = c.benchmark_group("megaraid_sas");
    g.throughput(Throughput::Elements(1));

    g.bench_function("encode_ld_read", |b| {
        let f = ScsiFrame {
            cmd: cmd::LD_READ,
            target: 0,
            lun: 0,
            cdb: cmd.cdb,
            dir: cmd.direction,
            data_len: cmd.data_len,
            sense: 0x9000,
        };
        let mut out = [0u8; MFI_FRAME_BYTES];
        b.iter(|| black_box(f.encode(3, SgeFormat::Skinny, black_box(&seg), &mut out)));
    });

    let regs = M::new();
    let mut q = queue(&regs);
    let mut producer = 0u32;
    g.bench_function("submit_complete_4k_read", |b| {
        b.iter(|| {
            let req = Request {
                target: Target::Logical(0),
                lun: 0,
                command: cmd,
                data: &seg,
            };
            let tag = q.submit(&hal, black_box(&req)).unwrap();
            // The fake firmware: status OK in the frame (already zero),
            // the context posted, the producer advanced.
            let (_, reply) = q.buffers_mut();
            reply.write_u32_le(REPLY_ENTRIES + producer as usize * 4, u32::from(tag));
            producer = (producer + 1) % geo().reply_entries();
            reply.write_u32_le(REPLY_PRODUCER, producer);
            black_box(q.completions(&hal).next())
        });
    });

    let regs = M::new();
    let mut q = queue(&regs);
    let req = Request {
        target: Target::Logical(0),
        lun: 0,
        command: cmd,
        data: &seg,
    };
    q.submit(&hal, &req).unwrap();
    g.bench_function("poll_idle", |b| {
        b.iter(|| black_box(q.completions(&hal).next()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
