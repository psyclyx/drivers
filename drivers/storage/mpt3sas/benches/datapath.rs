//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences are no-ops. What remains is the
//! driver's own work per I/O.
//!
//! * `encode_scsi_io`: the SCSI IO header and one IEEE element for a
//!   READ (10), into a stack frame.
//! * `submit_complete_4k_read`: reserve a SMID, build and copy the frame,
//!   fence, one 64-bit descriptor store; a fake IOC posts a success
//!   descriptor; one descriptor load, a fence, the tag released, the
//!   descriptor marked unused, the host index written.
//! * `poll_idle`: the completion check with a command in flight and
//!   nothing posted.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Segment};
use mpt3sas::io::{MessageUnit, Request};
use mpt3sas::queue::{Choice, Geometry};
use mpt3sas::quirks::{Board, MpiVersion, Quirks};
use mpt3sas::wire::desc::ReplyDescriptor;
use mpt3sas::wire::ioc::IocFacts;
use mpt3sas::wire::scsi_io::ScsiIo;
use mpt3sas::wire::{function, sgl};
use scsi::Command;

type M = ArrayMmio<0x400>;
type Dma = HostDma<Vec<u8>>;

fn geo() -> Geometry {
    let facts = IocFacts {
        msg_version: 0x0205,
        request_credit: 1000,
        high_priority_credit: 100,
        max_chain_depth: 128,
        max_msix_vectors: 16,
        ioc_request_frame_size: 32,
        ioc_max_chain_segment_size: 8,
        reply_frame_size: 32,
        max_reply_descriptor_post_queue_depth: 0x4000,
        ..IocFacts::default()
    };
    let board = Board {
        version: MpiVersion::Mpi25,
        quirks: Quirks::NONE,
    };
    Geometry::new(
        &facts,
        &board,
        Choice {
            slots: 32,
            msix_vectors: 0,
            chains: 4,
        },
    )
    .unwrap()
}

fn unit(regs: &M) -> MessageUnit<&M, Dma> {
    let g = geo();
    let mut mu = MessageUnit::new(
        regs,
        HostDma::new(vec![0u8; g.requests_bytes()], BusAddr(0x10_0000)),
        HostDma::new(vec![0u8; g.replies_bytes()], BusAddr(0x40_0000)),
        &g,
    )
    .unwrap();
    mu.reset();
    mu
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let seg = [Segment::new(BusAddr(0x80_0000), 4096)];
    let cmd = Command::read10(100, 8, false, 512);
    let req = Request {
        dev_handle: 9,
        lun: 0,
        command: cmd,
        data: &seg,
        queue: 0,
    };

    let mut g = c.benchmark_group("mpt3sas");
    g.throughput(Throughput::Elements(1));

    g.bench_function("encode_scsi_io", |b| {
        let io = ScsiIo {
            function: function::SCSI_IO_REQUEST,
            dev_handle: 9,
            lun: 0,
            cdb: cmd.cdb,
            direction: cmd.direction,
            data_len: cmd.data_len,
            sense_low: 0x9000,
            tlr: false,
        };
        let shape = geo().sgl;
        let mut f = [0u8; 128];
        let mut ch = [0u8; 0];
        b.iter(|| {
            io.encode(&mut f);
            black_box(sgl::build(
                &shape,
                cmd.direction,
                black_box(&seg),
                &mut f,
                &mut ch,
                0,
            ))
        });
    });

    let regs = M::new();
    let mut mu = unit(&regs);
    let g0 = geo();
    let mut at = 0u16;
    g.bench_function("submit_complete_4k_read", |b| {
        b.iter(|| {
            let smid = mu.submit(&hal, black_box(&req)).unwrap();
            // The fake IOC: a success descriptor at the next slot.
            let (_, replies) = mu.buffers_mut();
            let off = g0.post_queue_offset(0) + usize::from(at) * 8;
            replies.write_u64_le(off, ReplyDescriptor::Success { msix: 0, smid }.encode());
            at = if at + 1 == g0.reply_post_depth {
                0
            } else {
                at + 1
            };
            black_box(mu.completions(&hal, 0).next())
        });
    });

    let regs = M::new();
    let mut mu = unit(&regs);
    mu.submit(&hal, &req).unwrap();
    g.bench_function("poll_idle", |b| {
        b.iter(|| black_box(mu.has_completions(&hal, 0)));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
