//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences are no-ops. What remains is the
//! driver's own work per I/O.
//!
//! * `encode_raid_read`: a RAID path READ (10) head and its one
//!   descriptor, chunked into a 128-byte inbound element.
//! * `submit_complete_4k_read`: reserve a slot, write its record, post
//!   the IU, fence, one producer index store; a fake firmware consumes
//!   the element and posts a success response; one producer load, a
//!   fence, the 16-byte response, the record, the slot released, the
//!   consumer index stored.
//! * `poll_idle`: the completion check with a command in flight and
//!   nothing posted.

#![allow(missing_docs, clippy::many_single_char_names)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Segment};
use scsi::Command;
use smartpqi::io::{
    CONTROL_IDS, Created, ErrorBuffer, Geometry, IoQueue, Nexus, Path, QueueState, Request,
};
use smartpqi::wire::bmic::LunAddr;
use smartpqi::wire::iu::{Direction, Iu, PathIu, RaidRequest, Response, SgList};
use smartpqi::wire::{ERROR_ELEMENT_BYTES, PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS};

type M = ArrayMmio<0x100>;
type Dma = HostDma<Vec<u8>>;

const GEO: Geometry = Geometry {
    iq_elements: 10,
    oq_elements: 19,
    max_sg_per_iu: 68,
    multi_lun: false,
};

fn queue(regs: &M) -> IoQueue<&M, Dma> {
    let l = GEO.layout(32, 16);
    let state = QueueState {
        raid_pi: 0,
        aio_pi: 0,
        oq_ci: 0,
        outstanding: 0,
        created: Some(Created {
            raid_iq: 2,
            aio_iq: 3,
            oq: 3,
            raid_pi: 0x10,
            aio_pi: 0x14,
            oq_ci: 0x18,
        }),
        fault: None,
        progress: 0,
    };
    IoQueue::from_parts(
        regs,
        HostDma::new(vec![0u8; l.bytes()], BusAddr(0x10_0000)),
        &GEO,
        32,
        16,
        0,
        CONTROL_IDS,
        state,
    )
    .unwrap()
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let seg = [Segment::new(BusAddr(0x40_0000), 4096)];
    let cmd = Command::read10(100, 8, false, 512);
    let lun = LunAddr([0, 0, 0, 0x40, 0, 0, 0, 0]);
    let errs = ErrorBuffer::new(
        HostDma::new(vec![0u8; 64 * ERROR_ELEMENT_BYTES], BusAddr(0x80_0000)),
        64,
    )
    .unwrap();

    let mut g = c.benchmark_group("smartpqi");
    g.throughput(Throughput::Elements(1));

    g.bench_function("encode_raid_read", |b| {
        let r = RaidRequest {
            lun,
            ml_lun: 0,
            cdb: cmd.cdb,
            direction: Direction::Read,
            buffer_length: 4096,
            high_priority: false,
            timeout: 0,
            driver_flags: 0,
        };
        let mut e = [0u8; 128];
        b.iter(|| {
            let list = SgList::new(1, 68);
            let iu = PathIu {
                head: r.head(black_box(7), 3, list),
                segs: &seg,
                list,
                chain: 0,
            };
            iu.chunk(0, &mut e);
            black_box(&e);
        });
    });

    let regs = M::new();
    let req = Request {
        nexus: Nexus {
            addr: lun,
            lun: 0,
            physical: false,
        },
        path: Path::Raid { timeout: 0 },
        command: cmd,
        data: &seg,
        high_priority: false,
    };
    g.bench_function("submit_complete_4k_read", |b| {
        let mut q = queue(&regs);
        let l = *q.layout();
        let mut ci = 0u32;
        let mut pi = 0u32;
        b.iter(|| {
            let tag = q.submit(&hal, black_box(&req)).unwrap();
            // Firmware: consume the element, post the response.
            ci = (ci + 1) % GEO.iq_elements;
            let mem = q.buffer_mut();
            mem.write_u32_le(l.raid_ci(), ci);
            let r = Response {
                iu_type: PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS,
                request_id: CONTROL_IDS + u16::from(tag),
                word10: 0,
                tail: 0,
            };
            mem.write_bytes(l.oq() + pi as usize * 16, &r.encode());
            pi = (pi + 1) % GEO.oq_elements;
            mem.write_u32_le(l.oq_pi(), pi);
            for c in q.completions(&hal, &errs) {
                black_box(c);
            }
        });
    });

    g.bench_function("poll_idle", |b| {
        let mut q = queue(&regs);
        q.submit(&hal, &req).unwrap();
        b.iter(|| black_box(q.completions(&hal, &errs).count()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
