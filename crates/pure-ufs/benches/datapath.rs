//! Data-path cost against a `Hal` with no device behind it: MMIO is an
//! array, DMA is a `Vec<u8>`, fences and the clock are no-ops. What remains
//! is the driver's own work per I/O.
//!
//! * `build_command_upiu`: the 32-byte COMMAND UPIU for a READ (10).
//! * `legacy_issue_complete_4k_read`: reserve a tag, write the UPIU, zero
//!   the response header, one PRDT entry, the 32-byte UTRD, fence, one
//!   doorbell store; a fake controller writes OCS and clears the doorbell
//!   bit; one `UTRLDBR` load, a fence, the OCS byte and 16 bytes of
//!   response, the tag released.
//! * `mcq_issue_complete_4k_read`: the same through an MCQ queue: UTRD
//!   into the SQ, `SQTP` store; a fake controller posts a CQE and moves
//!   `CQTP`; one `CQTP` load, the CQE, the response, one `CQHP` store.
//! * `poll_idle_*`: the completion check with a request in flight and
//!   nothing done.

#![allow(missing_docs, clippy::many_single_char_names)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, NopHal};
use pure_scsi::Command;
use pure_ufs::mcq::{HwQueue, McqConfig, McqRegs};
use pure_ufs::regs::REG_UTP_TRANSFER_REQ_DOOR_BELL;
use pure_ufs::ucd::ucd_size;
use pure_ufs::wire::upiu::{self, Header, trans};
use pure_ufs::wire::utrd::{CQE_SIZE, CqEntry, UTRD_SIZE};
use pure_ufs::{ListConfig, Queue, Quirks, Segment, TransferList, Transport};

/// 0x2000 bytes of registers: the standard block and one MCQ queue's
/// operation/runtime registers at 0x1000.
type M = ArrayMmio<2048>;
type BenchHal = NopHal<M, HostDma<Vec<u8>>>;

const PRDT: u16 = 8;

fn list() -> TransferList<BenchHal> {
    let cfg = ListConfig {
        nutrs: 32,
        prdt_entries: PRDT,
        s64: true,
        quirks: Quirks::NONE,
        interrupt: true,
    };
    let mut l = TransferList::new(
        cfg,
        ArrayMmio::new(),
        HostDma::new(vec![0u8; cfg.utrl_bytes()], BusAddr(0x10_0000)),
        HostDma::new(vec![0u8; cfg.ucd_bytes()], BusAddr(0x20_0000)),
    )
    .unwrap();
    l.on_operational();
    l
}

const RSP_OFF: usize = 512;

/// A fake controller finishing legacy `tag`: OCS success in the UTRD, a
/// RESPONSE UPIU header in the UCD, doorbell bit cleared.
#[inline(always)]
fn complete_legacy(l: &mut TransferList<BenchHal>, tag: u8, rsp: &[u8; 12]) {
    let size = ucd_size(PRDT);
    let (utrl, ucds) = l.buffers_mut();
    utrl.bytes_mut()[usize::from(tag) * UTRD_SIZE + 8] = 0;
    let r = usize::from(tag) * size + RSP_OFF;
    ucds.buffer_mut().bytes_mut()[r..r + 12].copy_from_slice(rsp);
    let db = l.mmio().word(REG_UTP_TRANSFER_REQ_DOOR_BELL.offset);
    l.mmio()
        .set_word(REG_UTP_TRANSFER_REQ_DOOR_BELL.offset, db & !(1 << tag));
}

fn mcq() -> HwQueue<BenchHal> {
    let cfg = McqConfig {
        id: 0,
        base: 0,
        depth: 32,
        prdt_entries: PRDT,
        s64: true,
        quirks: Quirks::NONE,
        tag_in_cqe: true,
        cq_interrupt: true,
        interrupt: true,
        regs: McqRegs {
            cfg: 0x400,
            sqd: 0x1000,
            sqis: 0x1014,
            cqd: 0x101C,
            cqis: 0x1024,
        },
    };
    let mut q = HwQueue::new(
        cfg,
        ArrayMmio::new(),
        HostDma::new(vec![0u8; cfg.sq_bytes()], BusAddr(0x30_0000)),
        HostDma::new(vec![0u8; cfg.cq_bytes()], BusAddr(0x40_0000)),
        HostDma::new(vec![0u8; cfg.ucd_bytes()], BusAddr(0x50_0000)),
    )
    .unwrap();
    q.make_operational();
    q
}

fn bench(c: &mut Criterion) {
    let hal = BenchHal::new();
    let seg = [Segment::new(BusAddr(0x80_0000), 4096)];
    let cmd = Command::read10(0x1234, 1, false, 4096);
    let rsp = Header {
        transaction_code: trans::RESPONSE,
        ..Header::default()
    }
    .encode();

    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("build_command_upiu", |b| {
        b.iter(|| {
            let c = black_box(&cmd);
            black_box(upiu::command(
                0,
                black_box(5),
                upiu::flags::READ,
                c.data_len,
                c.cdb.as_bytes(),
            ))
        });
    });

    g.bench_function("legacy_issue_complete_4k_read", |b| {
        let mut l = list();
        b.iter(|| {
            let t = l.reserve().unwrap();
            l.issue(&hal, t, 0, black_box(&cmd), false, &seg).unwrap();
            complete_legacy(&mut l, t.0, &rsp);
            let mut n = 0;
            for c in l.completions(&hal) {
                n += usize::from(c.outcome(Quirks::NONE).is_good());
            }
            assert_eq!(n, 1);
            black_box(n)
        });
    });

    g.bench_function("mcq_issue_complete_4k_read", |b| {
        let mut q = mcq();
        let mut cq_tail = 0u32;
        let entries = q.config().entries();
        b.iter(|| {
            let t = q.reserve().unwrap();
            q.issue(&hal, t, 0, black_box(&cmd), false, &seg).unwrap();
            // Fake controller: SQ head follows the tail, one CQE.
            let sqtp = q_mmio_word(&q, 0x1004);
            q_set_word(&q, 0x1000, sqtp);
            let cqe = CqEntry {
                command_desc_base_addr: 0x50_0000 + u64::from(t.0) * ucd_size(PRDT) as u64,
                task_tag: t.0,
                ..CqEntry::default()
            };
            let (cqb, ucds) = q.buffers_mut();
            let o = cq_tail as usize * CQE_SIZE;
            cqb.bytes_mut()[o..o + CQE_SIZE].copy_from_slice(&cqe.encode());
            let r = usize::from(t.0) * ucd_size(PRDT) + RSP_OFF;
            ucds.buffer_mut().bytes_mut()[r..r + 12].copy_from_slice(&rsp);
            cq_tail = (cq_tail + 1) % entries;
            q_set_word(&q, 0x101C + 4, cq_tail * CQE_SIZE as u32);
            let mut n = 0;
            for c in q.completions(&hal) {
                n += usize::from(c.outcome(Quirks::NONE).is_good());
            }
            assert_eq!(n, 1);
            black_box(n)
        });
    });

    g.bench_function("poll_idle_legacy", |b| {
        let mut l = list();
        let t = l.reserve().unwrap();
        l.issue(&hal, t, 0, &cmd, false, &seg).unwrap();
        l.mmio()
            .set_word(REG_UTP_TRANSFER_REQ_DOOR_BELL.offset, 1 << t.0);
        b.iter(|| black_box(l.has_completions()));
    });

    g.bench_function("poll_idle_mcq", |b| {
        let mut q = mcq();
        let t = q.reserve().unwrap();
        q.issue(&hal, t, 0, &cmd, false, &seg).unwrap();
        b.iter(|| black_box(q.has_completions()));
    });

    g.finish();
}

fn q_mmio_word(q: &HwQueue<BenchHal>, off: usize) -> u32 {
    q.mmio().word(off)
}
fn q_set_word(q: &HwQueue<BenchHal>, off: usize, v: u32) {
    q.mmio().set_word(off, v);
}

criterion_group!(benches, bench);
criterion_main!(benches);
