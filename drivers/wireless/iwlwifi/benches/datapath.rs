//! Data-path cost: a frame onto a TX queue and its reclaim (gen2 and gen1
//! TFDs), a command onto the command queue, the interrupt cause decode and
//! the ICT fold,
//! against `NopHal` + `ArrayMmio` + `HostDma`, and the firmware-file walk.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal, Segment};
use iwlwifi::family::{MAC_9000, MAC_TY};
use iwlwifi::irq::{Irq, ict_to_inta};
use iwlwifi::queue::cmdq::CmdQueue;
use iwlwifi::queue::txq::{TX_SLOT, TxQueue};
use iwlwifi::wire::cmd::{CmdId, op};
use iwlwifi::wire::tlv::{FwFile, Tlvs, ty, write_file};

type D = HostDma<Vec<u8>>;
type Q<'a> = TxQueue<&'a ArrayMmio<0x200>, D>;

/// What a reader inspects with `cargo asm`: one frame onto the ring (two
/// copies into the slot, the TFD, the byte count, a fence, one store).
#[inline(never)]
pub fn probe_transmit(q: &mut Q<'_>, hal: &NopHal, cmd: &[u8; 40], seg: Segment) -> bool {
    q.transmit(hal, cmd, 1500, &[seg]).is_ok()
}

fn bench(c: &mut Criterion) {
    let hal = NopHal::new();
    let mmio = ArrayMmio::<0x200>::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let mut q: Q<'_> = TxQueue::new(
        &mmio,
        HostDma::new(vec![0; 256 * 256], BusAddr(0x10_0000)),
        HostDma::new(vec![0; 256 * TX_SLOT], BusAddr(0x20_0000)),
        HostDma::new(vec![0; Q::bc_bytes(&MAC_TY)], BusAddr(0x30_0000)),
        256,
        &MAC_TY,
    )
    .unwrap();
    q.activate(4, 0);
    let cmd = [0x42u8; 40];
    let seg = Segment::new(BusAddr(0x9000_0000), 1500);
    g.bench_function("transmit_and_reclaim", |b| {
        b.iter(|| {
            black_box(probe_transmit(&mut q, &hal, black_box(&cmd), seg));
            let ssn = (q.state().write & 0xff) as u16;
            black_box(q.reclaim(&hal, ssn))
        });
    });

    // The gen1 transport (9000): 128-byte TFDs, the byte count with its
    // mirror, the scratch pointer filled in.
    let mut q1: Q<'_> = TxQueue::new(
        &mmio,
        HostDma::new(vec![0; 256 * 128], BusAddr(0x60_0000)),
        HostDma::new(vec![0; 256 * TX_SLOT], BusAddr(0x70_0000)),
        HostDma::new(vec![0; Q::bc_bytes(&MAC_9000)], BusAddr(0x80_0000)),
        256,
        &MAC_9000,
    )
    .unwrap();
    q1.activate(4, 0);
    let mut cmd1 = [0u8; 80];
    cmd1[..2].copy_from_slice(&1500u16.to_le_bytes());
    g.bench_function("transmit_and_reclaim_gen1", |b| {
        b.iter(|| {
            black_box(q1.transmit(&hal, black_box(&cmd1), 1500, &[seg]).is_ok());
            let ssn = (q1.state().write & 0xff) as u16;
            black_box(q1.reclaim(&hal, ssn))
        });
    });

    let mut cq = CmdQueue::new(
        iwlwifi::wire::tfd::TfdFormat::Tfh,
        HostDma::new(vec![0; 128 * 256], BusAddr(0x40_0000)),
        HostDma::new(vec![0; 128 * 512], BusAddr(0x50_0000)),
        128,
        65536,
        0,
    )
    .unwrap();
    let payload = [7u8; 64];
    g.bench_function("submit_and_complete_cmd", |b| {
        b.iter(|| {
            let s = cq
                .submit(
                    &hal,
                    &mmio,
                    CmdId::legacy(op::ECHO_CMD),
                    black_box(&payload),
                    &[],
                )
                .unwrap();
            black_box(cq.complete(s))
        });
    });

    g.bench_function("irq_decode", |b| {
        let i = Irq {
            hw: 1 << 25,
            fh: 1,
            ..Irq::default()
        };
        b.iter(|| {
            let i = black_box(i);
            black_box((i.fw_error(), i.rx(0), i.alive()))
        });
    });
    g.bench_function("ict_fold", |b| {
        b.iter(|| black_box(ict_to_inta(black_box(0x000C_8083))));
    });

    let secs: Vec<Vec<u8>> = (0..32u32)
        .map(|i| {
            let mut v = (0x40_0000 + i * 0x1000).to_le_bytes().to_vec();
            v.extend_from_slice(&[i as u8; 1024]);
            v
        })
        .collect();
    let tl: Vec<(u32, &[u8])> = secs.iter().map(|s| (ty::SEC_RT, s.as_slice())).collect();
    let mut file = vec![0u8; 64 * 1024];
    let n = write_file(&mut file, 1, 1, &tl).unwrap();
    g.bench_function("tlv_walk_32_sections", |b| {
        b.iter(|| black_box(Tlvs::new(black_box(&file[88..n])).count()));
    });
    g.bench_function("fw_parse_32_sections", |b| {
        b.iter(|| black_box(FwFile::parse(black_box(&file[..n]), true).is_ok()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
