//! Data-path cost: one step of each state machine (a status read plus
//! that state's accesses) and the pure framing codecs, against registers
//! that are a plain `ArrayMmio` (the step takes no `Hal`); and, for scale,
//! a whole transaction against the model in pure-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::ArrayMmio;
use pure_ipmi::bt::BtTiming;
use pure_ipmi::kcs::KcsTiming;
use pure_ipmi::regs::{KCS_WRITE_STATE, RegLayout};
use pure_ipmi::wire::{DeviceId, Request, Response};
use pure_ipmi::{BtSm, KcsSm, KcsState, SystemInterface};
use pure_ipmi::{Config, Interface};
use pure_ipmi_model::{BtModel, KcsModel, ModelConfig};
use pure_sim::{BusAddr, Sim};

/// What a reader inspects with `cargo asm`: one `kcs_event` in the idle
/// state (a status read, a compare, a return).
#[inline(never)]
pub fn probe_kcs_idle_step(sm: &mut KcsSm, regs: &ArrayMmio<1>) -> pure_ipmi::SmResult {
    sm.step(regs, 250)
}

fn bench(c: &mut Criterion) {
    let regs = ArrayMmio::<1>::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("kcs_step_idle", |b| {
        let mut sm = KcsSm::new(RegLayout::DEFAULT, KcsTiming::LINUX);
        b.iter(|| black_box(probe_kcs_idle_step(&mut sm, &regs)));
    });

    g.bench_function("kcs_step_write_byte", |b| {
        // Status: WRITE_STATE, IBF clear. Every step writes one request byte.
        let regs = ArrayMmio::<1>::new();
        regs.set_word(0, u32::from(KCS_WRITE_STATE << 6) << 8);
        let mut sm = KcsSm::new(RegLayout::DEFAULT, KcsTiming::LINUX);
        let req = [0x18u8; 200];
        sm.start_transaction(&req).unwrap();
        sm.step(&regs, 0); // StartOp -> WaitWriteStart
        sm.step(&regs, 0); // -> WaitWrite
        b.iter(|| {
            if sm.state() != KcsState::WaitWrite {
                sm.reset();
                sm.start_transaction(&req).unwrap();
                sm.step(&regs, 0);
                sm.step(&regs, 0);
            }
            black_box(sm.step(&regs, 0))
        });
    });

    g.bench_function("bt_step_idle", |b| {
        let mut sm = BtSm::new(RegLayout::DEFAULT, BtTiming::LINUX);
        b.iter(|| black_box(sm.step(&regs, 250)));
    });

    g.bench_function("request_encode", |b| {
        let req = Request::new(0x06, 0x24).with_data(&[1, 2, 3, 4, 5, 6]);
        let mut out = [0u8; 16];
        b.iter(|| black_box(black_box(req).encode(&mut out).unwrap()));
    });

    g.bench_function("response_decode", |b| {
        let bytes = [
            0x1c, 0x01, 0x00, 0x20, 0x00, 0x00, 0x00, 0x02, 0x07, 0, 0, 0, 0, 0,
        ];
        b.iter(|| black_box(Response::decode(black_box(&bytes[..])).unwrap()));
    });

    g.bench_function("device_id_decode", |b| {
        let bytes = [
            0x20, 0x81, 0x01, 0x23, 0x02, 0x1f, 0x34, 0x12, 0x05, 0x78, 0x56,
        ];
        b.iter(|| black_box(DeviceId::decode(black_box(&bytes[..])).unwrap()));
    });

    // A whole Get Device ID through `Interface::get_device_id` against the
    // model in pure-sim: the driver plus the model plus the simulator's
    // executor and trace, so an upper bound on the driver's share.
    g.bench_function("kcs_get_device_id_sim", |b| {
        let sim = Sim::new(KcsModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
        sim.set_tracing(false);
        let mut kcs = Interface::kcs(sim.mmio(), Config::isa_kcs()).unwrap();
        b.iter(|| black_box(sim.run(kcs.get_device_id(&sim)).unwrap()));
    });
    g.bench_function("bt_get_device_id_sim", |b| {
        let sim = Sim::new(BtModel::new(ModelConfig::default()), BusAddr(0x1000_0000));
        sim.set_tracing(false);
        let mut bt = Interface::bt(sim.mmio(), Config::isa_bt()).unwrap();
        b.iter(|| black_box(sim.run(bt.get_device_id(&sim)).unwrap()));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
