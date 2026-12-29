//! Data-path cost: the service step (the interrupt handler body) against
//! registers that are a plain `ArrayMmio`, with `NopHal` for the control
//! path that sets it up; the pure arithmetic; and, for scale, a whole
//! transfer against the model in halos-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::hal::block_on;
use hw::{ArrayMmio, NopHal};
use i2c::{Addr, Client, Msg};
use i2c_designware::regs::{
    COMP_TYPE_VALUE, IC_COMP_PARAM_1, IC_COMP_TYPE, IC_COMP_VERSION, IC_DATA_CMD, IC_INTR_STAT,
    IC_RAW_INTR_STAT, IC_RXFLR, INTR_RX_FULL, INTR_TX_EMPTY,
};
use i2c_designware::timing::{self, SclCounts, TimingInputs};
use i2c_designware::{AbortSource, Config, Controller, FwTimings, Progress};
use i2c_designware_model::{DesignWareModel, ModelConfig};
use i2c_model::Eeprom;
use sim::{DMA_BASE, Sim};

type Regs = ArrayMmio<64>;
type BenchHal = NopHal;

/// A controller over a register array that says: DesignWare 2.01a, 64-deep
/// FIFOs, initialised and ready.
/// An LPSS I2C function as `intel-lpss` describes it (`bxt_i2c_info`).
const BXT: FwTimings = FwTimings {
    bus_freq_hz: None,
    sda_hold_ns: 42,
    sda_fall_ns: 171,
    scl_fall_ns: 208,
};

fn controller(regs: &Regs) -> Controller<&Regs> {
    regs.set_word(IC_COMP_TYPE.offset, COMP_TYPE_VALUE);
    regs.set_word(IC_COMP_VERSION.offset, 0x3230_312a);
    regs.set_word(
        IC_COMP_PARAM_1.offset,
        (63 << 16) | (63 << 8) | (3 << 2) | 0x82,
    );
    let cfg = Config::for_platform(Some(133_000), &BXT);
    let mut dw = Controller::new(regs, cfg).unwrap();
    block_on(dw.init(&BenchHal::new()), || {}).unwrap();
    dw
}

/// What a reader inspects with `cargo asm`: one service step with nothing
/// pending (a status read, a mask, a compare).
#[inline(never)]
pub fn probe_service_idle(dw: &mut Controller<&Regs>, msgs: &mut [Msg<'_>]) -> Progress {
    dw.service(msgs)
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    let hal = BenchHal::new();

    // TX_EMPTY with an empty FIFO: one step queues 64 write commands.
    g.throughput(Throughput::Elements(64));
    g.bench_function("service_fill_tx_64", |b| {
        let regs = Regs::new();
        let mut dw = controller(&regs);
        let data = vec![0xa5u8; 1 << 16];
        let mut msgs = [Msg::write(Addr::new(0x50), &data)];
        block_on(dw.begin(&hal, &msgs), || {}).unwrap();
        {
            regs.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY);
            regs.set_word(IC_INTR_STAT.offset, INTR_TX_EMPTY);
        }
        b.iter(|| {
            if dw.transfer_state().write_index() != 0 {
                block_on(dw.begin(&hal, &msgs), || {}).unwrap();
                {
                    regs.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY);
                    regs.set_word(IC_INTR_STAT.offset, INTR_TX_EMPTY);
                }
            }
            black_box(dw.service(&mut msgs))
        });
    });

    // RX_FULL with 64 bytes waiting: one step drains them into the buffer
    // (and TX_EMPTY queues the next 64 reads).
    g.bench_function("service_drain_rx_64", |b| {
        let regs = Regs::new();
        let mut dw = controller(&regs);
        let mut buf = vec![0u8; 1 << 16];
        let mut msgs = [Msg::read(Addr::new(0x50), &mut buf)];
        block_on(dw.begin(&hal, &msgs), || {}).unwrap();
        {
            regs.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY);
            regs.set_word(IC_INTR_STAT.offset, INTR_TX_EMPTY);
        }
        dw.service(&mut msgs);
        regs.set_word(IC_RXFLR.offset, 64);
        regs.set_word(IC_DATA_CMD.offset, 0x3c);
        {
            regs.set_word(IC_RAW_INTR_STAT.offset, INTR_RX_FULL | INTR_TX_EMPTY);
            regs.set_word(IC_INTR_STAT.offset, INTR_RX_FULL | INTR_TX_EMPTY);
        }
        b.iter(|| {
            if dw.transfer_state().read_index() != 0 || dw.transfer_state().is_done() {
                block_on(dw.begin(&hal, &msgs), || {}).unwrap();
                {
                    regs.set_word(IC_RAW_INTR_STAT.offset, INTR_TX_EMPTY);
                    regs.set_word(IC_INTR_STAT.offset, INTR_TX_EMPTY);
                }
                dw.service(&mut msgs);
                {
                    regs.set_word(IC_RAW_INTR_STAT.offset, INTR_RX_FULL | INTR_TX_EMPTY);
                    regs.set_word(IC_INTR_STAT.offset, INTR_RX_FULL | INTR_TX_EMPTY);
                }
            }
            black_box(dw.service(&mut msgs))
        });
    });

    g.throughput(Throughput::Elements(1));
    g.bench_function("service_idle", |b| {
        let regs = Regs::new();
        let mut dw = controller(&regs);
        let data = [0u8; 4];
        let mut msgs = [Msg::write(Addr::new(0x50), &data)];
        block_on(dw.begin(&hal, &msgs), || {}).unwrap();
        {
            regs.set_word(IC_RAW_INTR_STAT.offset, 0);
            regs.set_word(IC_INTR_STAT.offset, 0);
        }
        b.iter(|| black_box(probe_service_idle(&mut dw, &mut msgs)));
    });

    g.bench_function("abort_kind", |b| {
        b.iter(|| black_box(AbortSource(black_box(0x1008)).kind()));
    });

    g.bench_function("set_timings_master", |b| {
        let inp = TimingInputs {
            bus_freq_hz: 400_000,
            clk_khz: Some(133_000),
            sda_fall_ns: 171,
            scl_fall_ns: 208,
            bus_capacitance_pf: 100,
            clk_freq_optimized: false,
            preset: SclCounts::default(),
            current: SclCounts::default(),
            param1: i2c_designware::regs::CompParam1(3 << 2),
        };
        b.iter(|| black_box(timing::set_timings_master(black_box(&inp))));
    });

    // A whole 16-byte register read (write offset, repeated START, read)
    // through `I2c::transfer` against the model in halos-sim: driver plus
    // model plus the simulator's executor, an upper bound on the driver's share.
    g.bench_function("write_read_16_sim", |b| {
        let a = Addr::new(0x50);
        let model = DesignWareModel::new(ModelConfig::default()).with(a, Eeprom::default());
        let sim = Sim::new(model, DMA_BASE);
        sim.set_tracing(false);
        sim.with_device(|d, _| d.bus_mut().set_recording(false));
        let cfg = Config::for_platform(Some(133_000), &BXT);
        let mut dw = Controller::new(sim.mmio(), cfg).unwrap();
        sim.run(dw.init(&sim)).unwrap();
        let c = Client::new(a);
        let mut out = [0u8; 16];
        b.iter(|| {
            sim.run(c.write_read(&mut dw, &sim, &[0], &mut out))
                .unwrap();
            black_box(out[15])
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
