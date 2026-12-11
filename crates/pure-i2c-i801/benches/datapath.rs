//! Cost of the driver's own work per SMBus transaction: the pure
//! decisions, a whole Read Byte Data against registers that are a plain
//! `ArrayMmio` (the status word preset to "done", so the wait returns at
//! its first poll), the Host Notify poll, and, for scale, transactions
//! against the controller model in pure-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, NopHal, hal::block_on};
use pure_i2c::{Addr, Client, Data, Protocol, ReadWrite, Xfer};
use pure_i2c_i801::xfer::{classify, plan};
use pure_i2c_i801::{Config, Controller, quirks::FEATURES_ICH5};
use pure_i2c_i801_model::{I801Model, ICH9_SMBUS, SimPci};
use pure_i2c_model::Eeprom;
use pure_sim::pci::ConfigBytes;
use pure_sim::{BusAddr, Sim};

type H = NopHal<ArrayMmio<8>, HostDma<Vec<u8>>>;

/// What a reader inspects with `cargo asm`: the Host Notify poll when
/// nothing arrived (one status load, a test, a return).
#[inline(never)]
pub fn probe_poll_host_notify(c: &mut Controller<&ArrayMmio<8>, &ConfigBytes>) -> bool {
    c.poll_host_notify().is_some()
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let x = Xfer::new(Addr::new(0x50), ReadWrite::Read, 0x10, Protocol::BlockData);
    g.bench_function("plan_block_read", |b| {
        let d = Data::new();
        b.iter(|| black_box(plan(black_box(&x), &d, FEATURES_ICH5, false).unwrap()));
    });
    g.bench_function("classify_status", |b| {
        b.iter(|| black_box(classify(black_box(0x04), black_box(false))));
    });

    let regs = ArrayMmio::<8>::new();
    let pci = ConfigBytes::new();
    let hal = H::new();
    let cfg = Config::for_pci(ICH9_SMBUS).unwrap();
    let mut ctrl = Controller::new(&regs, &pci, cfg).unwrap();
    g.bench_function("read_byte_data_arraymmio", |b| {
        let spd = Client::new(Addr::new(0x50));
        b.iter(|| {
            regs.set_word(0, 0x02); // SMBHSTSTS = INTR, not busy
            black_box(block_on(spd.read_byte_data(&mut ctrl, &hal, 0x10), || {}).unwrap())
        });
    });
    g.bench_function("poll_host_notify_idle", |b| {
        b.iter(|| black_box(probe_poll_host_notify(&mut ctrl)));
    });

    // Whole transactions against the model: driver + model + pure-sim's
    // executor (an upper bound on the driver's share).
    let mut m = I801Model::q35();
    m.bus_mut().attach(Addr::new(0x50), Eeprom::from_fn(|i| i));
    m.bus_mut().set_recording(false);
    let sim = Sim::new(m, BusAddr(0x1000_0000));
    sim.set_tracing(false);
    let mut smbus = Controller::new(sim.mmio(), SimPci(sim.clone()), cfg).unwrap();
    smbus.init_pci(&sim).unwrap();
    let spd = Client::new(Addr::new(0x50));
    g.bench_function("read_byte_data_sim", |b| {
        b.iter(|| black_box(sim.run(spd.read_byte_data(&mut smbus, &sim, 0x10)).unwrap()));
    });
    g.bench_function("read_i2c_block_32_sim", |b| {
        let mut out = [0u8; 32];
        b.iter(|| {
            black_box(
                sim.run(spd.read_i2c_block_data(&mut smbus, &sim, 0, &mut out))
                    .unwrap(),
            )
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
