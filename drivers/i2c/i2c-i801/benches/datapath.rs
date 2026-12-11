//! Cost of the driver's own work per SMBus transaction: the pure
//! decisions, a whole Read Byte Data against registers that are a plain
//! `ArrayMmio` (the status word preset to "done", so the wait returns at
//! its first poll), the Host Notify poll, and, for scale, transactions
//! against the controller model in pure-sim.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, NopHal, hal::block_on};
use i2c::{Addr, Client, Data, Protocol, ReadWrite, Xfer};
use i2c_i801::xfer::{classify, plan};
use i2c_i801::{Config, Controller, quirks::FEATURES_ICH5};
use i2c_i801_model::{I801Model, ICH9_SMBUS, SimPci};
use i2c_model::Eeprom;
use sim::pci::ConfigBytes;
use sim::{DMA_BASE, Sim};

type H = NopHal<ArrayMmio<8>, HostDma<Vec<u8>>>;

/// What a reader inspects with `cargo asm`: the interrupt handle when
/// nothing arrived (one status load, a test, a return).
#[inline(never)]
pub fn probe_take_irq(c: &i2c_i801::IrqHandle<&ArrayMmio<8>>) -> bool {
    c.take_irq().host_notify.is_some()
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
    let cfg = Config::for_pci(hw::PciKey::new(ICH9_SMBUS)).unwrap();
    let mut ctrl = Controller::new(&regs, &pci, cfg).unwrap();
    g.bench_function("read_byte_data_arraymmio", |b| {
        let spd = Client::new(Addr::new(0x50));
        b.iter(|| {
            regs.set_word(0, 0x02); // SMBHSTSTS = INTR, not busy
            black_box(block_on(spd.read_byte_data(&mut ctrl, &hal, 0x10), || {}).unwrap())
        });
    });
    let irq = ctrl.irq_handle();
    g.bench_function("take_irq_idle", |b| {
        b.iter(|| black_box(probe_take_irq(&irq)));
    });

    // Whole transactions against the model: driver + model + pure-sim's
    // executor (an upper bound on the driver's share).
    let mut m = I801Model::q35();
    m.bus_mut().attach(Addr::new(0x50), Eeprom::from_fn(|i| i));
    m.bus_mut().set_recording(false);
    let sim = Sim::new(m, DMA_BASE);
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
