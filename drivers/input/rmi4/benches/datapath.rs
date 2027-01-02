//! What a report costs: decoding five contacts, and a whole attention over
//! the ideal adapter and the model (so an upper bound on the driver's
//! share).

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use hw::hal::block_on;
use i2c::{Client, Emulated, Func};
use i2c_model::{ModelConfig as BusConfig, SimI2c, TargetBus};
use rmi4::wire::{f11, f12};
use rmi4::{ADDR, Config, Rmi4};
use rmi4_model::{ModelConfig, Rmi4Model, Touch};

fn bench(c: &mut Criterion) {
    let data = [0x55u8; 42];
    c.bench_function("f11_touches_5", |b| {
        b.iter(|| f11::touches(black_box(&data[..27]), 5, Some(1057)));
    });
    c.bench_function("f12_touches_5", |b| {
        b.iter(|| f12::touches(black_box(&data[2..]), Some(1057)));
    });
    let hal = NopHal::new();
    let cfg = BusConfig {
        func: BusConfig::default().func | Func::SMBUS_HOST_NOTIFY,
        record: false,
    };
    let pad = Rmi4Model::new(ModelConfig::clickpad());
    let mut bus = Emulated(SimI2c::with_config(TargetBus::new().with(ADDR, pad), cfg));
    let mut pad = Rmi4::new(Client::new(ADDR), Config::SYNAPTICS).unwrap();
    block_on(pad.start(&mut bus, &hal), || {}).unwrap();
    c.bench_function("attention_simi2c", |b| {
        b.iter(|| {
            let m = bus.0.bus.target_mut::<Rmi4Model>(ADDR).unwrap();
            m.touch(&[Some(Touch::default())]);
            black_box(block_on(pad.attention(&mut bus, &hal), || {}).unwrap())
        });
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
