//! Data-path cost: the pure wire codecs, the sync interrupt entry, and a
//! whole input-report read (and a feature `GET_REPORT`) over the ideal
//! adapter `SimI2c` against the model, with `pure_hw::NopHal` as the
//! environment. The last two include the model and the simulated bus, so
//! they are an upper bound on the driver's share.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::hal::block_on;
use pure_hw::{ArrayMmio, NopHal};
use pure_i2c::{Addr, Client};
use pure_i2c_hid::wire::cmd::{self, Command, Opcode};
use pure_i2c_hid::wire::input::classify;
use pure_i2c_hid::wire::{HidDesc, ReportSizes, ReportType};
use pure_i2c_hid::{Config, I2cHid};
use pure_i2c_hid_model::{I2cHidModel, MOUSE_RDESC, ModelConfig, regs};
use pure_i2c_model::{SimI2c, TargetBus};

type Hal = NopHal<ArrayMmio<1>, HostDma<[u8; 8]>>;
const ADDR: Addr = Addr::new(0x2c);

/// What a reader inspects with `cargo asm`: the sync interrupt entry on a
/// 6-byte frame.
#[inline(never)]
pub fn probe_on_input(dev: &mut I2cHid, frame: &[u8]) -> pure_i2c_hid::Input {
    dev.on_input(frame)
}

fn bench(c: &mut Criterion) {
    let hal = Hal::new();
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    let desc = ModelConfig::default().desc.encode();
    g.bench_function("hid_desc_decode", |b| {
        b.iter(|| black_box(HidDesc::decode(black_box(&desc[..])).unwrap()));
    });

    g.bench_function("command_encode", |b| {
        b.iter(|| {
            black_box(
                Command::report(Opcode::GET_REPORT, ReportType::Feature, black_box(0x20)).encode(),
            )
        });
    });

    g.bench_function("set_report_request_8", |b| {
        let mut out = [0u8; 32];
        let data = [1u8, 2, 3, 4, 5, 6, 7, 8];
        b.iter(|| {
            black_box(cmd::set_report_request(
                &mut out,
                5,
                6,
                ReportType::Feature,
                black_box(0x20),
                &data,
            ))
        });
    });

    g.bench_function("input_classify", |b| {
        b.iter(|| black_box(classify(black_box(6), black_box(64), false, false)));
    });

    g.bench_function("rdesc_scan_mouse", |b| {
        b.iter(|| black_box(ReportSizes::scan(black_box(MOUSE_RDESC)).unwrap()));
    });

    // A device with its descriptor known, for the sync entry and the reads.
    let mut bus =
        SimI2c::new(TargetBus::new().with(ADDR, I2cHidModel::new(ModelConfig::default())));
    bus.bus.set_recording(false);
    let mut dev = I2cHid::new(Client::new(ADDR), Config::new(regs::HID_DESC)).unwrap();
    block_on(dev.probe(&mut bus, &hal), || {}).unwrap();

    g.bench_function("on_input_report", |b| {
        let frame = [6u8, 0, 1, 2, 3, 4];
        b.iter(|| black_box(probe_on_input(&mut dev, black_box(&frame))));
    });

    g.bench_function("read_input_simi2c", |b| {
        let mut buf = [0u8; 64];
        b.iter(|| {
            bus.bus
                .target_mut::<I2cHidModel>(ADDR)
                .unwrap()
                .queue_input(&[1, 2, 3, 4]);
            black_box(block_on(dev.read_input(&mut bus, &hal, &mut buf), || {}).unwrap())
        });
    });

    g.bench_function("get_report_simi2c", |b| {
        bus.bus
            .target_mut::<I2cHidModel>(ADDR)
            .unwrap()
            .set_report_data(ReportType::Feature, 0x20, &[1, 2, 3, 4]);
        let mut buf = [0u8; 16];
        b.iter(|| {
            black_box(
                block_on(
                    dev.get_report(&mut bus, &hal, ReportType::Feature, 0x20, &mut buf),
                    || {},
                )
                .unwrap(),
            )
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
