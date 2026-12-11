//! The per-frame register cost against an MMIO BAR that is a plain array
//! (`ArrayMmio` + `NopHal`): a page flip (`bochs_hw_setbase`, three DISPI
//! stores after the pan arithmetic and the VRAM bound check), a full mode
//! set (ten stores), the blank sequence (two stores and a load). Drawing
//! the frame itself is `fb`'s bench (`cargo bench -p pure-fb`).

#![allow(missing_docs)]

use bochs::{Config, Controller, MmioTransport, PciId};
use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, NopHal, PciKey};

type Bar = ArrayMmio<1024>;
type Hal = NopHal<Bar, HostDma<[u8; 0]>>;

fn device(bar: &Bar) -> Controller<MmioTransport<&Bar>> {
    // ID 0xB0C5, 16 MiB of VRAM, 8 bytes of QEMU extensions.
    bar.set_word(0x500, 0xb0c5);
    bar.set_word(0x514, 256);
    bar.set_word(0x600, 8);
    let key = PciKey::new(PciId::new(0x1234, 0x1111))
        .with_subsystem(PciId::new(0x1af4, 0x1100))
        .with_revision(2);
    let cfg = Config::for_pci(key, 16 << 20, 0x1000).unwrap();
    let mut c = Controller::new(MmioTransport::new(bar), cfg).unwrap();
    c.identify(&Hal::new()).unwrap();
    c.set_mode(1024, 768).unwrap();
    c
}

/// What a reader inspects with `cargo asm`: one page flip.
#[inline(never)]
pub fn probe_flip(c: &mut Controller<MmioTransport<&Bar>>, page: u32) -> bool {
    c.flip(page).is_ok()
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("bochs");
    g.throughput(Throughput::Elements(1));
    g.bench_function("flip", |b| {
        let bar = Bar::new();
        let mut dev = device(&bar);
        let mut page = 0;
        b.iter(|| {
            page ^= 1;
            black_box(probe_flip(&mut dev, black_box(page)))
        });
    });
    g.bench_function("set_mode", |b| {
        let bar = Bar::new();
        let mut dev = device(&bar);
        b.iter(|| black_box(dev.set_mode(black_box(1024), black_box(768)).is_ok()));
    });
    g.bench_function("blank", |b| {
        let bar = Bar::new();
        let dev = device(&bar);
        b.iter(|| dev.blank(black_box(false)));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
