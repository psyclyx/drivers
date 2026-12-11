//! Data-path cost with nothing behind the registers: EOI, IPI send and
//! timer arm in xAPIC mode against `ArrayMmio` and in x2APIC mode against
//! an MSR file in plain memory; the I/O APIC EOI and mask/unmask; the
//! ICR, redirection-entry and MSI encodings.

#![allow(missing_docs)]

use core::cell::Cell;
use core::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use pure_apic::regs::APIC_LVR;
use pure_apic::wire::msi::{MsiDest, compose_msi};
use pure_apic::{
    Config, Dest, IoApic, Ipi, LocalApic, Msr, Polarity, Route, Timer, Transport, Trigger, X2Apic,
    XApic,
};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, NopHal};

/// MSRs as plain memory: what a bench can measure the driver against.
#[derive(Default)]
pub struct MsrFile {
    last: Cell<u64>,
    tsc: Cell<u64>,
}

impl Msr for MsrFile {
    #[inline(always)]
    fn rdmsr(&self, msr: u32) -> u64 {
        if msr == 0x803 { 0x0005_0014 } else { 0 }
    }
    #[inline(always)]
    fn wrmsr(&self, _msr: u32, v: u64) {
        self.last.set(v);
    }
    #[inline(always)]
    fn wrmsr_fence(&self) {}
    #[inline(always)]
    fn rdtsc(&self) -> u64 {
        let t = self.tsc.get() + 1;
        self.tsc.set(t);
        t
    }
}

type Page = ArrayMmio<1024>;
type Hal = NopHal<&'static Page, HostDma<Vec<u8>>>;

#[inline(never)]
pub fn probe_eoi(apic: &LocalApic<XApic<&Page>>) {
    apic.eoi();
}

#[inline(never)]
pub fn probe_ipi(apic: &LocalApic<XApic<&Page>>, hal: &Hal, id: u32) -> bool {
    apic.try_send(hal, Ipi::to(Dest::Physical(id), 0xfd))
        .is_ok()
}

#[inline(never)]
pub fn probe_self_ipi(apic: &LocalApic<XApic<&Page>>, hal: &Hal, v: u8) -> bool {
    apic.try_send(hal, Ipi::to(Dest::SelfOnly, v)).is_ok()
}

#[inline(never)]
pub fn probe_rte(v: u8, dest: u32) -> Option<u64> {
    Route::fixed(v, dest, Trigger::Level, Polarity::Low)
        .encode(false)
        .map(|r| r.0)
}

#[inline(never)]
pub fn probe_x2_ipi(apic: &LocalApic<X2Apic<&MsrFile>>, hal: &Hal, id: u32) -> bool {
    apic.try_send(hal, Ipi::to(Dest::Physical(id), 0xfd))
        .is_ok()
}

fn bench(c: &mut Criterion) {
    let page: &'static Page = Box::leak(Box::new(ArrayMmio::new()));
    page.set_word(APIC_LVR.offset, 0x0005_0014);
    let hal = Hal::new();
    let cfg = Config::LINUX;
    let apic = LocalApic::new(XApic(page), cfg).unwrap();
    c.bench_function("xapic eoi", |b| b.iter(|| probe_eoi(black_box(&apic))));
    c.bench_function("xapic eoi_level (TMR read + EOI)", |b| {
        b.iter(|| black_box(apic.eoi_level(black_box(0x41))));
    });
    c.bench_function("xapic ipi physical (busy check, ICR2, ICR)", |b| {
        b.iter(|| black_box(probe_ipi(black_box(&apic), &hal, black_box(1))));
    });
    c.bench_function("xapic ipi self (shorthand)", |b| {
        b.iter(|| black_box(probe_self_ipi(black_box(&apic), &hal, black_box(0xfb))));
    });
    let timer = Timer::new(apic.regs(), pure_apic::NoMsr, &cfg, true);
    c.bench_function("xapic timer arm (TMICT)", |b| {
        b.iter(|| timer.set_next_event(black_box(62_500)));
    });

    let msrs = MsrFile::default();
    let x2 = LocalApic::new(X2Apic(&msrs), cfg).unwrap();
    c.bench_function("x2apic eoi", |b| b.iter(|| black_box(&x2).eoi()));
    c.bench_function("x2apic ipi physical (fence, one wrmsr)", |b| {
        b.iter(|| black_box(probe_x2_ipi(black_box(&x2), &hal, black_box(3))));
    });
    c.bench_function("x2apic ipi self (SELF_IPI)", |b| {
        b.iter(|| x2.try_send(&hal, Ipi::to(Dest::SelfOnly, black_box(0xfb))));
    });
    let dl = Timer::new(
        x2.regs(),
        &msrs,
        &Config {
            tsc_deadline: true,
            ..cfg
        },
        true,
    );
    c.bench_function("tsc-deadline arm (rdtsc, wrmsr)", |b| {
        b.iter(|| dl.set_next_deadline(black_box(250_000)));
    });
    let _ = x2.regs().is_x2apic();

    let win: &'static ArrayMmio<64> = Box::leak(Box::new(ArrayMmio::new()));
    win.set_word(0x10, 0x0017_0020);
    let mut io = IoApic::new(win, 0, false).unwrap();
    c.bench_function("ioapic eoi (register)", |b| {
        b.iter(|| io.eoi(black_box(16), black_box(0x41)).unwrap());
    });
    c.bench_function("ioapic mask+unmask", |b| {
        b.iter(|| {
            io.mask(black_box(16)).unwrap();
            io.unmask(black_box(16)).unwrap();
        });
    });

    c.bench_function("icr encode (x2apic)", |b| {
        b.iter(|| black_box(Ipi::to(Dest::Physical(black_box(7)), black_box(0x40)).x2apic()));
    });
    c.bench_function("rte encode", |b| {
        b.iter(|| black_box(probe_rte(black_box(0x41), black_box(3))));
    });
    c.bench_function("msi compose", |b| {
        b.iter(|| {
            black_box(compose_msi(
                MsiDest::physical(black_box(3)),
                black_box(0x41),
                false,
            ))
        });
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
