//! Data-path cost with nothing behind the registers: the GICv3
//! acknowledge and EOI pair (one `ICC_IAR1_EL1` read, one `ICC_EOIR1_EL1`
//! write, the special-INTID check) against a system-register file in plain
//! memory; the GICv2 pair against `ArrayMmio`; enable and disable of an SPI
//! (one store each); the `ICC_SGI1R_EL1` encoding of an SGI to four PEs.

#![allow(missing_docs)]

use core::cell::Cell;
use core::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use pure_gic::regs::{IccCtlr, IccSre, Sgi1r, gicd};
use pure_gic::wire::affinity::{TargetLists, sgi1r};
use pure_gic::{Config, CpuIf, CpuInterface, Distributor, Firmware, v2};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, NopHal, Window};

/// `ICC_*` as plain memory: what a bench can measure the driver against.
#[derive(Default)]
pub struct RegFile {
    iar: Cell<u32>,
    last: Cell<u64>,
}

impl CpuIf for RegFile {
    fn sre(&self) -> IccSre {
        IccSre(1)
    }
    fn set_sre(&self, _: IccSre) {}
    fn ctlr(&self) -> IccCtlr {
        IccCtlr(4 << 8)
    }
    fn set_ctlr(&self, _: IccCtlr) {}
    fn pmr(&self) -> u8 {
        0xf0
    }
    fn set_pmr(&self, _: u8) {}
    fn set_bpr1(&self, _: u32) {}
    fn set_ap0r(&self, _: u32, _: u32) {}
    fn set_ap1r(&self, _: u32, _: u32) {}
    fn set_igrpen1(&self, _: bool) {}
    #[inline(always)]
    fn iar1(&self) -> u32 {
        self.iar.get()
    }
    #[inline(always)]
    fn set_eoir1(&self, intid: u32) {
        self.last.set(u64::from(intid));
    }
    #[inline(always)]
    fn set_dir(&self, intid: u32) {
        self.last.set(u64::from(intid));
    }
    fn rpr(&self) -> u8 {
        0xff
    }
    fn hppir1(&self) -> u32 {
        1023
    }
    #[inline(always)]
    fn set_sgi1r(&self, v: Sgi1r) {
        self.last.set(v.0);
    }
}

type Hal = NopHal<ArrayMmio<16>, HostDma<Vec<u8>>>;

#[inline(never)]
pub fn probe_ack_eoi(cpu: &CpuInterface<&RegFile>) -> Option<u32> {
    let i = cpu.ack()?;
    cpu.eoi(i);
    Some(i)
}

#[inline(never)]
pub fn probe_v2_ack_eoi(cpu: &v2::CpuInterface<Window<&ArrayMmio<1024>>>) -> Option<u32> {
    let a = cpu.ack()?;
    cpu.eoi(a);
    Some(a.intid)
}

fn bench(c: &mut Criterion) {
    let cfg = Config::for_iidr(0x0300_043b, &Firmware::default(), false);
    let split = Config {
        split_eoi: true,
        ..cfg
    };
    let rf = RegFile::default();
    rf.iar.set(27);
    let cpu = CpuInterface::new(&rf, &cfg);
    let cpu_split = CpuInterface::new(&rf, &split);
    c.bench_function("v3 ack+eoi (EOImode 0)", |b| {
        b.iter(|| black_box(probe_ack_eoi(black_box(&cpu))));
    });
    c.bench_function("v3 ack+eoi (EOImode 1)", |b| {
        b.iter(|| black_box(probe_ack_eoi(black_box(&cpu_split))));
    });
    rf.iar.set(1023);
    c.bench_function("v3 ack (spurious)", |b| b.iter(|| black_box(cpu.ack())));

    let d = ArrayMmio::<16384>::new();
    d.set_word(gicd::PIDR2.offset, 0x3b);
    d.set_word(gicd::TYPER.offset, 8);
    let dist = Distributor::new(&d, cfg).unwrap();
    c.bench_function("v3 SPI enable+disable", |b| {
        b.iter(|| {
            dist.enable(black_box(40)).unwrap();
            dist.disable(black_box(40)).unwrap();
        });
    });

    let affs = [0x0, 0x1, 0x2, 0x3];
    let hal = Hal::new();
    c.bench_function("v3 send SGI to 4 PEs", |b| {
        b.iter(|| cpu.send_sgi(&hal, black_box(&affs), 1).unwrap());
    });
    c.bench_function("sgi1r encode", |b| {
        b.iter(|| black_box(sgi1r(black_box(0x0102_0300), black_box(0xf), 1)));
    });
    c.bench_function("target lists of 8", |b| {
        let a = [0, 1, 2, 3, 0x100, 0x101, 0x102, 0x103];
        b.iter(|| TargetLists::new(black_box(&a)).count());
    });

    let m = ArrayMmio::<1024>::new();
    m.set_word(0x0c, 33);
    let cpu2 = v2::CpuInterface::new(
        Window::new(&m, 0),
        &Config::for_gicv2(&Firmware::default(), false, 0x2000),
    );
    c.bench_function("v2 ack+eoi", |b| {
        b.iter(|| black_box(probe_v2_ack_eoi(black_box(&cpu2))));
    });
}

criterion_group!(benches, bench);
criterion_main!(benches);
