//! Prepare, publish and retire a short list.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, BusAddr, NopHal, dma::HostDma, hal::block_on, time::us};
use qcom_cdm::{Arbitration, Config, Controller, Fifo, regs};
fn bench(c: &mut Criterion) {
    let m = ArrayMmio::<256>::new();
    let h = NopHal::new();
    let mut cfg = Config::new(Arbitration::RoundRobin, 64);
    cfg.depths = [8; 4];
    cfg.timeouts.pause = us(0);
    m.set_word(regs::HW_VERSION.offset, regs::V21);
    for f in Fifo::ALL {
        m.set_word(f.reg(regs::IRQ_STATUS).offset, 1);
    }
    let mut engine = Controller::new(&m, HostDma::new([0u8; 2048], BusAddr(0x10000)), cfg).unwrap();
    block_on(engine.start(&h), || panic!("unexpected sleep")).unwrap();
    m.set_word(regs::IRQ_CONTEXT_STATUS.offset, 1);
    m.set_word(regs::IRQ_STATUS.offset, 2);
    let words = [0x0800_1000, 0x0300_0002, 0x40, 1, 2];
    c.bench_function("cdm_publish_retire", |b| {
        b.iter(|| {
            let t = engine.submit(&h, Fifo::F0, black_box(&words)).unwrap();
            m.set_word(regs::USR_DATA.offset, u32::from(t.tag()));
            black_box(engine.poll(&h).unwrap());
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
