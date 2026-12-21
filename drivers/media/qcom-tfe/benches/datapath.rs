//! RDI enqueue, completion and release with an in-memory aperture.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, BusAddr, NopHal, dma::HostDma, hal::block_on};
use qcom_tfe::{Config, Controller, Format, Paths, Port, Stream, regs};
fn bench(c: &mut Criterion) {
    let h = NopHal::new();
    let m = ArrayMmio::<4096>::new();
    m.set_word(regs::TOP_IRQ_STATUS.offset, 1);
    let cfg = Config::new(2)
        .output(Stream::new(Port::Rdi0, Format::Bytes, 8, 2, 8))
        .unwrap();
    let dma = HostDma::new([0u8; 128], BusAddr(0x10000));
    let mut tfe = Controller::new(&m, dma, cfg).unwrap();
    block_on(tfe.start(&h), || panic!("unexpected sleep")).unwrap();
    m.set_word(regs::TOP_IRQ_STATUS.offset, 2);
    m.set_word(regs::BUS_IRQ_STATUS.offset, 1 << 13);
    c.bench_function("tfe_rdi_frame", |b| {
        b.iter(|| {
            let f = tfe.submit(&h, black_box(Paths::RDI0)).unwrap();
            m.set_word(
                Port::Rdi0.reg(regs::WM_ADDR_STATUS_0).offset,
                0x10000 + 64 * u32::from(f.tag()),
            );
            black_box(tfe.poll(&h).unwrap());
            tfe.release(f).unwrap();
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
