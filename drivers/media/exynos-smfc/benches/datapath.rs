//! JPEG frame validation, compression programming and IRQ capture.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_smfc::{Config, Controller, Encode, Format, Image, Stream, Variant, regs};
use hw::{ArrayMmio, BusAddr, NopHal, dma::HostDma};

fn datapath(c: &mut Criterion) {
    let image = Image::packed(Format::Nv12, 1920, 1080, 0).unwrap();
    c.bench_function("smfc_nv12_crop", |b| {
        b.iter(|| black_box(&image).addresses(image.full(), 4 << 20));
    });
    let regs = ArrayMmio::<256>::new();
    let input = HostDma::new([0u8; 512], BusAddr(0x1000));
    let output = HostDma::new([0u8; 8192], BusAddr(0x2000));
    let mut engine =
        Controller::new(&regs, input, output, Config::new(Variant::Exynos8890)).unwrap();
    let h = NopHal::new();
    let image = Image::packed(Format::Yuyv, 16, 16, 0).unwrap();
    let request = Encode::new(image, Stream::new(0, 8192));
    engine.start(&h).unwrap();
    c.bench_function("smfc_submit", |b| {
        b.iter(|| {
            let job = engine.submit_encode(&h, black_box(request)).unwrap();
            regs.set_word(regs::MAIN_INT_STATUS.offset, regs::DONE);
            regs.set_word(regs::MAIN_STREAM_SIZE.offset, 1024);
            black_box(engine.poll(&h).unwrap());
            engine.release(job).unwrap();
        });
    });
    let irq = engine.irq_handle();
    c.bench_function("smfc_irq", |b| {
        b.iter(|| {
            regs.set_word(
                regs::MAIN_CNTL.offset,
                regs::INTERRUPT | regs::RELEASE | regs::COMPRESS,
            );
            black_box(&irq).take_irq()
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
