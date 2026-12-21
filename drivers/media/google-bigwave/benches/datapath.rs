//! Image validation and publication with a plain MMIO array.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_bigwave::{
    Access, Binding, Config, Controller, Field, Job, Profile, Revision, Status, Stream, regs,
};
use hw::{ArrayMmio, BusAddr, NopHal, dma::HostDma, hal::block_on};
use video::{Rate, Size, Span, Tag};

const N: usize = 512;
fn bench(c: &mut Criterion) {
    let mut fields = [Field::Value(u32::MAX); N];
    for i in [0, 1, 7, 8] {
        fields[i] = Field::Skip;
    }
    fields[2] = Field::Value(Status::MODE.0);
    fields[9] = Field::address(Access::Read, 64);
    fields[10] = Field::address(Access::Write, 64);
    let profile = Profile::new(&fields).unwrap();
    let mut image = [0; N];
    image[2] = 2;
    let mut shadow = [0; N];
    let m = ArrayMmio::<N>::new();
    m.set_word(regs::BIGO_REG_CFG.offset, 32);
    let h = NopHal::new();
    let mut core =
        Controller::<_, _, 1, 2>::new(&m, Config::new(Revision::Wave, N as u16)).unwrap();
    let stream = Stream::new(Size::new(320, 240).unwrap(), Rate::new(30, 1).unwrap());
    let id = core.open(profile, &mut shadow, stream).unwrap();
    let input = core
        .map(
            id,
            HostDma::new(vec![0; 8192], BusAddr(0x2000)),
            Access::Read,
        )
        .unwrap();
    let output = core
        .map(
            id,
            HostDma::new(vec![0; 8192], BusAddr(0x4000)),
            Access::Write,
        )
        .unwrap();
    let bindings = [
        Binding {
            word: 9,
            buffer: input,
            span: Span::prefix(8192),
        },
        Binding {
            word: 10,
            buffer: output,
            span: Span::prefix(8192),
        },
    ];
    let job = Job {
        image: &image,
        bindings: &bindings,
        tag: Tag::default(),
    };
    block_on(core.start(&h), || panic!("idle array")).unwrap();
    c.bench_function("bigwave/relocate", |b| {
        b.iter(|| {
            let token = core.enqueue(id, black_box(job)).unwrap();
            core.cancel(token).unwrap();
        });
    });
    c.bench_function("bigwave/submit-retire", |b| {
        b.iter(|| {
            let token = core.enqueue(id, black_box(job)).unwrap();
            let next = core.next_job().unwrap().unwrap();
            core.launch(&h, next).unwrap();
            m.set_word(regs::BIGO_REG_STAT.offset, 0x52);
            black_box(core.poll(&h).unwrap().unwrap());
            black_box(core.session(id).unwrap().result().unwrap());
            core.release(token).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
