//! Buffer planning and message exchange without firmware latency.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_iris::{Codec, Decoder, Encoder, Pixel, Rate, Sequence, Setup, Size};
use vidc_hfi::gen2::{Buffer, Kind, Message, Payload, Port, Request, Writer, id::command};

fn datapath(c: &mut Criterion) {
    let size = Size {
        width: 3840,
        height: 2160,
    };
    c.bench_function("iris/decoder work memory", |b| {
        let setup = Setup::Decode(Decoder::new(Codec::Av1, size));
        b.iter(|| black_box(setup).plan(2).unwrap());
    });
    c.bench_function("iris/encoder work memory", |b| {
        let rate = Rate::new(60, 1).unwrap();
        let encoder = Encoder::new(Codec::Hevc, size, Pixel::Tp10Ubwc, rate, 40_000_000);
        let setup = Setup::Encode(encoder);
        b.iter(|| black_box(setup).plan(2).unwrap());
    });
    c.bench_function("iris/buffer message", |b| {
        let mut words = [0; 64];
        b.iter(|| {
            let mut w = Writer::new(&mut words, 1, 2, 3).unwrap();
            let buffer = Buffer::new(Kind::Raw, 4, 0x1000, 0x2000);
            let request = Request::command(command::BUFFER, 1, Port::Raw, Payload::Buffer(buffer));
            w.push(black_box(request)).unwrap();
            let message = Message::parse(w.words()).unwrap();
            let mut sequence = Sequence::default();
            for packet in message.packets() {
                black_box(sequence.apply(&packet).unwrap());
                black_box(packet.buffer().unwrap());
            }
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
