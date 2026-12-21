//! One steady-state ASM playback transfer and validated handback.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use q6::{Direction, asm::Boundary};
use q6audio::Stream;
use q6audio_model::Port;
#[path = "../tests/common/mod.rs"]
mod common;
use common::{Memory, fmt, id, open, sim};
fn bench(c: &mut Criterion) {
    let s = sim();
    let mut mem = Memory::default();
    let mut controller = mem.start(&s);
    let mut port = Port(&s);
    let mut client = controller.bind(&mut port);
    let mut stream =
        Stream::<_, 8>::new(s.alloc(4096, 4096), id(), Direction::Playback, 512).unwrap();
    s.run(stream.pcm(&s, &mut client, open(Direction::Playback), fmt()))
        .unwrap();
    let period = [0x37; 512];
    c.bench_function("asm_write_complete_512", |b| {
        b.iter(|| {
            let tag = stream
                .try_write(&s, &mut client, black_box(&period), Boundary::PCM)
                .unwrap()
                .unwrap();
            let reply = client.receive(&s).unwrap().unwrap();
            let result = stream
                .complete(&s, client.channel(), reply)
                .unwrap()
                .unwrap();
            assert_eq!(tag, result.tag);
            s.with_device(|m, _| {
                m.requests.clear();
                m.output.clear();
            });
            s.clear_trace();
            black_box(result)
        });
    });
    s.run(stream.close(&s, &mut client)).unwrap();
}
criterion_group!(benches, bench);
criterion_main!(benches);
