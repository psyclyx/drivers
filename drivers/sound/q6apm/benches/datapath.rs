//! One steady-state playback period and its validated handback.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use q6apm::{Direction, Graph, Mark, Stream};
use q6apm_model::Port;
#[path = "../tests/common/mod.rs"]
mod common;
use common::{Memory, PLAYBACK, WRITE, sim};
fn bench(c: &mut Criterion) {
    let s = sim();
    let mut mem = Memory::default();
    let mut controller = mem.start(&s);
    let mut port = Port(&s);
    let mut client = controller.bind(&mut port);
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let mut pcm =
        Stream::<_, 8>::new(s.alloc(4096, 4096), WRITE, Direction::Playback, 512, 4).unwrap();
    s.run(async {
        graph.open(&s, &mut client).await?;
        pcm.open(&s, &mut client).await?;
        graph.prepare(&s, &mut client).await?;
        graph.start(&s, &mut client).await
    })
    .unwrap();
    let period = [0x37; 512];
    c.bench_function("q6apm/write_complete_512", |b| {
        b.iter(|| {
            let tag = pcm
                .try_write(&s, &mut client, &graph, black_box(&period), Mark::default())
                .unwrap()
                .unwrap();
            let reply = client.receive(&s).unwrap().unwrap();
            let done = pcm.complete(&s, client.channel(), reply).unwrap().unwrap();
            assert_eq!(tag, done.tag);
            s.with_device(|m, _| {
                m.peer.requests.clear();
                m.output.clear();
                m.marks.clear();
            });
            s.clear_trace();
            black_box(done)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
