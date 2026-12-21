//! Control a PCM session and consume two audio periods.
use aoc_audio::{
    Buffer, Format, Link, Playback, PlaybackConfig, Sample, Service, Timeouts,
    wire::{Entrypoint, Mode},
};
use aoc_audio_model::{Model, ModelConfig, Ring};

fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut firmware = Model::new(ModelConfig::new(Service::Output));
    let mut link = Link::new(Service::Output, Timeouts::LINUX);
    let mut buf = [0; 64];
    let mut c = link.bind(&mut firmware, &mut buf).unwrap();
    let mut pb = Playback::new(PlaybackConfig::pcm(Entrypoint {
        channel: 1,
        mode: Mode::Playback,
        format: Format {
            channels: 2,
            sample: Sample::I16,
            rate_hz: 48_000,
        },
        watermark: Entrypoint::WATERMARK,
        buffer: Buffer {
            bytes: 512,
            period: 128,
        },
    }))
    .unwrap();
    let mut data = pb.data(512).unwrap();
    let mut ring = Ring::new(512);
    s.run(pb.prepare(&mut c, &s)).unwrap();
    s.run(pb.bind(&mut c, &s, 2, true)).unwrap();
    let pcm = [0x41; 256];
    assert_eq!(data.write(&mut ring, &pcm), Ok(256));
    s.run(pb.start(&mut c, &s)).unwrap();
    assert_eq!(ring.consume(256), pcm);
    let p = data.progress(&mut ring).unwrap();
    assert_eq!(p.periods, 2);
    s.run(pb.close(&mut c, &s)).unwrap();
    println!(
        "AoC playback consumed {} frames in {} periods",
        p.frames, p.periods
    );
}
