//! Exchange an interleaved period with a simulated recording session,
//! then play it on a second session using the same service channel.
use q6::{
    Direction,
    asm::{self, Boundary, Performance, Start},
    pcm,
};
use q6audio::{Config, Controller, Stream};
use q6audio_model::{Model, Port};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut packet = [0; 1024];
    let mut queue = [None; 8];
    let mut c = Controller::new(Config::LINUX, &mut packet, &mut queue).unwrap();
    let mut port = Port(&sim);
    let mut client = c.bind(&mut port);
    let firmware = sim.run(client.start(&sim)).unwrap();
    let format = pcm::Format {
        channels: pcm::Channels::standard(2, false).unwrap(),
        rate: 48_000,
        bits: 16,
        word: 16,
        big_endian: false,
        mode: pcm::Mode::Default,
    };
    let input = core::array::from_fn::<_, 256, _>(|i| i as u8);
    sim.with_device(|m, _| m.input.extend(input));
    let mut period = [0; 256];
    for (session, dir) in [(1, Direction::Capture), (2, Direction::Playback)] {
        let id = asm::Stream::new(session, 1).unwrap();
        let mut stream = Stream::<_, 4>::new(sim.alloc(4096, 4096), id, dir, period.len()).unwrap();
        let open = asm::Open::pcm(
            id,
            dir,
            Performance::LowLatency,
            asm::ASM_STREAM_POSTPROCOPO_ID_NONE,
            pcm::Version::V5,
            16,
        );
        sim.run(stream.pcm(&sim, &mut client, open, format))
            .unwrap();
        sim.run(stream.control().run(&sim, &mut client, Start::Immediate))
            .unwrap();
        let tag = match dir {
            Direction::Playback => stream.try_write(&sim, &mut client, &period, Boundary::PCM),
            Direction::Capture => stream.try_read(&sim, &mut client),
        }
        .unwrap()
        .unwrap();
        let event = client.receive(&sim).unwrap().unwrap();
        let done = stream
            .complete(&sim, client.channel(), event)
            .unwrap()
            .unwrap();
        assert_eq!((done.tag, done.status, done.bytes), (tag, 0, 256));
        if dir == Direction::Capture {
            assert_eq!(stream.copy(tag, 0, &mut period), Ok(256));
            stream.release(tag).unwrap();
        } else {
            sim.run(stream.control().drain(&sim, &mut client, false))
                .unwrap();
        }
        sim.run(stream.close(&sim, &mut client)).unwrap();
    }
    assert_eq!(input, period);
    sim.with_device(|m, _| assert_eq!(m.output, input));
    c.stop(&sim).unwrap();
    println!(
        "AVCS {}.{} recorded and played {} stereo frames in {} APR requests",
        firmware.build.major,
        firmware.build.minor,
        period.len() / 4,
        sim.with_device(|m, _| m.requests.len())
    );
}
