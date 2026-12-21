//! One serial bus with stereo PCM, two SPI amplifiers and I²C haptics.
//! All addresses, slots, limits and chip images are synthetic fixtures.
mod common;

use aoc_audio::{
    Playback, Service,
    serial::{Backend, Base, Clock, Port, Protocol, Slots},
};
use aoc_audio_model::Ring;
use cirrus_dsp::{Algorithm, Firmware};
use cirrus_dsp_model::Target;
use cs35l41::{Config, Controller, Output, Source, SpiPort, Stream, Tx, regs};
use cs35l41_model::{Amplifier, BOOST, CLIENT, LEVEL, STREAM, target};
use cs40l26::{Boot, I2cPort, Image};
use cs40l26_model::{Haptic, image};
use hw::time::ms;
use serial_audio::{Endpoint, Error, Link};
use spi_model::{SimSpi, TargetBus};

fn serial() -> Endpoint {
    let port = Port {
        protocol: Protocol::DspA(Slots {
            count: 8,
            width: 32,
        }),
        provider: true,
        invert_bit: false,
        invert_frame: false,
    };
    let pcm = Backend::pcm(common::FORMAT, &[0, 1]).unwrap();
    let monitors = Backend {
        rate_hz: pcm.rate_hz,
        width: 24,
        slots: &[2, 3, 4, 5],
    };
    port.endpoint(Some(pcm), Some(monitors)).unwrap()
}
fn channel(host: Endpoint, slot: u8) -> Stream {
    let reference = Clock {
        base: Base::Bit,
        input: 1,
        output: 1,
    }
    .codec(host.frame)
    .unwrap();
    let monitor = 2 + slot * 2;
    Stream {
        rx: [slot, 1 - slot],
        tx: [
            Some(Tx {
                slot: monitor,
                source: Source::Voltage,
            }),
            Some(Tx {
                slot: monitor + 1,
                source: Source::Current,
            }),
            None,
            None,
        ],
        protocol: cs35l41::Format::DspA,
        slots: host.frame.slots(),
        reference: cs35l41::Clock {
            hz: reference,
            ..STREAM.reference
        },
        ..STREAM
    }
}
fn haptic(host: Endpoint) -> cs40l26::asp::Stream {
    cs40l26::asp::Stream {
        format: cs40l26::asp::Format::DspA,
        slots: host.frame.slots(),
        ..cs40l26_model::STREAM
    }
}
#[test]
fn overlapping_or_incompatible_pins_are_rejected_before_start() {
    let host = serial();
    let mut cfg = Config::new(BOOST);
    let a = channel(host, 0);
    let b = channel(host, 1);
    let positions =
        |opts: &cs35l41::Options| [a.endpoint(opts).unwrap(), b.endpoint(opts).unwrap()];
    assert_eq!(
        Link::check(host, &positions(&cfg.options), false),
        Err(Error::Contention)
    );
    cfg.options.hiz = Some(3);
    let [left, right] = positions(&cfg.options);
    assert_eq!(
        Link::check(host, &[left, left], false),
        Err(Error::Contention)
    );
    Link::check(host, &[left, right], false).unwrap();
    let h = haptic(host);
    let feedback = cs40l26::asp::Feedback {
        tx: [3, 6],
        idle: serial_audio::Idle::Release,
    };
    assert_eq!(
        Link::check(
            host,
            &[left, right, h.endpoint(Some(feedback)).unwrap()],
            false
        ),
        Err(Error::Contention)
    );
    let isolated = h.endpoint(None).unwrap();
    let shifted = cs40l26::asp::Stream {
        invert_bclk: true,
        ..h
    }
    .endpoint(None)
    .unwrap();
    assert_eq!(
        Link::check(host, &[left, right, shifted], false),
        Err(Error::Timing)
    );
    Link::check(host, &[left, right, isolated], false).unwrap();
}

#[test]
fn stereo_routes_and_serial_feedback() {
    let (s, mut link, mut q, mut work) = common::world(Service::Output);
    let mut client = link.bind(&mut q, &mut work).unwrap();
    let mut playback = Playback::new(common::PCM).unwrap();
    let mut ring = Ring::new(16);
    let mut data = playback.data(16).unwrap();
    let host = serial();
    let mut cfg = Config::new(BOOST);
    cfg.options.hiz = Some(3);
    let routes = [channel(host, 0), channel(host, 1)];
    let haptics = haptic(host);
    let [a, b] = routes.map(|v| v.endpoint(&cfg.options).unwrap());
    let pins = Link::check(host, &[a, b, haptics.endpoint(None).unwrap()], false).unwrap();
    assert_eq!((pins.playback, pins.capture), (3, 0x3c));

    let mut spi = SimSpi::new(TargetBus::default().with(0, target()).with(1, target()));
    let mut amps = [Controller::new(cfg).unwrap(), Controller::new(cfg).unwrap()];
    let mut clients = [CLIENT; 2];
    clients[1].cs = 1;
    let mut i2c = cs40l26_model::bus();
    let mut input = [0; 68];
    let bytes = image::firmware(image::ROOT);
    let fw = Image {
        boot: Boot::Patch,
        firmware: Firmware::parse(&bytes).unwrap(),
        tuning: &[],
    };
    let mut table = [Algorithm::EMPTY; 16];
    let mut actuator = cs40l26::Controller::new(cs40l26_model::config()).unwrap();
    let mut transfer = I2cPort::new(&mut i2c, cs40l26_model::CLIENT, &mut input).unwrap();

    s.run_within(ms(1000), async {
        for i in 0..2 {
            let mut io = SpiPort::new(&mut spi, clients[i], 128).unwrap();
            amps[i].start(&mut io, &s).await.unwrap();
            amps[i].configure(&mut io, &s, routes[i]).await.unwrap();
        }
        actuator.start(&mut transfer, &s).await.unwrap();
        actuator
            .boot(&mut transfer, &s, fw, &mut table, &mut [0; 512])
            .await
            .unwrap();
        playback.prepare(&mut client, &s).await.unwrap();
        playback.bind(&mut client, &s, 1, true).await.unwrap();
        assert_eq!(data.write(&mut ring, &[0; 8]), Ok(8));
        playback.start(&mut client, &s).await.unwrap();
        for i in 0..2 {
            let mut io = SpiPort::new(&mut spi, clients[i], 128).unwrap();
            amps[i].wait_lock(&mut io, &s).await.unwrap();
            amps[i]
                .play(&mut io, &s, Output::Direct, LEVEL)
                .await
                .unwrap();
        }
        actuator
            .start_stream(&mut transfer, &s, haptics, |_| {})
            .await
            .unwrap();
        assert_eq!(ring.consume(8), [0; 8]);
        assert_eq!(data.progress(&mut ring).unwrap().periods, 1);

        // Use a transparent PCM route for this synthetic firmware. Both
        // amplifiers receive the same slots with opposite RX1 assignments.
        let samples = [-12_345i16, 2345];
        let pcm = samples.map(i16::to_le_bytes);
        assert_eq!(data.write(&mut ring, pcm.as_flattened()), Ok(4));
        let bytes = ring.consume(4);
        let mut forward = [0; 32];
        for (slot, raw) in bytes.as_chunks::<2>().0.iter().enumerate() {
            host.frame
                .write(
                    &mut forward,
                    slot as u8,
                    16,
                    i32::from(i16::from_le_bytes(*raw)),
                )
                .unwrap();
        }
        let mut feedback = [0; 32];
        for i in 0..2 {
            let chip = &spi
                .bus
                .target::<Target<Amplifier>>(clients[i].cs)
                .unwrap()
                .device;
            assert_eq!(chip.reg(regs::SP_HIZ_CTRL) & 3, 3);
            assert_eq!(chip.reg(regs::SP_ENABLES) & 0x0003_000f, 0x0003_0003);
            let rx1 = (chip.reg(regs::SP_FRAME_RX_SLOT) & 63) as u8;
            assert_eq!(
                host.frame.read(&forward, rx1, 24).unwrap(),
                i32::from(samples[i]) * 256
            );
            let tx = chip.reg(regs::SP_FRAME_TX_SLOT).to_le_bytes();
            for (j, &slot) in tx[..2].iter().enumerate() {
                host.frame
                    .write(&mut feedback, slot, 24, [[100, 101], [110, 111]][i][j])
                    .unwrap();
            }
        }
        for (i, expected) in [100, 101, 110, 111].into_iter().enumerate() {
            assert_eq!(
                host.frame.read(&feedback, 2 + i as u8, 24).unwrap(),
                expected
            );
        }
        actuator.stop_stream(&mut transfer, &s).await.unwrap();
        for i in 0..2 {
            let mut io = SpiPort::new(&mut spi, clients[i], 128).unwrap();
            amps[i].mute(&mut io, &s, true).await.unwrap();
            amps[i].stop(&mut io, &s).await.unwrap();
            amps[i].shutdown(&mut io, &s).await.unwrap();
        }
        playback.close(&mut client, &s).await.unwrap();
        actuator.shutdown(&mut transfer, &s).await.unwrap();
    })
    .expect("serial audio control stalled");

    let chip = &i2c
        .bus
        .target::<Target<Haptic>>(cs40l26_model::CLIENT.addr)
        .unwrap()
        .device;
    assert_eq!(chip.mem.get(cs40l26::regs::ASP_FRAME_CONTROL5) & 0x3f3f, 1);
    assert_eq!(chip.mem.get(cs40l26::regs::ASP_ENABLES1) & 0x0003_0003, 0);
    assert_eq!(q.sinks, [0; 5]);
}
