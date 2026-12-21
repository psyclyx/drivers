//! Match the running macro configuration to the actual AFE DMA bytes.
use super::{Feed, all_sources, digital_profile};
use crate::common::{self, Memory, sim};
use bolero::{
    Bank, Capture, Channel, Controller, Corner, Decimator, Dma, Echo, Family, Headphone, Input,
    Mode, Output, Playback, Sidetone, Source,
};
use bolero_model::{Model, ModelConfig, windows};
use hw::time::ms;
use lpass_clock::{Manager, Mask};
use q6::{
    Id, Layout, Parameter,
    afe::{self, CodecDma, Data, Media},
};
use q6audio::{Clocks, DeviceState, Error, Fault, FrontEnd, Invalid};
use q6audio_model::{Fault as Inject, Port};
use sim::{DMA_BASE, Sim};

fn media(d: Dma) -> Media {
    Media {
        rate: d.rate(),
        bits: u16::from(d.width()),
        channels: u16::from(d.channels()),
        data: Data::Pcm,
    }
}
fn mic(bank: Bank, index: u8, dmic: u8) -> Capture {
    Capture {
        path: Decimator { bank, index },
        rate: 16_000,
        gain: 6,
        mode: Mode::HighPerformance,
        input: Input::Dmic(dmic),
        hold: false,
        bcs: None,
        corner: Corner::Hz75,
    }
}
fn playback(output: Output, input: u8) -> Playback {
    Playback {
        output,
        rate: 48_000,
        width: 24,
        gain: -18,
        mix: None,
        sidetone: Sidetone::Off,
        main: [Source::Receive(input), Source::Zero, Source::Zero],
    }
}
#[test]
fn active_codec_groups_and_simultaneous_front_ends() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut manager = Manager::<1>::new();
    let mut clocks = Clocks::new(&all_sources()).unwrap();
    let bs = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut codec = Controller::new(windows(bs.mmio()), digital_profile()).unwrap();
    let mics = [
        mic(Bank::Tx, 0, 0),
        mic(Bank::Tx, 2, 2),
        mic(Bank::Va, 0, 4),
    ];
    let active = {
        let mut feed = Feed::with_provider(&bs, clocks.bind(&mut client), Mask::NONE);
        let mut slot = manager.port(&mut feed, 0).unwrap();
        bs.run(codec.start(&mut slot, &bs)).unwrap();
        bs.run(codec.receive_link(&mut slot, &bs, Some(Family::Integer)))
            .unwrap();
        for source in mics {
            bs.run(codec.record(&mut slot, &bs, source)).unwrap();
        }
        let hp = Headphone {
            ear: false,
            high_fidelity: true,
            compander: true,
            hd2: true,
            idle: true,
        };
        codec.play(&bs, playback(Output::Left(hp), 0)).unwrap();
        codec.play(&bs, playback(Output::Right(hp), 1)).unwrap();
        codec.echo(Echo::Tx2, Some(Channel::Left)).unwrap();
        feed.active()
    };
    let groups = [
        (
            CodecDma::Receive(0),
            codec.receive_dma(0, 48_000, 24).unwrap(),
        ),
        (
            CodecDma::Transmit(0),
            codec.capture_dma(Bank::Tx, 5, 24).unwrap(),
        ),
        (CodecDma::Va(0), codec.capture_dma(Bank::Va, 1, 16).unwrap()),
        (CodecDma::Transmit(1), codec.echo_dma(16_000, 16).unwrap()),
    ];
    let mut front = groups.map(|(g, _)| FrontEnd::new(g.port().unwrap()));
    let votes = client.channel().owned();
    for (fe, (_, d)) in front.iter_mut().zip(groups) {
        s.run(fe.codec_dma(&s, &mut client, media(d), d.mask(), 1))
            .unwrap();
        s.run(fe.start(&s, &mut client)).unwrap();
        let id = fe.port().id();
        s.with_device(|m, _| {
            let params = &m.configured[&id];
            assert_eq!(&params[..4], &1u32.to_le_bytes());
            assert_eq!(&params[4..8], &d.rate().to_le_bytes());
            assert_eq!(
                &params[8..16],
                &[d.width(), 0, 0, 0, d.channels(), 0, d.mask(), 0]
            );
            assert!(m.running.contains(&id));
            let align = Id::new(
                afe::AFE_MODULE_AUDIO_DEV_INTERFACE,
                afe::AFE_PARAM_ID_CODEC_DMA_DATA_ALIGN,
            );
            assert_eq!(
                m.parameter(apr::service::AFE, id, align),
                Some(&1u32.to_le_bytes()[..])
            );
            let controls = &m.requests[m.requests.len() - 3..];
            let parameter = |i: usize| {
                Parameter::parse(Layout::Instances, &controls[i].payload[20..])
                    .unwrap()
                    .0
                    .id
            };
            assert_eq!(parameter(0), align);
            assert_eq!(parameter(1).parameter, afe::AFE_PARAM_ID_CODEC_DMA_CONFIG);
            assert_eq!(controls[2].header.opcode, afe::AFE_PORT_CMD_DEVICE_START);
        });
    }
    assert_eq!(client.channel().owned(), votes + 4);
    for _ in 0..16 {
        let Some(deadline) = codec.progress().deadline else {
            break;
        };
        bs.advance_to(deadline);
        codec.advance(&bs).unwrap();
    }
    assert!(codec.progress().settled());
    for ch in [Channel::Left, Channel::Right] {
        codec.mute(ch, false).unwrap();
        bs.with_device(|m, _| assert!(!m.playback(ch, false).mute));
        codec.mute(ch, true).unwrap();
    }
    for source in mics {
        bs.with_device(|m, _| assert!(!m.capture(source.path).mute));
    }
    for fe in front.iter_mut().rev() {
        s.run(fe.stop(&s, &mut client)).unwrap();
    }
    assert_eq!(client.channel().owned(), votes);
    codec.echo(Echo::Tx2, None).unwrap();
    for ch in [Channel::Left, Channel::Right] {
        codec.stop_playing(&bs, ch).unwrap();
    }
    let mut feed = Feed::with_provider(&bs, clocks.bind(&mut client), active);
    let mut slot = manager.port(&mut feed, 0).unwrap();
    for source in mics {
        bs.run(codec.stop_recording(&mut slot, &bs, source.path))
            .unwrap();
    }
    bs.run(codec.receive_link(&mut slot, &bs, None)).unwrap();
    bs.run(codec.stop(&mut slot, &bs)).unwrap();
    assert_eq!(feed.active(), Mask::NONE);
    bs.with_device(|m, _| assert_eq!((m.glitches, m.unpowered), (0, 0)));
    s.with_device(|m, _| {
        assert!(m.running.is_empty() && m.clocks.is_empty() && m.votes.is_empty());
    });
    c.stop(&s).unwrap();
}
const PCM: Media = Media {
    rate: 48_000,
    bits: 16,
    channels: 2,
    data: Data::Pcm,
};
#[test]
fn codec_preflight_and_alignment_rejection() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut fe = FrontEnd::new(CodecDma::Transmit(1).port().unwrap());
    let accesses = s.with_device(|m, _| m.accesses);
    for (fmt, mask) in [
        (PCM, 1),
        (
            Media {
                rate: 44_100,
                ..PCM
            },
            3,
        ),
    ] {
        assert!(matches!(
            s.run(fe.codec_dma(&s, &mut client, fmt, mask, 1)),
            Err(Error::Invalid(Invalid::Request(_)))
        ));
    }
    let mut other = FrontEnd::new(afe::Port::new(0x1000).unwrap());
    assert_eq!(
        s.run(other.codec_dma(&s, &mut client, PCM, 3, 1)),
        Err(Error::Invalid(Invalid::Endpoint))
    );
    s.with_device(|m, _| {
        assert_eq!(m.accesses, accesses);
        m.inject(Inject::Reject(8));
    });
    assert_eq!(
        s.run(fe.codec_dma(&s, &mut client, PCM, 3, 1)),
        Err(Error::Device(Fault::Status(8)))
    );
    assert_eq!(fe.state(), DeviceState::Idle);
    assert!(s.with_device(|m, _| m.configured.is_empty()));
    let before = s.with_device(|m, _| m.requests.len());
    s.run(fe.codec_dma(&s, &mut client, PCM, 3, 0)).unwrap();
    assert_eq!(before + 1, s.with_device(|m, _| m.requests.len()));
    s.run(fe.start(&s, &mut client)).unwrap();
    assert_eq!(
        s.run(fe.codec_dma(&s, &mut client, PCM, 3, 1)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.run(fe.stop(&s, &mut client)).unwrap();
    c.stop(&s).unwrap();
}
fn run(vanish: Option<usize>) -> (q6audio::Result<()>, usize) {
    let s = sim();
    if let Some(n) = vanish {
        s.with_device(|m, _| m.vanish_at(n));
    }
    let mut mem = Memory::default();
    let mut c = mem.attach(common::config());
    let mut fe = FrontEnd::new(CodecDma::Receive(1).port().unwrap());
    let result = s
        .run_within(ms(100), async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port);
            client.start(&s).await?;
            fe.codec_dma(&s, &mut client, PCM, 3, 1).await?;
            fe.start(&s, &mut client).await?;
            fe.stop(&s, &mut client).await?;
            c.stop(&s)
        })
        .expect("unbounded AFE transaction");
    if result.is_err() {
        c.after_reset(&s).unwrap();
        fe.after_reset(&s, &c).unwrap();
    }
    (result, s.with_device(|m, _| m.accesses))
}
#[test]
fn removal_across_alignment_configuration_and_stop() {
    let (result, n) = run(None);
    result.unwrap();
    println!("AFE codec DMA {n} accesses");
    assert!(n >= 12);
    for k in 1..=n {
        assert_eq!(run(Some(k)), (Err(Error::Gone), k));
    }
}
