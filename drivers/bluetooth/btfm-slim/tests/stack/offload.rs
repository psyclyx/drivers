//! Paired LDAC A2DP with an independent link feedback channel.
//! The two firmware models have separate memories. Both clients
//! use the satellite's clock, deadlines and diagnostics.
use super::{Afe, Controller, Data, Direction, Interface, Kind, Media, RX, Sim, Stack, pgd, port};
use btfm_slim::Params;
use q6::{
    Id, Service,
    afe::offload::{self as bt, Program},
    pcm::Channels,
};
use q6audio::bluetooth::Bluetooth;
use q6audio_model::{Model, Port};
use sim::DMA_BASE;

pub(super) async fn paired(s: &Sim<Stack>, radio: &Controller) -> Result<(), Kind> {
    let dsp = Sim::new(Model::default(), DMA_BASE);
    let cfg = q6audio::Config::LINUX;
    let mut packet = [0; 512];
    let mut queue = [None; 4];
    let mut audio = q6audio::Controller::new(cfg, &mut packet, &mut queue).unwrap();
    let mut link = Port(&dsp);
    let mut client = audio.bind(&mut link);
    client.start(s).await.map_err(|e| e.kind())?;
    let feedback = bt::Feedback {
        enabled: true,
        instance: 0x8000_001a,
    };
    let timing = |params: Params, dir| {
        let slots = radio.config().channels.for_dai(params.dai);
        Afe::linux(
            port(2, dir).unwrap(),
            cfg.layout,
            Media {
                rate: params.rate,
                bits: 16,
                channels: 1,
                data: Data::Pcm,
            },
            Interface::Slimbus(1, slots),
        )
    };
    let pcm = Media {
        rate: 88200,
        bits: 24,
        channels: 2,
        data: Data::Pcm,
    };
    let enc = bt::Encoder::Ldac(
        bt::Custom {
            rate: pcm.rate,
            channels: Channels::standard(2, false).unwrap(),
            size: 8,
        },
        bt::Ldac {
            bitrate: 909_000,
            mode: 1,
            mtu: 679,
            abr: Some(bt::Abr {
                levels: &[(1, 303_000), (3, 606_000), (5, 909_000)],
                feedback,
            }),
        },
    );
    let program = Program::encoder(timing(RX, Direction::Playback), pcm, &enc, false).unwrap();
    let mut rx = Bluetooth::new(&program);
    let transport = timing(Params::FEEDBACK, Direction::Capture);
    let decoder = bt::Decoder::LdacFeedback(feedback);
    let reverse = Program::decoder(transport, transport.media, &decoder, None).unwrap();
    let mut tx = Bluetooth::new(&reverse);
    tx.start(s, &mut client).await.map_err(|e| e.kind())?;
    rx.start(s, &mut client).await.map_err(|e| e.kind())?;
    assert_eq!(client.channel().owned(), 4);
    for (path, params, physical, module, recipient) in [
        (&rx, RX, 16, bt::ENCODER, 1_u32),
        (&tx, Params::FEEDBACK, 0, bt::DECODER, 0),
    ] {
        let id = path.endpoint().port().id();
        let channel = dsp.with_device(|m, _| {
            assert_eq!(m.modules(), 3);
            assert!(m.running.contains(&id));
            let b = &m.configured[&id];
            assert_eq!(b[8..10], 3_u16.to_le_bytes());
            assert_eq!(b[20..24], params.rate.to_le_bytes());
            let data = m
                .parameter(Service::Afe.id(), id, Id::new(module, bt::COMMUNICATION))
                .unwrap();
            assert_eq!(data[..4], recipient.to_le_bytes());
            assert_eq!(data[12..], feedback.instance.to_le_bytes());
            b[12]
        });
        s.with_device(|stack, _| {
            let bus = &stack.bam.target.bus;
            assert_eq!(
                bus.port(pgd(), physical),
                Some((params.dai.flow(), channel))
            );
            let reservation = bus.channel(pgd(), channel).unwrap();
            assert!(reservation.active);
            let mut expected = params.format().unwrap();
            if params.feedback {
                expected.timing = slimbus::Timing::HardIso;
            }
            assert_eq!(reservation.schedule.format(), expected);
        });
    }
    rx.close(s, &mut client).await.map_err(|e| e.kind())?;
    tx.close(s, &mut client).await.map_err(|e| e.kind())?;
    assert_eq!(dsp.with_device(|m, _| m.modules()), 0);
    audio.stop(s).map_err(|e| e.kind())
}
