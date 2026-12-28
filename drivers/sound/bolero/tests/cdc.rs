//! Codec 2.8, with the resources of the SM8850 device tree.
mod common;
use bolero::{
    Adaptive, Aux, Bank, Channel, Config, Controller, Corner, Divider, Error, Family, Headphone,
    Input, Invalid, Mode, Output, Root, Tuning, Unsupported, Version,
    regs::{self as r, BOLERO, LPASS_CDC, MUX, WSA2},
};
use bolero_model::{HAPTIC_BASE, MUX_BASE, Model, ModelConfig, Supply, haptics, windows};
use common::{config, fast, hp, mic, playback};
use hw::{
    Reg, Window,
    regmap::lookup,
    time::{ms, us},
};
use lpass_clock::{Clocks as _, Manager, Mask};
use probe::{Faulty, Record, Removal, audit};
use sim::{DMA_BASE, Sim, SimMmio};

/// qcom,adapt-tuning-regs of the phone.
const TUNING: Adaptive = Adaptive {
    tuning: &[
        Tuning {
            offset: 0x818,
            value: 0x7c,
            headset: 0x74,
        },
        Tuning {
            offset: 0x81c,
            value: 0x3c,
            headset: 0xb5,
        },
    ],
};
fn canoe() -> Config {
    Config {
        npl: Mask::NONE,
        rx_root: Root::Paired,
        ..config()
    }
}
type Digital = Controller<Window<SimMmio<Model>>>;
fn world(cfg: Config) -> (Sim<Model>, Digital) {
    let s = Sim::new(Model::new(ModelConfig::new(Version::V2p8)), DMA_BASE);
    let d = Controller::new(windows(s.mmio()), cfg)
        .unwrap()
        .with_haptics(haptics(s.mmio()))
        .with_adaptive(TUNING)
        .unwrap();
    (s, d)
}
#[test]
fn revision_and_resources() {
    let (s, mut d) = world(canoe());
    common::start(&s, &mut d);
    let id = d.detected().unwrap();
    assert_eq!((id.version, id.tx, id.va), (Version::V2p8, 8, 4));
    s.with_device(|m, _| {
        for (offset, value) in [
            (0x1434, 2),
            (0x14f4, 2),
            (0x15c0, 2),
            (0x1410, 2),
            (0x14d0, 2),
            (0x1590, 2),
            (0x042c, 0x0a),
            (0x30d0, 0xcc),
            (0x30d8, 0xcc),
        ] {
            assert_eq!(m.value(Reg::new(offset)), value, "{offset:#x}");
        }
        // The places of the older layout.
        assert_eq!(m.value(Reg::new(0x14b4)), 0);
        assert_eq!(m.value(Reg::new(0x1540)), 0);
    });
    // The receive mux has no transmit clock behind it.
    let (s, mut d) = world(Config {
        rx_root: Root::Transmit,
        ..canoe()
    });
    let mut m = Manager::<1>::new();
    let mut p = Supply::new(&s, lpass_clock_model::ModelConfig::default());
    assert_eq!(
        s.run(d.start(&mut m.port(&mut p, 0).unwrap(), &s)),
        Err(Error::Invalid(Invalid::Config))
    );
    assert_eq!(p.active(), Mask::NONE);
    assert!(
        Controller::new(
            windows(s.mmio()),
            Config {
                va_root: Root::Paired,
                ..canoe()
            }
        )
        .is_err()
    );
}
#[test]
fn older_codecs_refuse_the_new_blocks() {
    let unsupported = Err(Error::Unsupported(Unsupported::Extension));
    for (cfg, haptic) in [(canoe(), false), (config(), true)] {
        let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
        let mut d = Controller::new(windows(s.mmio()), cfg).unwrap();
        if haptic {
            d = d.with_haptics(haptics(s.mmio()));
        }
        let mut m = Manager::<1>::new();
        let mut p = Supply::new(&s, lpass_clock_model::ModelConfig::default());
        let result = s.run(d.start(&mut m.port(&mut p, 0).unwrap(), &s));
        assert_eq!(result.map(|_| ()), unsupported);
        assert_eq!(p.active(), Mask::NONE);
    }
    let (s, mut d) = common::world();
    let (_, _) = common::start(&s, &mut d);
    assert_eq!(d.set_pcm(true), unsupported);
    for offset in [0x7fc, 0x801, 0x880] {
        let tuning = Box::leak(Box::new([Tuning {
            offset,
            value: 0,
            headset: 0,
        }]));
        assert!(
            Controller::new(windows(s.mmio()), canoe())
                .unwrap()
                .with_adaptive(Adaptive { tuning })
                .is_err()
        );
    }
}
#[test]
fn receive_clock_pairs() {
    let (s, mut d) = world(canoe());
    let (mut m, mut p) = common::start(&s, &mut d);
    let mut slot = m.port(&mut p, 0).unwrap();
    s.run(d.receive_link(&mut slot, &s, Some(Family::Integer)))
        .unwrap();
    assert_eq!(slot.requested(), canoe().hardware | Mask::RX_TX);
    s.run(d.receive_link(&mut slot, &s, None)).unwrap();
    s.run(d.receive_link(&mut slot, &s, Some(Family::Native)))
        .unwrap();
    assert_eq!(slot.requested(), canoe().hardware | Mask::RX);
    s.with_device(|m, _| assert!(m.native()));
    s.run(d.receive_link(&mut slot, &s, None)).unwrap();
    s.with_device(|m, _| {
        assert!(!m.native());
        assert_eq!((m.glitches, m.unpowered), (0, 0));
    });
    // A lost service resets the mux from both of its inputs.
    p.restart();
    m.reset(&s);
    d.offline(&s);
    s.run(d.start(&mut m.port(&mut p, 0).unwrap(), &s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.glitches, 0));
}
#[test]
fn haptic_link() {
    let (s, mut d) = world(canoe());
    let (mut m, mut p) = common::start(&s, &mut d);
    let mut slot = m.port(&mut p, 0).unwrap();
    let value = |r: Reg<u32>| s.with_device(|m, _| m.value(Reg::new(r.offset + HAPTIC_BASE)));
    s.run(d.haptic_link(&mut slot, &s, true)).unwrap();
    assert!(d.haptic_source());
    assert_eq!(slot.requested(), canoe().hardware | Mask::WSA2_TX);
    assert_eq!(value(r::WSA2_CLK_RST_CTRL_SWR_CONTROL), 0x0d);
    assert_eq!(value(r::WSA2_CLK_RST_CTRL_MCLK_CONTROL), 1);
    assert_eq!(value(r::WSA2_CLK_RST_CTRL_FS_CNT_CONTROL), 1);
    assert_eq!(value(r::WSA2_TOP_FREQ_MCLK), 1);
    // The shared frame generator runs for this link alone.
    s.with_device(|m, _| assert_eq!(m.value(r::VA_CLK_RST_CTRL_FS_CNT_CONTROL), 1));
    // It pins the codec like every other link.
    assert!(s.run(d.suspend(&mut slot, &s)).is_err());
    s.run(d.haptic_link(&mut slot, &s, false)).unwrap();
    assert_eq!(value(r::WSA2_CLK_RST_CTRL_SWR_CONTROL), 0x0c);
    assert_eq!(value(r::WSA2_CLK_RST_CTRL_MCLK_CONTROL), 0);
    s.run(d.haptic_link(&mut slot, &s, true)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.haptic_resets, 1);
        assert_eq!(m.unpowered, 0);
    });
    s.run(d.haptic_link(&mut slot, &s, false)).unwrap();
    let mut plain = Controller::new(windows(s.mmio()), canoe()).unwrap();
    s.run(d.stop(&mut slot, &s)).unwrap();
    s.run(plain.start(&mut slot, &s)).unwrap();
    assert_eq!(
        s.run(plain.haptic_link(&mut slot, &s, true)),
        Err(Error::Invalid(Invalid::Link))
    );
}
#[test]
fn adaptive_capture() {
    let (s, mut d) = world(canoe());
    let (mut m, mut p) = common::start(&s, &mut d);
    let mut slot = m.port(&mut p, 0).unwrap();
    s.run(d.capture_link(&mut slot, &s, Some(Bank::Va)))
        .unwrap();
    let value = |offset: usize| s.with_device(|m, _| m.value(Reg::new(offset)));
    // A headset microphone on the third decimator.
    let mut head = mic(Bank::Tx, 2, Input::SoundWire(1));
    head.bcs = Some(3);
    let start = s.now();
    s.run(d.record(&mut slot, &s, head)).unwrap();
    let active = d.recording(head.path).unwrap();
    assert_eq!((active.mode, active.corner), (Mode::Standard, Corner::Hz4));
    for (offset, want) in [
        (0x900, 0x41),
        (0x934, 0x59),
        (0x938, 0x06),
        (0x918, 0x74),
        (0x91c, 0xb5),
        (0x530, 1),
        (0x504, 0x41),
        (0x30dc, 3),
    ] {
        assert_eq!(value(offset), want, "{offset:#x}");
    }
    // Button current sources unmute after three times the delay.
    s.advance_to(start + ms(5) + us(200));
    d.advance(&s).unwrap();
    assert!(s.with_device(|m, _| m.capture(head.path).mute));
    s.advance(us(200));
    d.advance(&s).unwrap();
    assert!(!s.with_device(|m, _| m.capture(head.path).mute));
    s.run(d.stop_recording(&mut slot, &s, head.path)).unwrap();
    assert_eq!(value(0x530), 3);
    assert_eq!(value(0x500), 4);
    // A local microphone on the last decimator uses the other values.
    let local = mic(Bank::Tx, 7, Input::Dmic(0));
    s.run(d.record(&mut slot, &s, local)).unwrap();
    assert_eq!((value(0xb98), value(0xb9c)), (0x7c, 0x3c));
    assert_eq!(value(0x7b0), 0);
    s.run(d.stop_recording(&mut slot, &s, local.path)).unwrap();
    // The voice bank has no block, and digital SoundWire microphones have
    // three dividers.
    let voice = mic(Bank::Va, 3, Input::SoundWire(4));
    s.run(d.record(&mut slot, &s, voice)).unwrap();
    assert_eq!(d.recording(voice.path).unwrap().corner, voice.corner);
    assert_eq!(value(0xd4), (Divider::Div16 as u8) << 1);
    let late = mic(Bank::Tx, 0, Input::SoundWire(10));
    s.run(d.record(&mut slot, &s, late)).unwrap();
    assert_eq!(value(0xc0), (Divider::Div3 as u8) << 1);
    // Codec 2.8 lacks the transmit frequency selector.
    assert_eq!(value(r::TX_TOP_CSR_FREQ_MCLK.offset), 0);
}
#[test]
fn block_off_without_tuning() {
    let s = Sim::new(Model::new(ModelConfig::new(Version::V2p8)), DMA_BASE);
    let mut d = Controller::new(windows(s.mmio()), canoe()).unwrap();
    let (mut m, mut p) = common::start(&s, &mut d);
    let mut slot = m.port(&mut p, 0).unwrap();
    hw::Mmio::write(&s.mmio(), Reg::<u32>::new(0x880), 0x41);
    let cap = mic(Bank::Tx, 1, Input::Dmic(2));
    s.run(d.record(&mut slot, &s, cap)).unwrap();
    s.with_device(|m, _| assert_eq!(m.value(Reg::new(0x880)), 0));
    assert_eq!(d.recording(cap.path), Some(cap));
}
#[test]
fn compander_zones_and_strides() {
    let (s, mut d) = world(canoe());
    let (_m, _p) = common::rx(&s, &mut d);
    let zones = |base: usize| {
        s.with_device(|m, _| core::array::from_fn::<u8, 9, _>(|i| m.value(Reg::new(base + 4 * i))))
    };
    for (ear, high_fidelity, want) in [
        (false, false, [6, 18, 33, 48, 63, 72, 196, 12, 12]),
        (false, true, [6, 18, 30, 42, 54, 60, 196, 0, 12]),
        (true, true, [6, 18, 30, 42, 48, 48, 220, 12, 12]),
    ] {
        let h = Headphone {
            ear,
            high_fidelity,
            ..hp()
        };
        d.play(&s, playback(Output::Left(h))).unwrap();
        d.play(&s, playback(Output::Right(h))).unwrap();
        assert_eq!(zones(0x1828), want);
        assert_eq!(zones(0x1888), want);
        s.with_device(|m, _| {
            assert!(m.playback(Channel::Right, false).enabled);
            assert_eq!(m.value(Reg::new(0x14c0)) & 0x3f, 0x34);
            assert_eq!(m.value(Reg::new(0x1500)), 1);
            assert_eq!(m.value(Reg::new(0x1860)) & 1, 1);
            assert_eq!(m.value(Reg::new(0x1480)), 0);
        });
        d.mute(Channel::Right, false).unwrap();
        d.reset_compander(Channel::Right).unwrap();
        d.stop_playing(&s, Channel::Left).unwrap();
        d.stop_playing(&s, Channel::Right).unwrap();
    }
}
#[test]
fn pcm_headphones() {
    let (s, mut d) = world(canoe());
    let (_m, _p) = common::rx(&s, &mut d);
    d.set_pcm(true).unwrap();
    let format = || s.with_device(|m, _| m.value(r::RX_TOP_SWR_CTRL));
    d.play(&s, playback(Output::Left(hp()))).unwrap();
    assert_eq!(d.set_pcm(false), Err(Error::Invalid(Invalid::Busy)));
    d.play(&s, playback(Output::Right(hp()))).unwrap();
    assert_eq!(format(), 2);
    s.with_device(|m, _| {
        // No compander, harmonic correction or idle detection.
        assert_eq!(m.value(Reg::new(0x1404)), 0x48);
        assert_eq!(m.value(r::RX_COMPANDER0_CTL0), 0);
        assert_eq!(m.value(r::RX_IDLE_DETECT_PATH_CTL), 0);
        assert_eq!(m.curves[0], []);
    });
    d.stop_playing(&s, Channel::Left).unwrap();
    assert_eq!(format(), 2);
    d.stop_playing(&s, Channel::Right).unwrap();
    assert_eq!(format(), 0);
    d.set_pcm(false).unwrap();
}
#[test]
fn limiter_decodes_the_battery_current() {
    let (s, mut d) = world(canoe());
    let (_m, _p) = common::rx(&s, &mut d);
    let aux = Output::Aux(Aux {
        soft_clip: true,
        high_pass: true,
        limiter: true,
    });
    d.play(&s, playback(aux)).unwrap();
    let decode = || {
        s.with_device(|m, _| [0x1600, 0x1604, 0x1608, 0x15c0, 0x15cc].map(|o| m.value(Reg::new(o))))
    };
    assert_eq!(decode(), [1, 1, 1, 2, 1]);
    d.mute(Channel::Aux, false).unwrap();
    d.stop_playing(&s, Channel::Aux).unwrap();
    assert_eq!(decode(), [0, 0, 0, 0, 0]);
}
fn sweep(plan: &Removal) -> (Sim<Model>, bolero::Result<()>) {
    let s = Sim::new(Model::new(ModelConfig::new(Version::V2p8)), DMA_BASE);
    let mut supply = Supply::new(&s, lpass_clock_model::ModelConfig::default());
    let mut manager = Manager::<1>::new();
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let io = Faulty::new(s.mmio(), plan);
    let mut codec = Controller::new(
        windows(&io),
        Config {
            timeouts: fast(),
            ..canoe()
        },
    )
    .unwrap()
    .with_haptics(haptics(&io))
    .with_adaptive(TUNING)
    .unwrap();
    let mut cap = mic(Bank::Tx, 2, Input::SoundWire(0));
    cap.bcs = Some(1);
    let result = s
        .run_within(ms(40), async {
            codec.start(&mut slot, &s).await?;
            codec.haptic_link(&mut slot, &s, true).await?;
            codec.capture_link(&mut slot, &s, Some(Bank::Va)).await?;
            codec
                .receive_link(&mut slot, &s, Some(Family::Integer))
                .await?;
            codec.play(&s, playback(Output::Right(hp())))?;
            codec.mute(Channel::Right, false)?;
            codec.record(&mut slot, &s, cap).await?;
            s.advance(ms(1));
            codec.advance(&s)?;
            codec.stop_recording(&mut slot, &s, cap.path).await?;
            codec.stop_playing(&s, Channel::Right)?;
            codec.set_pcm(true)?;
            codec.play(&s, playback(Output::Left(hp())))?;
            codec.stop_playing(&s, Channel::Left)?;
            codec.receive_link(&mut slot, &s, None).await?;
            codec.capture_link(&mut slot, &s, None).await?;
            codec.haptic_link(&mut slot, &s, false).await?;
            codec.suspend(&mut slot, &s).await?;
            codec.resume(&mut slot, &s).await?;
            codec.stop(&mut slot, &s).await
        })
        .expect("transition hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = sweep(&plan);
    result.unwrap();
    s.with_device(|m, _| assert_eq!((m.unpowered, m.glitches), (0, 0)));
    let records = s.records();
    for item in &records {
        if let Record::Mmio(io) = &item.record {
            let o = io.offset;
            assert!(
                match o {
                    HAPTIC_BASE.. => lookup(WSA2, o - HAPTIC_BASE).is_some(),
                    MUX_BASE.. => lookup(MUX, o - MUX_BASE).is_some(),
                    _ => lookup(LPASS_CDC, o).is_some() || lookup(BOLERO, o).is_some(),
                },
                "offset {o:#x}"
            );
        }
    }
    assert_eq!(audit::sync(&records, BOLERO).count(), 0);
    assert_eq!(audit::fences(&records, BOLERO).count(), 0);
    let accesses = plan.accesses();
    println!("{accesses} MMIO accesses");
    for k in 0..=accesses {
        let removal = Removal::after(k);
        match sweep(&removal).1 {
            Err(e) => assert_eq!(e, Error::Gone, "MMIO k={k}"),
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "MMIO k={k}"),
        }
    }
}
