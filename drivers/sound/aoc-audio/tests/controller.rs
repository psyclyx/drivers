//! Lifecycle over independent input and output firmware queues.
mod common;
use aoc_audio::{
    Capture, Error, Fault, Invalid, Path, Playback, Service, State, Unsupported, Wait,
    command::{input as i, output as o},
    mixer::{Gain, Sidetone, Speed},
    voice::{Call, Leg, Mic, ModemInput, Record, Session},
    wire::{Codec, Decoder, Input, Mode, Parameter, Process},
};
use aoc_audio_model::{Fault as Inject, Model, ModelConfig, Ring};
use common::{MIC, PCM, PDM, world};
use hw::time::{ms, us};
#[test]
fn playback_routing_and_unwind() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let mut pb = Playback::new(PCM).unwrap();
    assert_eq!(
        s.run(pb.start(&mut c, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(pb.prepare(&mut c, &s)).unwrap();
    assert_eq!(pb.state(), State::Prepared);
    s.run(pb.bind(&mut c, &s, 1, true)).unwrap();
    s.run(pb.bind(&mut c, &s, 3, true)).unwrap();
    s.run(pb.volume(&mut c, &s, 1, 99)).unwrap();
    assert_eq!(
        s.run(c.parameter(
            &s,
            Parameter {
                block: 17,
                component: 0,
                key: 2
            }
        )),
        Ok(99)
    );
    assert_eq!(s.run(c.sink_maps(&s)), Ok([0, 4, 0, 4, 0]));
    assert_eq!(pb.sinks(), 0b1010);
    s.run(pb.start(&mut c, &s)).unwrap();
    assert_eq!(pb.state(), State::Running);
    s.run(pb.bind(&mut c, &s, 3, false)).unwrap();
    assert_eq!(s.run(c.dsp_state(&s)), Ok(1));
    s.run(pb.stop(&mut c, &s)).unwrap();
    s.run(pb.start(&mut c, &s)).unwrap();
    s.run(pb.close(&mut c, &s)).unwrap();
    assert_eq!(pb.state(), State::Stopped);
    assert_eq!(s.run(c.dsp_state(&s)), Ok(0));
    assert_eq!(q.sinks, [0; 5]);
    assert_eq!(q.history[0].cmd, o::EP_SETUP);
    assert_eq!(
        q.history[0].body,
        [
            0, 0, 0, 0, 0x34, 0x12, 0, 0, 0, 0, 0, 0, 2, 1, 5, 1, 0, 2, 1, 0
        ]
    );
    assert_eq!(q.history[1].body, [2, 32, 0, 0, 0, 8, 0, 0, 0, 0]);
}
#[test]
fn playback_special_modes() {
    for (mode, trigger) in [
        (Mode::Haptics, Some(o::SOURCE)),
        (Mode::HiFi, Some(o::USB_HIFI_PLAYBACK_START)),
        (Mode::InCall, Some(o::SET_INCALL_MUSIC)),
        (Mode::Voip, None),
    ] {
        let (s, mut link, mut q, mut buf) = world(Service::Output);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        let mut cfg = PCM;
        cfg.entry.mode = mode;
        cfg.incall_ring = (mode == Mode::InCall).then_some(1);
        let mut pb = Playback::new(cfg).unwrap();
        s.run(pb.prepare(&mut c, &s)).unwrap();
        s.run(pb.start(&mut c, &s)).unwrap();
        if mode == Mode::Haptics {
            assert_eq!(
                s.run(pb.volume(&mut c, &s, 1, 42)),
                Err(Error::Unsupported(Unsupported::Operation))
            );
        }
        if mode == Mode::InCall {
            assert!(s.run(c.music_active(&s, 1)).unwrap());
        }
        s.run(pb.close(&mut c, &s)).unwrap();
        if let Some(cmd) = trigger {
            assert!(q.history.iter().any(|r| r.cmd == cmd));
        } else {
            assert_eq!(q.history.len(), 1);
        }
        if mode != Mode::Haptics {
            assert_eq!(q.history[0].cmd, o::EP_SETUP2);
        }
    }
}
#[test]
fn gapless_codec() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    q.frames = (1 << 42) + 7;
    q.samples = 0x1122_3344_5566_7788;
    q.queued = 7;
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let mut cfg = PCM;
    cfg.entry.mode = Mode::Offload;
    cfg.decoder = Some(Decoder {
        codec: Codec::Opus,
        options: [0x90; 14],
        gapless: true,
    });
    let mut pb = Playback::new(cfg).unwrap();
    s.run(pb.prepare(&mut c, &s)).unwrap();
    s.run(pb.metadata(&mut c, &s, 7, 12)).unwrap();
    s.run(pb.start(&mut c, &s)).unwrap();
    s.run(pb.pause(&mut c, &s)).unwrap();
    assert_eq!(pb.state(), State::Paused);
    s.run(pb.start(&mut c, &s)).unwrap();
    s.run(pb.partial_drain(&mut c, &s)).unwrap();
    let mut eof = Ring::new(4);
    assert!(!pb.eof(&mut eof, &mut [0; 4]).unwrap());
    eof.produce(&[0; 4]);
    assert_eq!(
        pb.eof(&mut eof, &mut [0; 2]),
        Err(Error::Invalid(Invalid::Workspace))
    );
    assert!(pb.eof(&mut eof, &mut [0; 4]).unwrap());
    assert_eq!(s.run(pb.frames(&mut c, &s)), Ok((1 << 42) + 7));
    assert_eq!(
        s.run(pb.samples(&mut c, &s, true)),
        Ok(0x1122_3344_5566_7788)
    );
    assert_eq!(s.run(pb.samples(&mut c, &s, false)), Ok(7));
    s.run(pb.stop(&mut c, &s)).unwrap();
    assert_eq!(
        s.run(pb.start(&mut c, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(pb.prepare(&mut c, &s)).unwrap();
    s.run(pb.close(&mut c, &s)).unwrap();
    assert!(!q.gapless);
    assert_eq!(q.sources, 0);
    assert_eq!(q.history[0].cmd, o::DECODE_FLUSH_RB);
    assert_eq!(q.history[1].body, [7, 0, 0, 0, 12, 0, 0, 0]);
    assert_eq!(q.history[2].cmd, o::DECODER_CFG_GAPLESS);
    assert_eq!(&q.history[2].body[27..33], &[0x80, 0xbb, 0, 0, 7, 2]);
    assert_eq!(
        q.history
            .iter()
            .filter(|r| r.cmd == o::DECODER_CFG_GAPLESS)
            .count(),
        1
    );
}
#[test]
fn capture_taps_share_input_and_spatial_module() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let mut cfg = MIC;
    cfg.params.process = Process::Spatial;
    cfg.params.format.channels = 4;
    let mut mic = Capture::new(cfg).unwrap();
    s.run(mic.prepare(&mut c, &s)).unwrap();
    assert_eq!(
        s.run(mic.start(&mut c, &s, Path::Raw)),
        Err(Error::Invalid(Invalid::Format))
    );
    s.run(mic.start_channels(&mut c, &s, Path::Raw, 1)).unwrap();
    s.run(mic.start(&mut c, &s, Path::Normal)).unwrap();
    s.run(mic.start_channels(&mut c, &s, Path::Mmap, 2))
        .unwrap();
    assert!(mic.active(Path::Mmap));
    s.run(mic.stop(&mut c, &s, Path::Normal)).unwrap();
    assert_eq!(mic.state(), State::Running);
    s.run(mic.stop(&mut c, &s, Path::Mmap)).unwrap();
    assert_eq!(q.taps, 3);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(mic.close(&mut c, &s)).unwrap();
    assert_eq!(mic.state(), State::Stopped);
    assert_eq!(q.input, None);
    assert_eq!(q.taps, 0);
    let cmds: Vec<_> = q.history.iter().map(|r| r.cmd).collect();
    assert_eq!(
        cmds,
        [
            i::SPATIAL_START,
            i::MIC_RECORD_AP_SET_PARAMS,
            i::MIC_RECORD_AP_SET_PARAMS2,
            i::SET_PARAMETER,
            i::AP_INPUT_START,
            i::RAW_ENABLE_2,
            i::SET_AP_MIC_INDEX,
            i::MIC_RECORD_AP_START_DATA,
            i::MMAP_ENABLE_2,
            i::MIC_MMAP_DISABLE,
            i::MIC_RAW_DISABLE,
            i::AP_INPUT_STOP,
            i::SPATIAL_STOP
        ]
    );
    assert_eq!(
        &q.history[1].body,
        &[4, 1, 5, 1, 0, 9, 10, 4, 3, 0, 255, 255, 5, 1]
    );
    assert_eq!(&q.history[3].body, &[139, 0, 0, 0, 0, 0, 3, 0, 255, 255]);
}
#[test]
fn ultrasonic_and_external_sources() {
    for source in [
        Input::Mic,
        Input::Bluetooth,
        Input::Usb,
        Input::Eraser,
        Input::Modem,
    ] {
        let (s, mut link, mut q, mut buf) = world(Service::Input);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        let mut cfg = MIC;
        cfg.ultrasonic = source == Input::Mic;
        cfg.source = source;
        if cfg.ultrasonic {
            cfg.params.format.rate_hz = 96_000;
        } else {
            cfg.params.pdm.interleave = [None; 4];
        }
        let mut cap = Capture::new(cfg).unwrap();
        s.run(cap.prepare(&mut c, &s)).unwrap();
        if cfg.ultrasonic {
            assert!(s.run(cap.start(&mut c, &s, Path::Mmap)).is_err());
        }
        s.run(cap.start(&mut c, &s, Path::Normal)).unwrap();
        s.run(cap.close(&mut c, &s)).unwrap();
        assert_eq!(q.input, None);
        assert!(!q.ultrasonic);
        if cfg.ultrasonic {
            assert_eq!(q.history[0].cmd, i::ULTRASONIC_AP_SET_PARAMS);
            assert_eq!(q.history[0].body[12], 6);
            assert_eq!(q.history[3].cmd, i::ULTRASONIC_AP_START);
        } else {
            assert_eq!(q.history[2].body, [source as u8]);
        }
    }
}
#[test]
fn cancelled_binding_and_lost_start_are_released() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut pb = Playback::new(PCM).unwrap();
    q.inject_on(o::BIND2, Inject::Missing);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(pb.prepare(&mut c, &s)).unwrap();
    assert!(s.run_within(us(1), pb.bind(&mut c, &s, 2, true)).is_none());
    assert_eq!(pb.state(), State::Starting);
    assert_eq!(q.sinks[2], 4);
    q.inject_on(o::SOURCE, Inject::Missing);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(pb.close(&mut c, &s)).unwrap();
    s.run(pb.prepare(&mut c, &s)).unwrap();
    assert!(matches!(
        s.run(pb.start(&mut c, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert_eq!(pb.state(), State::Failed);
    assert_eq!(q.sources, 4);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(pb.close(&mut c, &s)).unwrap();
    assert_eq!(q.sources, 0);
    assert_eq!(q.sinks, [0; 5]);
}
#[test]
fn late_command_and_sequence_rollover() {
    let (s, mut link, _, mut buf) = world(Service::Output);
    let mut q = Model::new(ModelConfig {
        service: Service::Output,
        busy: 2,
        latency: 2,
    });
    q.push(&[1, 3, 5, 0, 7]);
    q.inject(Inject::Stale);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let mut drained = Vec::new();
    s.run(c.exchange(&s, o::DSP_MODE_GET, &[0], |v| drained.push(v.to_vec())))
        .unwrap();
    assert_eq!(drained.len(), 2);
    assert_eq!(drained[0], [1, 3, 5, 0, 7]);
    assert_eq!(drained[1][1], 255);
    for _ in 0..256 {
        assert_eq!(s.run(c.dsp_mode(&s)), Ok(0));
    }
    assert_eq!(link.counter(), 1);
    assert_eq!(q.history[255].counter, 255);
    assert_eq!(q.history[256].counter, 0);
}
#[test]
fn transfer_errors_and_deadlines() {
    let (s, mut link, _, mut buf) = world(Service::Output);
    let mut q = Model::new(ModelConfig {
        service: Service::Output,
        busy: 40,
        latency: 0,
    });
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    assert!(matches!(
        s.run(c.dsp_mode(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    assert_eq!(q.history.len(), 0);
    let mut q = Model::new(ModelConfig {
        service: Service::Output,
        busy: 0,
        latency: 14,
    });
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(c.set_dsp_mode(&s, 1)).unwrap();
    assert!(matches!(
        s.run(c.dsp_mode(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    let mut q = Model::new(ModelConfig::new(Service::Output));
    link.after_reset(None).unwrap();
    for (fault, err) in [
        (Inject::Status(-123), Fault::Status(-123)),
        (Inject::Short(-99), Fault::Short(-99)),
        (Inject::Before, Fault::Transport(hw::Kind::Device)),
        (Inject::Empty, Fault::Length),
        (Inject::Selector, Fault::Identity),
        (Inject::Length, Fault::Envelope(aoc_command::Error::Length)),
    ] {
        q.inject(fault);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(s.run(c.sink_state(&s, 0)), Err(Error::Device(err)));
    }
    q.inject(Inject::WrongId);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    assert!(matches!(
        s.run(c.dsp_mode(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    q.vanish();
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    assert_eq!(s.run(c.dsp_mode(&s)), Err(Error::Gone));
}
#[test]
fn geometry_and_service_failures_emit_no_commands() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    assert!(link.bind(&mut q, &mut buf[..7]).is_err());
    let mut c = link.bind(&mut q, &mut buf[..9]).unwrap();
    let mut pb = Playback::new(PCM).unwrap();
    assert_eq!(
        s.run(pb.prepare(&mut c, &s)),
        Err(Error::Invalid(Invalid::Service))
    );
    assert_eq!(
        s.run(c.set(&s, i::SET_PARAMETER, &[0; 10])),
        Err(Error::Invalid(Invalid::Workspace))
    );
    assert_eq!(
        s.run(c.set(&s, i::SET_AP_MIC_INDEX, &[])),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(
        s.run(c.set_mic_power(&s, 4, true)),
        Err(Error::Invalid(Invalid::Microphones))
    );
    let mut cfg = MIC;
    cfg.params.pdm.interleave = [None; 4];
    assert!(Capture::new(cfg).is_err());
    cfg = MIC;
    cfg.buffer.period = 3;
    assert!(Capture::new(cfg).is_err());
    let mut cfg = PCM;
    cfg.entry.mode = Mode::Signal;
    assert!(Playback::new(cfg).is_err());
    cfg.entry.mode = Mode::InCall;
    assert!(Playback::new(cfg).is_err());
    assert_eq!(q.history.len(), 0);
}
#[test]
fn microphone_gain_clock_and_call_path() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(c.set_mic_power(&s, 3, true)).unwrap();
    assert_eq!(s.run(c.mic_power(&s, 3)), Ok(true));
    assert_eq!(s.run(c.mic_active(&s, 3)), Ok(true));
    assert_eq!(s.run(c.mic_clock(&s)), Ok(3_072_000));
    s.run(c.set_mic_gain(&s, Gain::High, -130)).unwrap();
    assert_eq!(s.run(c.mic_gain(&s, Gain::Current)), Ok(-130));
    assert!(s.run(c.set_mic_gain(&s, Gain::Low, 300)).is_err());
    s.run(c.set_dc_blocker(&s, true)).unwrap();
    assert_eq!(s.run(c.dc_blocker(&s)), Ok(true));
    let modem = ModemInput {
        source: Mic::Microphone,
        reference: Mic::Usb,
        pdm: Some(PDM),
    };
    s.run(c.modem_input(&s, Some(modem))).unwrap();
    s.run(c.aec_reference(&s, Mic::Bluetooth)).unwrap();
    s.run(c.capture_aec(&s, true)).unwrap();
    s.run(c.modem_input(&s, None)).unwrap();
    s.run(c.set_mic_power(&s, 3, false)).unwrap();
    assert_eq!(q.power, 0);
    assert_eq!(
        q.history
            .iter()
            .find(|r| r.cmd == i::MODEM_INPUT_START_2)
            .unwrap()
            .body,
        [0, 2]
    );
}
#[test]
fn sidetone_and_decoder_mixer() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let side = Sidetone {
        db: -21,
        stages: 3,
        mic: 1,
    };
    s.run(c.set_sidetone(&s, side)).unwrap();
    assert_eq!(s.run(c.sidetone(&s)), Ok(side));
    let eq = [1, 2, u32::MAX, 4, 5, 0x3f80_0000];
    s.run(c.set_sidetone_eq(&s, 4, eq)).unwrap();
    assert_eq!(s.run(c.sidetone_eq(&s, 4)), Ok(eq));
    assert!(s.run(c.sidetone_eq(&s, 5)).is_err());
    s.run(c.set_decoder_gain(&s, [-1, 100])).unwrap();
    assert_eq!(s.run(c.decoder_gain(&s)), Ok([-1, 100]));
    s.run_within(ms(150), c.set_decoder_gain(&s, [0; 2]))
        .unwrap()
        .unwrap();
    let speed = Speed {
        speed_bits: 0x3f80_0000,
        pitch_bits: 0x3fa0_0000,
        stretch: 1,
        fallback: -1,
    };
    s.run(c.set_speed(&s, speed)).unwrap();
    s.run(c.set_sink(&s, 3, 2, true)).unwrap();
    assert_eq!(s.run(c.sink_state(&s, 3)), Ok(2));
    assert_eq!(
        q.history
            .iter()
            .find(|r| r.cmd == o::DECODER_CFG_SPEED)
            .unwrap()
            .body,
        &[0, 0, 128, 63, 0, 0, 160, 63, 1, 0, 0, 0, 255, 255, 255, 255]
    );
}
#[test]
fn shared_voice_calls() {
    for kind in [Call::Modem, Call::Voip, Call::Rtp] {
        let (s, mut link, mut q, mut buf) = world(Service::Output);
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        let mut call = Session::new(kind);
        s.run(call.acquire(&mut c, &s, Leg::Downlink)).unwrap();
        s.run(call.acquire(&mut c, &s, Leg::Uplink)).unwrap();
        assert!(s.run(call.acquire(&mut c, &s, Leg::Uplink)).is_err());
        s.run(c.set_incall_capture(&s, 2, Record::Both)).unwrap();
        assert_eq!(s.run(c.incall_capture(&s, 2)), Ok(3));
        s.run(c.set_music_channel(&s, 1, 2)).unwrap();
        assert_eq!(s.run(c.music_channel(&s, 1)), Ok(2));
        s.run(call.release(&mut c, &s, Leg::Downlink)).unwrap();
        assert_eq!(call.state(), State::Running);
        s.run(call.release(&mut c, &s, Leg::Uplink)).unwrap();
        assert_eq!(call.state(), State::Stopped);
        assert_eq!(q.history.len(), 6);
        assert_eq!(q.calls, 0);
    }
}

#[test]
fn capture_injection_geometry_and_stop_order() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    let mut cap = Capture::new(MIC).unwrap();
    s.run(cap.prepare(&mut c, &s)).unwrap();
    s.run(cap.start(&mut c, &s, Path::Normal)).unwrap();
    let mut wrong = common::FORMAT;
    wrong.channels = 1;
    assert_eq!(
        s.run(cap.injection(&mut c, &s, Some(wrong))),
        Err(Error::Invalid(Invalid::Format))
    );
    s.run(cap.injection(&mut c, &s, Some(common::FORMAT)))
        .unwrap();
    s.run(cap.close(&mut c, &s)).unwrap();
    let last: Vec<_> = q.history.iter().rev().take(3).map(|r| r.cmd).collect();
    assert_eq!(
        last,
        [
            i::AP_INPUT_STOP,
            i::CAPTURE_INJECTION_STOP,
            i::CAPTURE_INJECTION_START
        ]
    );
}
#[test]
fn signed_sidetone_fields_are_bounded_on_both_paths() {
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    for raw in [
        [-97, 2, 1],
        [1, 1, 3],
        [-24, -1, 0],
        [-48, 0, 0],
        [-48, 6, 1],
        [-48, 4, -1],
        [-48, 5, 4],
    ] {
        q.sidetone = raw;
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(s.run(c.sidetone(&s)), Err(Error::Device(Fault::Format)));
        assert!(
            s.run(c.set_sidetone(
                &s,
                Sidetone {
                    db: raw[0],
                    stages: raw[1].cast_unsigned(),
                    mic: raw[2].cast_unsigned()
                }
            ))
            .is_err()
        );
    }
    assert!(q.history.iter().all(|r| r.cmd == o::GET_SIDETONE));
    for side in [
        Sidetone {
            db: -96,
            stages: 1,
            mic: 3,
        },
        Sidetone {
            db: 0,
            stages: 5,
            mic: 0,
        },
    ] {
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        s.run(c.set_sidetone(&s, side)).unwrap();
        assert_eq!(s.run(c.sidetone(&s)), Ok(side));
        assert_eq!(
            q.sidetone,
            [side.db, side.stages.cast_signed(), side.mic.cast_signed()]
        );
    }
}
#[test]
fn decoder_uses_full_width_mask_and_preserves_inactive_channel() {
    use aoc_audio::mixer::DecoderChannel::{Left, Right};
    let (s, mut link, mut q, mut buf) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(c.set_decoder_gain(&s, [i32::MIN, i32::MAX])).unwrap();
    assert_eq!(s.run(c.decoder_channel(&s, Left)), Ok(i32::MIN));
    assert_eq!(s.run(c.decoder_channel(&s, Right)), Ok(i32::MAX));
    s.run(c.set_decoder_channel(&s, Left, 0)).unwrap();
    assert_eq!(s.run(c.decoder_gain(&s)), Ok([0, i32::MAX]));
    s.run(c.set_decoder_channel(&s, Right, -73)).unwrap();
    assert_eq!(s.run(c.decoder_gain(&s)), Ok([0, -73]));
    assert_eq!(q.gains, [0, -73]);
    assert!(q.history.iter().all(|r| r.cmd != o::DEC_RESET_CURRENT_GAIN));
    let mut sets = q
        .history
        .iter()
        .filter(|r| r.cmd == o::DEC_CH_GAIN_SET)
        .skip(1);
    assert_eq!(
        sets.next().unwrap().body,
        [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    );
    assert_eq!(
        sets.next().unwrap().body,
        [2, 0, 0, 0, 0, 0, 0, 0, 183, 255, 255, 255]
    );
    for offset in 0..4 {
        q.inject(Inject::Corrupt(offset, 0x80));
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(
            s.run(c.decoder_channel(&s, Right)),
            Err(Error::Device(Fault::Identity))
        );
    }
    let mut c = link.bind(&mut q, &mut buf).unwrap();
    s.run(c.set_decoder_gain(&s, [0; 2])).unwrap();
    assert_eq!(q.gains, [0; 2]);
    assert_eq!(
        q.history
            .iter()
            .filter(|r| r.cmd == o::DEC_RESET_CURRENT_GAIN)
            .count(),
        1
    );
}
#[test]
fn microphone_reports_the_complete_power_byte() {
    let (s, mut link, mut q, mut buf) = world(Service::Input);
    for power in [0x00, 0x01, 0x02, 0x7f, 0x80, 0xff] {
        q.inject(Inject::Corrupt(1, power));
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(s.run(c.mic_power_state(&s, 2)), Ok(power));
        q.inject(Inject::Corrupt(1, power));
        let mut c = link.bind(&mut q, &mut buf).unwrap();
        assert_eq!(s.run(c.mic_power(&s, 2)), Ok(power != 0));
    }
}
