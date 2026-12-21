//! Input and output processing controls across queue service and DSP restart.
mod common;
use aoc_audio::{
    Error, Fault, Invalid, Pending, Service,
    command::{input as i, output as o},
    external::{Endpoint, Usb},
    mixer::{Gate, Haptics, SourceGain},
    voice::TeleCapture,
    wire::Process,
};
use aoc_audio_model::{Fault as Inject, Model, ModelConfig, Usb as Packed};
use common::world;
use hw::time::us;
use ipc_model::Boot;
use proptest::prelude::*;

#[test]
fn independent_path_pairs_stay_on_their_own_queues() {
    use Gate::*;
    for (path, start, stop, service) in [
        (UsbPlayback, 262, 263, Service::Output),
        (UsbCapture, 307, 308, Service::Input),
        (DirectUltrasonic, 320, 321, Service::Input),
        (SpeakerAec, 260, 261, Service::Output),
        (VoiceCca, 281, 282, Service::Output),
        (VoipCca, 291, 292, Service::Output),
        (BluetoothCapture, 214, 215, Service::Input),
        (BluetoothDecoder, 216, 217, Service::Input),
        (MicCompensation, 355, 356, Service::Input),
        (WindNoiseReduction, 301, 302, Service::Input),
        (SpatialCapture, 303, 304, Service::Input),
        (InCallSelect, 220, 221, Service::Input),
    ] {
        let (s, mut link, mut q, mut work) = world(service);
        for (enabled, id) in [(true, start), (false, stop)] {
            let mut c = link.bind(&mut q, &mut work).unwrap();
            s.run(c.gate(&s, path, enabled)).unwrap();
            let sent = q.history.last().unwrap();
            assert_eq!(sent.cmd.id, id);
            assert_eq!(sent.cmd.service, service);
            assert_eq!(sent.body.len(), 0);
            assert_eq!(q.paths.enabled(path), enabled);
        }
        let other = if service == Service::Output {
            Service::Input
        } else {
            Service::Output
        };
        let (_, mut link, mut q, mut work) = world(other);
        let mut c = link.bind(&mut q, &mut work).unwrap();
        assert_eq!(s.run(c.gate(&s, path, true)), Err(Invalid::Service.into()));
        assert_eq!(q.history.len(), 0);
    }
}

#[test]
fn signed_source_gains_and_timeout_are_independent_of_hardware_gain() {
    let (s, mut link, mut q, mut work) = world(Service::Input);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    for (which, gain) in [
        (SourceGain::ChrePdm, -1280),
        (SourceGain::ChreAec, 1280),
        (SourceGain::HdMic, -11),
    ] {
        s.run(c.set_source_gain(&s, which, gain)).unwrap();
        for bad in [-1281, 1281, i32::MIN, i32::MAX] {
            assert_eq!(
                s.run(c.set_source_gain(&s, which, bad)),
                Err(Invalid::Control.into())
            );
        }
    }
    assert_eq!(
        s.run(c.chre_aec_timeout(&s, 60_001)),
        Err(Invalid::Control.into())
    );
    s.run(c.chre_aec_timeout(&s, 60_000)).unwrap();
    assert_eq!(q.paths.timeout_ms, 60_000);
    assert_eq!(q.paths.gain, [-1280, 1280, -11]);
    assert_eq!(q.history.len(), 4);
    assert_eq!(q.history[0].body, [0, 0xfb, 0xff, 0xff]);
    assert_eq!(q.history[3].body, [0x60, 0xea, 0, 0]);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    s.run(c.chre_aec_timeout(&s, 0)).unwrap();
    assert_eq!(q.paths.timeout_ms, 0);
}

#[test]
fn microphone_selector_and_both_loopback_stop_lengths() {
    let (s, mut link, mut q, mut work) = world(Service::Input);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    for path in [Process::Raw, Process::Spatial, Process::Hd] {
        s.run(c.set_mic_process(&s, path)).unwrap();
        assert_eq!(s.run(c.mic_process(&s)), Ok(path));
    }
    q.inject_on(i::GET_AP_MIC_INDEX, Inject::Selector);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    assert_eq!(s.run(c.mic_process(&s)), Err(Error::Device(Fault::Format)));
    assert_eq!(
        s.run(c.mic_loopback(&s, true, 17)),
        Err(Invalid::Control.into())
    );
    s.run(c.mic_loopback(&s, true, 48_000)).unwrap();
    assert_eq!(q.paths.loopback, Some(5));
    let mut c = link.bind(&mut q, &mut work).unwrap();
    s.run(c.mic_loopback(&s, false, 48_000)).unwrap();
    assert_eq!(q.paths.loopback, None);
    assert_eq!(q.history.last().unwrap().cmd, i::MIC_LOOPBACK_STOP_RATE);
    assert_eq!(q.history.last().unwrap().body, [5]);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    s.run(c.mic_loopback(&s, true, 16_000)).unwrap();
    s.run(c.simple(&s, i::MIC_LOOPBACK_STOP)).unwrap();
    assert_eq!(q.paths.loopback, None);
    assert_eq!(q.history.last().unwrap().body.len(), 0);
}

#[test]
fn speech_stream_echo_and_haptics_selection() {
    let (s, mut link, mut q, mut work) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    let all = [
        TeleCapture::Uplink,
        TeleCapture::Downlink,
        TeleCapture::Both,
    ];
    for path in all {
        s.run(c.set_tele_capture(&s, path, true)).unwrap();
        assert_eq!(s.run(c.tele_capture(&s, path)), Ok(true));
    }
    s.run(c.set_tele_capture(&s, TeleCapture::Both, false))
        .unwrap();
    assert_eq!(q.paths.speech, [true, true, false]);
    q.inject_on(o::GET_TELE_CAPTURE, Inject::Selector);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    assert_eq!(
        s.run(c.tele_capture(&s, TeleCapture::Uplink)),
        Err(Error::Device(Fault::Identity))
    );
    for mode in [Haptics::Pcm, Haptics::Effects, Haptics::Off] {
        let mut c = link.bind(&mut q, &mut work).unwrap();
        s.run(c.haptics(&s, mode)).unwrap();
        assert_eq!(q.paths.haptics, mode as u8);
        assert_eq!(q.history.last().unwrap().body, [mode as u8]);
    }
}

#[test]
fn first_generation_usb_omits_both_format_fields_and_bus_number() {
    let (s, mut link, mut q, mut work) = world(Service::Output);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    let input = Endpoint {
        number: 0x83,
        format: 0x1234_5678,
        channels: 1,
        rate_hz: 16_000,
        width: 16,
    };
    let output = Endpoint {
        number: 4,
        format: 0x9876_5432,
        channels: 2,
        rate_hz: 48_000,
        width: 32,
    };
    let cfg = Usb {
        bus: 0x5678,
        device: 0x3412,
        tx: Some(output),
        rx: Some(input),
    };
    let bytes = [
        0x12, 0x34, 4, 0, 0x80, 0xbb, 0, 0, 2, 32, 1, 0x83, 0, 0x80, 0x3e, 0, 0, 1, 16, 1,
    ];
    assert_eq!(cfg.encode_v1().unwrap(), bytes);
    let invalid = Usb {
        rx: Some(Endpoint { width: 0, ..input }),
        ..cfg
    };
    assert_eq!(s.run(c.usb_v1(&s, invalid)), Err(Invalid::Control.into()));
    s.run(c.usb_v1(&s, cfg)).unwrap();
    assert_eq!(q.history.len(), 1);
    assert_eq!(q.paths.usb, Some(Packed::V1(bytes)));
    let mut c = link.bind(&mut q, &mut work).unwrap();
    s.run(c.usb(&s, cfg)).unwrap();
    assert_eq!(q.paths.usb, Some(Packed::V2(cfg.encode().unwrap())));
    assert_eq!(
        &Usb { tx: None, ..cfg }.encode_v1().unwrap()[2..11],
        &[0; 9]
    );
}

#[test]
fn voice_path_timeout_and_replacement_do_not_replay() {
    let (s, mut link, _, mut work) = world(Service::Output);
    let mut q = Boot::new(
        Model::new(ModelConfig {
            latency: 3,
            ..ModelConfig::new(Service::Output)
        }),
        7,
    );
    let mut c = link.bind(&mut q, &mut work).unwrap();
    assert!(
        s.run_within(us(1), c.gate(&s, Gate::VoiceCca, true))
            .is_none()
    );
    assert!(q.port.paths.enabled(Gate::VoiceCca));
    let mut c = link.bind(&mut q, &mut work).unwrap();
    let reply = s.run(c.wait_reply(&s)).unwrap();
    assert_eq!(reply.header.id, o::VOICE_CCA_START.id);
    assert_eq!(q.port.history.len(), 1);
    let mut c = link.bind(&mut q, &mut work).unwrap();
    assert!(
        s.run_within(us(1), c.gate(&s, Gate::VoiceCca, false))
            .is_none()
    );
    let pending = link.pending();
    assert!(matches!(pending, Some(Pending::Waiting(_))));
    let mut fresh = Boot::new(Model::new(ModelConfig::new(Service::Output)), 8);
    assert!(matches!(link.bind(&mut fresh, &mut work), Err(Error::Gone)));
    assert_eq!(link.pending(), pending);
    assert_eq!(fresh.port.history.len(), 0);
    link.after_reset(fresh.generation).unwrap();
    fresh.port.inject(Inject::Status(-5));
    let mut c = link.bind(&mut fresh, &mut work).unwrap();
    assert_eq!(
        s.run(c.gate(&s, Gate::VoipCca, true)),
        Err(Error::Device(Fault::Status(-5)))
    );
    assert!(!fresh.port.paths.enabled(Gate::VoipCca));
    assert_eq!(fresh.port.history.len(), 1);
}

proptest! {
    #[test]
    fn source_gain_encoding_has_signed_little_endian_width(cb in -2600i32..2600){
        for (path,expected)in [(SourceGain::ChrePdm,346),(SourceGain::ChreAec,347),(SourceGain::HdMic,364)]{
            match path.encode(cb){
                Ok((cmd,b))=>{
                    prop_assert!((-1280..=1280).contains(&cb));
                    prop_assert_eq!(cmd.id,expected);
                    prop_assert_eq!(i32::from_le_bytes(b),cb);
                }
                Err(_)=>prop_assert!(!(-1280..=1280).contains(&cb)),
            }
        }
    }
}
