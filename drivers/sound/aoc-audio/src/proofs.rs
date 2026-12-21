//! Audio protocol and ring accounting invariants.
use crate::{
    Buffer, Command, Direction, Format, Sample, Service,
    data::remote,
    wire::{Entrypoint, Mode, Pdm},
};
use ipc::Occupancy;

#[kani::proof]
fn command_service() {
    let id: u16 = kani::any();
    let service = if kani::any() {
        Service::Input
    } else {
        Service::Output
    };
    if let Some(cmd) = Command::lookup(service, id) {
        assert_eq!(cmd.service, service);
        assert_eq!(cmd.id, id);
        assert!(cmd.size <= 494);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn ordered_mics() {
    let slots: [Option<u8>; 4] = kani::any();
    if let Ok((mask, ids)) = (Pdm { interleave: slots }).encode() {
        assert!(mask < 16);
        let mut seen = 0;
        for j in 0..4 {
            if let Some(id) = slots[j] {
                assert!(id < 4 && ids[j] == id);
                assert_eq!(seen & (1 << id), 0);
                seen |= 1 << id;
            } else {
                assert_eq!(ids[j], 255);
            }
        }
        assert_eq!(seen, mask);
    }
}
#[kani::proof]
fn ring_cursor() {
    let local: u64 = kani::any();
    let cap = usize::from(kani::any::<u16>());
    let writable = usize::from(kani::any::<u16>());
    let readable = usize::from(kani::any::<u16>());
    let o = Occupancy {
        readable,
        writable,
        lost: kani::any(),
    };
    if let Ok(p) = remote(Direction::Playback, local, cap, o) {
        assert!(p <= local && writable <= cap);
        assert_eq!(local - p, (cap - writable) as u64);
    }
    if let Ok(p) = remote(Direction::Capture, local, cap, o) {
        assert!(local <= p && readable <= cap && o.lost == 0);
        assert_eq!(p - local, readable as u64);
    }
}
#[kani::proof]
fn ring_geometry() {
    let b = Buffer {
        bytes: u32::from(kani::any::<u16>()),
        period: u32::from(kani::any::<u8>()),
    };
    let frame = u16::from(kani::any::<u8>());
    if b.valid(frame) {
        assert!(frame != 0 && b.period >= u32::from(frame) && b.bytes >= b.period);
        assert!(b.bytes % b.period == 0 && b.period % u32::from(frame) == 0);
    }
}
#[kani::proof]
fn service_descriptor() {
    let f = Format {
        channels: kani::any(),
        sample: Sample::I24,
        rate_hz: 48_000,
    };
    let e = Entrypoint {
        channel: kani::any(),
        mode: Mode::Playback,
        format: f,
        watermark: kani::any(),
        buffer: Buffer {
            bytes: kani::any(),
            period: kani::any(),
        },
    };
    if let Ok(b) = e.descriptor() {
        assert!(f.channels > 0 && f.frame_bytes() == u16::from(f.channels) * 4);
        assert_eq!(b[..4], [0; 4]);
        assert_eq!(b[4..8], e.watermark.to_le_bytes());
        assert_eq!(b[8..12], [0; 4]);
        assert_eq!(b[12..], [f.channels, 2, 5, 1, 0, e.channel, 1, 0]);
        assert_eq!(f.metadata(true).is_ok(), f.channels <= 4);
    }
}

#[kani::proof]
fn detector_event() {
    use crate::detector::Engine;
    let id: u16 = kani::any();
    if let Some(engine) = Engine::detected(id) {
        let cmd = engine.event();
        assert_eq!(cmd.id, id);
        assert_eq!(cmd.service, Service::Input);
        assert_eq!(cmd.size, 32);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn hotword_selectors() {
    let rates: [u8; 2] = kani::any();
    let bits: u8 = kani::any();
    let layout: [u8; 2] = kani::any();
    if let Ok(source) = crate::detector::Source::decode(rates, bits, layout, kani::any()) {
        assert!(bits <= 3 && source.output.channels > 0 && source.output.channels <= 6);
        assert_eq!(source.output.channels, layout[0]);
        assert_eq!(crate::wire::rate(source.input_hz), Some(rates[0]));
        assert_eq!(crate::wire::rate(source.output.rate_hz), Some(rates[1]));
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn serial_clock_and_slots() {
    use crate::serial::{Backend, Base, Clock, Port, Protocol, Slots};
    let indices: [u8; 2] = kani::any();
    let count: u8 = kani::any();
    let port = Port {
        protocol: Protocol::DspA(Slots { count, width: 32 }),
        provider: true,
        invert_bit: false,
        invert_frame: false,
    };
    let backend = Backend {
        rate_hz: 48_000,
        width: 32,
        slots: &indices,
    };
    if let Ok(ep) = port.endpoint(Some(backend), None) {
        assert!(count <= 8 && indices[0] < count && indices[1] < count && indices[0] != indices[1]);
        assert_eq!(ep.tx, (1 << indices[0]) | (1 << indices[1]));
        assert_eq!(ep.frame.bclk(), 48_000 * 32 * u32::from(count));
        let clk = Clock {
            base: Base::Frame,
            input: 256,
            output: 512,
        };
        assert_eq!(clk.codec(ep.frame).unwrap(), 12_288_000);
    }
}
#[kani::proof]
fn pll_overflow() {
    use crate::serial::{Base, Clock};
    let frame = serial_audio::Frame::new(serial_audio::Timing::I2S, 48_000, 2, 16).unwrap();
    let mult: u32 = kani::any();
    let clk = Clock {
        base: Base::Bit,
        input: 1,
        output: mult,
    };
    let result = clk.pll(frame);
    assert_eq!(result.is_ok(), mult != 0 && mult <= u32::MAX / 1_536_000);
    if let Ok(freq) = result {
        assert_eq!(freq.output, 1_536_000 * mult)
    }
}

#[kani::proof]
fn digital_source_gain_bounds() {
    use crate::mixer::SourceGain;
    let cb: i32 = kani::any();
    let source = match kani::any::<u8>() {
        0 => SourceGain::ChrePdm,
        1 => SourceGain::ChreAec,
        _ => SourceGain::HdMic,
    };
    match source.encode(cb) {
        Ok((cmd, raw)) => {
            assert_eq!(cmd.service, Service::Input);
            assert_eq!(cmd.size, 4);
            assert_eq!(i32::from_le_bytes(raw), cb);
            assert!(cb >= -1280 && cb <= 1280);
        }
        Err(_) => assert!(cb < -1280 || cb > 1280),
    }
}
#[kani::proof]
fn independent_gates() {
    use crate::mixer::Gate;
    let gate = match kani::any::<u8>() {
        0 => Gate::UsbPlayback,
        1 => Gate::UsbCapture,
        2 => Gate::DirectUltrasonic,
        3 => Gate::SpeakerAec,
        4 => Gate::VoiceCca,
        5 => Gate::VoipCca,
        6 => Gate::BluetoothCapture,
        7 => Gate::BluetoothDecoder,
        8 => Gate::MicCompensation,
        9 => Gate::WindNoiseReduction,
        10 => Gate::SpatialCapture,
        _ => Gate::InCallSelect,
    };
    let on = gate.command(true);
    let off = gate.command(false);
    assert_eq!(on.service, off.service);
    assert_eq!(on.size, 0);
    assert_eq!(off.size, 0);
    assert_ne!(on.id, off.id);
    assert!((gate as u8) < 16);
}
