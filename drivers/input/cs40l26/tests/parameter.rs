//! Typed ASP word controls, live readback and B2 stream ownership.
mod common;
use cirrus_dsp::Algorithm;
use common::{Files, config, inject, input, reg, set};
use cs40l26::{
    Controller, Error, Fault, I2cPort, Invalid, State,
    asp::{Audio, Parameter as P, Path, Stream},
    regs,
};
use cs40l26_model::{
    CLIENT, Fault as Inject, ModelConfig, STREAM, bus,
    image::{A2H, EXT, ROOT, x},
};

const BAD: Error = Error::Invalid(Invalid::Control);
const BUSY: Error = Error::Invalid(Invalid::State);
const STREAM_A2H: Stream = Stream {
    path: Path::AudioHaptics(Audio { level: 1, delay: 0 }),
    attenuation: Some(3),
    ..STREAM
};

#[test]
fn mixer_limits_and_word_addresses() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    s.run(c.start_stream(&mut io, &s, STREAM_A2H, |_| {}))
        .unwrap();
    let mask = 0x005a_3406;
    set(&s, x(EXT, 2), mask);
    for (param, register, lo, hi) in [
        (P::Svc, x(EXT, 2), 0, 1),
        (P::Invert, x(EXT, 0), 0, 1),
        (P::BoostDelay, x(EXT, 3), 0, 0x0080_0000),
        (P::Attenuation, x(ROOT, 3), 0, 0x001f_ffff),
        (P::Level, x(A2H, 1), 1, 0x007f_ffff),
        (P::Delay, x(A2H, 2), 0, 400),
    ] {
        assert_eq!(param.bounds(), (lo, hi));
        let before = s.records().len();
        for value in [lo.wrapping_sub(1), hi + 1] {
            assert_eq!(
                s.run(c.set_stream_parameter(&mut io, &s, param, value)),
                Err(BAD)
            );
        }
        assert_eq!(before, s.records().len());
        for value in [hi, lo, lo] {
            s.run(c.set_stream_parameter(&mut io, &s, param, value))
                .unwrap();
            assert_eq!(s.run(c.stream_parameter(&mut io, &s, param)), Ok(value));
            assert_eq!(
                reg(&s, register),
                if param == P::Svc { mask | value } else { value }
            );
        }
    }
    s.run(c.stop_stream(&mut io, &s)).unwrap();
    let muted = Stream {
        path: Path::AudioHaptics(Audio { level: 0, delay: 0 }),
        ..STREAM_A2H
    };
    assert_eq!(
        s.run(c.start_stream(&mut io, &s, muted, |_| {})),
        Err(Error::Invalid(Invalid::Stream))
    );
    assert_eq!(c.state(), State::Ready);
}

#[test]
fn b2_relocated_extension_and_temporary_flags() {
    let mut f = Files::new(Algorithm {
        version: 0x000a_0010,
        ..ROOT
    });
    let (s, mut io, mut c) = f.run_with(ModelConfig {
        device: 0x0040_a270,
        revision: 0xb2,
    });
    s.run(c.set_stream_parameter(&mut io, &s, P::Invert, 1))
        .unwrap();
    s.run(c.set_stream_parameter(&mut io, &s, P::BoostDelay, 46))
        .unwrap();
    assert_eq!(reg(&s, x(ROOT, 4)), 1);
    assert_eq!(reg(&s, x(ROOT, 6)), 46);
    for old in [4, 0, 1, 5] {
        let flags = x(ROOT, 2);
        set(&s, flags, old | 0x28);
        s.run(c.start_stream(&mut io, &s, STREAM, |_| {})).unwrap();
        let active = if old & 1 == 0 { 5 } else { old };
        assert_eq!(reg(&s, flags), active | 0x28);
        assert_eq!(s.run(c.stream_parameter(&mut io, &s, P::Svc)), Ok(1));
        assert_eq!(
            s.run(c.set_stream_parameter(&mut io, &s, P::Svc, 0)),
            Err(BUSY)
        );
        set(&s, flags, active | 0x70);
        s.run(c.stop_stream(&mut io, &s)).unwrap();
        assert_eq!(reg(&s, flags), old | 0x70);
    }
    s.run(c.set_stream_parameter(&mut io, &s, P::Svc, 0))
        .unwrap();
    assert_eq!(reg(&s, x(ROOT, 2)), 0x74);
}
#[test]
fn monitor_is_live_and_overflow_is_distinct_from_removal() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    inject(
        &s,
        Inject::Monitor {
            raw: 0xffff_1234,
            overflow: false,
        },
    );
    assert_eq!(s.run(c.voltage_monitor(&mut io, &s)), Ok(0x00ff_1234));
    inject(
        &s,
        Inject::Monitor {
            raw: 0,
            overflow: true,
        },
    );
    assert_eq!(
        s.run(c.voltage_monitor(&mut io, &s)),
        Err(Error::Device(Fault::Monitor))
    );
    set(&s, regs::SPKMON_VMON_DEC_OUT_DATA, u32::MAX);
    assert_eq!(s.run(c.voltage_monitor(&mut io, &s)), Err(Error::Gone));
    s.run(c.suspend(&mut io, &s)).unwrap();
    let before = s.records().len();
    assert_eq!(s.run(c.voltage_monitor(&mut io, &s)), Err(BUSY));
    assert_eq!(s.run(c.stream_parameter(&mut io, &s, P::Invert)), Err(BUSY));
    assert_eq!(
        s.run(c.set_stream_parameter(&mut io, &s, P::Invert, 0)),
        Err(BUSY)
    );
    assert_eq!(before, s.records().len());
}
#[test]
fn live_readback_recovers_a_dropped_write() {
    let mut f = Files::app();
    let (s, mut io, mut c) = f.run();
    let level = x(A2H, 1);
    s.run(c.start_stream(&mut io, &s, STREAM_A2H, |_| {}))
        .unwrap();
    inject(&s, Inject::Drop(level));
    assert_eq!(
        s.run(c.set_stream_parameter(&mut io, &s, P::Level, 3)),
        Err(Error::Device(Fault::Readback(level.offset)))
    );
    assert_eq!(s.run(c.stream_parameter(&mut io, &s, P::Level)), Ok(1));
    s.run(c.set_stream_parameter(&mut io, &s, P::Level, 3))
        .unwrap();
    assert_eq!(s.run(c.stream_parameter(&mut io, &s, P::Level)), Ok(3));
    s.run(c.stop_stream(&mut io, &s)).unwrap();
}
#[test]
fn cancellation_samples_the_effect_of_each_i2c_transfer() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut adapter = bus();
    let mut c = Controller::new(config()).unwrap();
    let mut frame = [0; 68];
    let mut f = Files::app();
    {
        let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
        s.run(c.start(&mut io, &s)).unwrap();
        s.run(c.boot(
            &mut io,
            &s,
            input(&f.bytes),
            &mut f.algorithms,
            &mut [0; 512],
        ))
        .unwrap();
        s.run(c.start_stream(&mut io, &s, STREAM_A2H, |_| {}))
            .unwrap();
    }
    for transfer in 1..=3 {
        let old = transfer as u32;
        let next = old + 1;
        let mut fault = i2c_model::PauseAfter::new(adapter, transfer);
        let mut io = I2cPort::new(&mut fault, CLIENT, &mut frame).unwrap();
        assert!(
            hw::exec::step(core::pin::pin!(c.set_stream_parameter(
                &mut io,
                &s,
                P::Level,
                next
            )))
            .is_pending()
        );
        assert_eq!(c.state(), State::Streaming);
        assert_eq!(
            s.run(c.stream_parameter(&mut io, &s, P::Level)),
            Ok(if transfer == 1 { old } else { next })
        );
        s.run(c.set_stream_parameter(&mut io, &s, P::Level, next))
            .unwrap();
        adapter = fault.into_inner();
    }
    let mut io = I2cPort::new(&mut adapter, CLIENT, &mut frame).unwrap();
    s.run(c.stop_stream(&mut io, &s)).unwrap();
}
