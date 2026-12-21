//! Online CSPL updates and acknowledged HALO controls.
mod common;
use cirrus_dsp::{Algorithm, Directory, Firmware, Register, Space};
use common::{Port, World, bring_up, profile, reg, register};
use core::task::{Context, Waker};
use cs35l41::{
    Controller, Error, Fault, Invalid, Output, State, Wait,
    dsp::Control,
    regs,
    update::{CSPL, Parameters, Progress},
};
use cs35l41_model::LEVEL;
use hw::time::{ms, us};

fn loaded<'a>(
    fw: Firmware<'_>,
    storage: &'a mut [Algorithm; 1],
) -> (World, Port, Controller, Directory<'a>) {
    let (s, mut io, mut c) = bring_up();
    let dir = s.run(c.boot_dsp(&mut io, &s, fw, &[], storage)).unwrap();
    (s, io, c, dir)
}
fn event(firmware: Firmware<'_>) -> Control<'_> {
    Control {
        firmware,
        algorithm: CSPL,
        space: Space::X,
        name: b"NOTIFY",
    }
}
fn count(s: &World, reg: Register) -> usize {
    s.with_device(|d, _| {
        d.device
            .mem
            .writes
            .iter()
            .filter(|(r, _)| *r == reg)
            .count()
    })
}
fn cancel(f: impl Future) {
    let mut f = core::pin::pin!(f);
    assert!(
        f.as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_pending()
    );
}

#[test]
fn signed_text_binary_and_native_words_are_identical() {
    let mut binary = [0; 16];
    let mut words = [0; 16];
    let a = Parameters::text(" 4, +1, -2147483648 , 2147483647\r\n", &mut binary).unwrap();
    let b = Parameters::encode(&[1, i32::MIN, i32::MAX], &mut words).unwrap();
    assert_eq!(a, b);
    assert_eq!(
        a.bytes(),
        [0, 0, 0, 4, 0, 0, 0, 1, 128, 0, 0, 0, 127, 255, 255, 255]
    );
    assert_eq!(Parameters::parse(a.bytes()), Ok(a));
}
#[test]
fn malformed_parameter_sets_leave_the_buffer_untouched() {
    let mut bytes = [0xa5; 16];
    for input in [
        "",
        "1",
        "-2,4",
        "2",
        "2,",
        "2,1,",
        "2,2147483648",
        "2,-2147483649",
        "3,1,2,3",
        "2,1 2",
        "3,0,",
        "5,0,1,2,3",
    ] {
        assert_eq!(
            Parameters::text(input, &mut bytes),
            Err(Error::Invalid(Invalid::Parameters))
        );
        assert_eq!(bytes, [0xa5; 16]);
    }
    assert!(Parameters::encode(&[], &mut bytes).is_err());
    assert!(Parameters::encode(&[0; 4], &mut bytes).is_err());
    assert_eq!(bytes, [0xa5; 16]);
    for malformed in [&[][..], &[0, 0, 0, 1], &[0, 0, 0, 2, 0, 0, 0], &[0xff; 8]] {
        assert!(Parameters::parse(malformed).is_err());
    }
}

#[test]
fn quick_then_slow_ack_and_host_cleanup() {
    let data = profile(false);
    let fw = Firmware::parse(&data).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, mut io, mut c, dir) = loaded(fw, &mut storage);
    let control = register(Space::X, 5);
    let a = register(Space::Y, 0);
    let b = register(Space::X, 6);
    s.with_device(|d, _| {
        d.device.acknowledge(control, 11);
        d.device.acknowledge(a, 0);
        d.device.acknowledge(b, 1);
    });
    let start = s.now();
    s.run(c.acknowledge(&mut io, &s, dir, event(fw), 0x12_3456))
        .unwrap();
    assert_eq!(s.now() - start, ms(30));
    assert_eq!(reg(&s, control), 0);
    assert_eq!(count(&s, control), 1);
    s.run(c.unload_dsp(&mut io, &s, dir, fw)).unwrap();
    assert_eq!(s.now() - start, ms(33));
    assert_eq!(c.firmware(), None);
    assert_eq!(c.state(), State::Configured);
    assert_eq!(count(&s, a), 1);
    assert_eq!(count(&s, b), 1);
    assert_eq!(reg(&s, regs::DSP1_CCM_CORE_CTRL) & 1, 0);
}

#[test]
fn metadata_errors_precede_the_first_host_event() {
    let bytes = profile(true);
    let fw = Firmware::parse(&bytes).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, mut io, mut c, dir) = loaded(fw, &mut storage);
    for value in [0, 0x0100_0000] {
        assert_eq!(
            s.run(c.acknowledge(&mut io, &s, dir, event(fw), value)),
            Err(Error::Invalid(Invalid::Control))
        );
    }
    let shutdown = Control {
        name: b"SHUTDOWN",
        ..event(fw)
    };
    assert_eq!(
        s.run(c.acknowledge(&mut io, &s, dir, shutdown, 1)),
        Err(Error::Invalid(Invalid::Control))
    );
    assert_eq!(
        s.run(c.write_control(&mut io, &s, dir, event(fw), &[1; 4])),
        Err(Error::Invalid(Invalid::Control))
    );
    assert_eq!(
        s.run(c.unload_dsp(&mut io, &s, dir, fw)),
        Err(Error::Invalid(Invalid::Control))
    );
    assert_eq!(count(&s, register(Space::Y, 0)), 0);
    assert_eq!(count(&s, register(Space::X, 5)), 0);
    assert_eq!(c.state(), State::Configured);
}

#[test]
fn event_completion_survives_timeout_and_cancellation_without_replay() {
    let data = profile(false);
    let fw = Firmware::parse(&data).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, mut io, mut c, dir) = loaded(fw, &mut storage);
    let control = register(Space::X, 5);
    cancel(c.acknowledge(&mut io, &s, dir, event(fw), 42));
    assert_eq!(c.update_progress(), Progress::Control);
    assert_eq!(reg(&s, control), 42);
    let t = s.now();
    let r = s.run(c.finish_update(&mut io, &s));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Control,
            ..
        })
    ));
    assert_eq!(s.now() - t, ms(100));
    assert_eq!(
        s.run(c.acknowledge(&mut io, &s, dir, event(fw), 42)),
        Err(Error::Invalid(Invalid::Updating))
    );
    assert_eq!(
        s.run(c.hibernate(&mut io, &s)),
        Err(Error::Invalid(Invalid::Updating))
    );
    assert_eq!(
        s.run(c.play(&mut io, &s, Output::Protected, LEVEL)),
        Err(Error::Invalid(Invalid::Updating))
    );
    s.with_device(|d, _| d.device.mem.set(control, 0));
    s.run(c.finish_update(&mut io, &s)).unwrap();
    assert_eq!(c.update_progress(), Progress::Idle);
    assert_eq!(count(&s, control), 1);
}

#[test]
fn live_switch_checks_buffer_size_and_completes_without_muting() {
    let data = profile(false);
    let fw = Firmware::parse(&data).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, mut io, mut c, dir) = loaded(fw, &mut storage);
    let command = register(Space::X, 3);
    let state = register(Space::X, 4);
    let regs = register(Space::Y, 2);
    s.with_device(|d, _| d.device.fast_switch(command, state, 3, false));
    let too_many = [0; 8];
    let mut out = [0; 36];
    let params = Parameters::encode(&too_many, &mut out).unwrap();
    assert_eq!(
        s.run(c.fast_switch(&mut io, &s, dir, fw, params)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.play(&mut io, &s, Output::Protected, LEVEL))
        .unwrap();
    assert_eq!(
        s.run(c.fast_switch(&mut io, &s, dir, fw, params)),
        Err(Error::Invalid(Invalid::Control))
    );
    assert_eq!(count(&s, regs), 0);
    let params = Parameters::text("3,123,-1", &mut out).unwrap();
    let dropped = regs.at(1, 4);
    s.with_device(|d, _| d.device.inject(cs35l41_model::Fault::Drop(dropped)));
    assert_eq!(
        s.run(c.fast_switch(&mut io, &s, dir, fw, params)),
        Err(Error::Device(Fault::Readback(dropped.offset)))
    );
    assert_eq!(count(&s, command), 0);
    assert_eq!(c.update_progress(), Progress::Idle);
    let t = s.now();
    s.run(c.fast_switch(&mut io, &s, dir, fw, params)).unwrap();
    assert_eq!(s.now() - t, us(300));
    assert_eq!(reg(&s, regs), 3);
    assert_eq!(reg(&s, regs.at(1, 4)), 123);
    assert_eq!(reg(&s, regs.at(2, 4)), u32::MAX);
    assert_eq!(reg(&s, command), 8);
    assert_eq!(count(&s, command), 1);
    assert_eq!(c.update_progress(), Progress::Idle);
    assert!(s.with_device(|d, _| d.device.audible()));
}
#[test]
fn missed_switch_deadline_can_be_resumed_without_resubmission() {
    let data = profile(false);
    let fw = Firmware::parse(&data).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, mut io, mut c, dir) = loaded(fw, &mut storage);
    let command = register(Space::X, 3);
    let status = register(Space::X, 4);
    s.with_device(|d, _| d.device.fast_switch(command, status, 6, false));
    let mut out = [0; 8];
    let params = Parameters::encode(&[3], &mut out).unwrap();
    s.run(c.play(&mut io, &s, Output::Protected, LEVEL))
        .unwrap();
    let t = s.now();
    let r = s.run(c.fast_switch(&mut io, &s, dir, fw, params));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Switch,
            ..
        })
    ));
    assert_eq!(s.now() - t, us(400));
    assert_eq!(c.update_progress(), Progress::Switch);
    assert_eq!(
        s.run(c.fast_switch(&mut io, &s, dir, fw, params)),
        Err(Error::Invalid(Invalid::Updating))
    );
    s.run(c.finish_update(&mut io, &s)).unwrap();
    assert_eq!(count(&s, command), 1);
}
#[test]
fn rejected_update_requires_fresh_firmware() {
    let data = profile(false);
    let fw = Firmware::parse(&data).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, mut io, mut c, dir) = loaded(fw, &mut storage);
    s.with_device(|d, _| {
        d.device
            .fast_switch(register(Space::X, 3), register(Space::X, 4), 0, true);
    });
    let mut out = [0; 8];
    let params = Parameters::encode(&[3], &mut out).unwrap();
    s.run(c.play(&mut io, &s, Output::Protected, LEVEL))
        .unwrap();
    assert_eq!(
        s.run(c.fast_switch(&mut io, &s, dir, fw, params)),
        Err(Error::Device(Fault::Tuning))
    );
    assert_eq!(c.update_progress(), Progress::Uncertain);
    assert!(!s.with_device(|d, _| d.device.audible()));
    s.run(c.mute(&mut io, &s, true)).unwrap();
    assert!(s.run(c.mute(&mut io, &s, false)).is_err());
    s.run(c.stop(&mut io, &s)).unwrap();
    s.run(c.boot_dsp(&mut io, &s, fw, &[], &mut storage))
        .unwrap();
    assert_eq!(c.update_progress(), Progress::Idle);
}

#[test]
fn cancellation_during_publication_cannot_be_mistaken_for_ack() {
    let data = profile(false);
    let fw = Firmware::parse(&data).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let (s, io, mut c, dir) = loaded(fw, &mut storage);
    let mut held = cirrus_dsp_model::PauseAfter::write(io, 1);
    cancel(c.acknowledge(&mut held, &s, dir, event(fw), 5));
    let mut io = held.into_inner();
    assert_eq!(c.update_progress(), Progress::Uncertain);
    assert!(s.run(c.finish_update(&mut io, &s)).is_err());
    assert!(
        s.run(c.acknowledge(&mut io, &s, dir, event(fw), 5))
            .is_err()
    );
    assert_eq!(count(&s, register(Space::X, 5)), 1);
    s.run(c.shutdown(&mut io, &s)).unwrap();
    assert_eq!(c.update_progress(), Progress::Idle);
}
