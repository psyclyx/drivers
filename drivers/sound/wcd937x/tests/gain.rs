//! Live analog controls, failed writes and dual-edge protection.
mod common;
use common::{Plan, capture, playback, rx, started, target};
use soundwire::Direction;
use wcd937x::{
    Ear, EarSource, Error, Events, Fault, Invalid, Output, Power, Protection, State, Variant,
    regs as r,
};
use wcd937x_model::Fault::Drop;

#[test]
fn stereo_and_adc_controls_preserve_unrelated_fields() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    let path = playback();
    let out = Plan::new(Direction::Playback, path.signals().unwrap());
    let input = capture();
    let routes = Plan::new(Direction::Capture, input.signals(Variant::Wcd9375).unwrap());
    s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()))
        .unwrap();
    s.run(c.record(&mut tx, &s, input, routes.routes()))
        .unwrap();
    let rx_commands = rx.commands.len();
    let tx_commands = tx.commands.len();
    assert_eq!(
        s.run(c.adc_gain(&mut tx, &s, 1, 0)),
        Err(Invalid::State.into())
    );
    for invalid in [0, 4, 255] {
        assert_eq!(
            s.run(c.adc_gain(&mut tx, &s, invalid, 1)),
            Err(Invalid::Inputs.into())
        );
    }
    assert_eq!(
        s.run(c.adc_gain(&mut tx, &s, 2, 21)),
        Err(Invalid::Gain.into())
    );
    assert_eq!(
        s.run(c.adc_power(&mut tx, &s, 2, Power::L1)),
        Err(Invalid::Inputs.into())
    );
    assert_eq!(
        s.run(c.output_gain(&mut tx, &rx, &s, Output::Left, 21)),
        Err(Invalid::Gain.into())
    );
    assert_eq!(
        s.run(c.output_gain(&mut tx, &rx, &s, Output::Ear, 10)),
        Err(Invalid::State.into())
    );
    assert_eq!(tx.commands.len(), tx_commands);

    for n in 0..=20 {
        for (channel, reg) in [(Output::Left, r::HPH_L_EN), (Output::Right, r::HPH_R_EN)] {
            let prior = target(&mut tx).value(reg);
            s.run(c.output_gain(&mut tx, &rx, &s, channel, n)).unwrap();
            assert_eq!(target(&mut tx).value(reg), (prior & !0x1f) | (20 - n));
        }
        for (adc, reg) in [(2, r::ANA_TX_CH2), (3, r::ANA_TX_CH3)] {
            let prior = target(&mut tx).value(reg);
            s.run(c.adc_gain(&mut tx, &s, adc, n)).unwrap();
            assert_eq!(target(&mut tx).value(reg), (prior & !0x1f) | n);
        }
    }
    for p in [Power::L0, Power::L1, Power::L2, Power::L3] {
        s.run(c.adc_power(&mut tx, &s, 3, p)).unwrap();
        assert_eq!(
            target(&mut tx).value(r::ANA_TX_CH3) & 0x7f,
            ((p as u8) << 5) | 0x14
        );
    }
    assert_eq!(c.playback().unwrap().left.unwrap().gain, 20);
    assert_eq!(c.playback().unwrap().right.unwrap().gain, 20);
    assert_eq!(c.capture().unwrap().gain, [input.gain[0], 20, 20]);
    assert_eq!(c.capture().unwrap().power, [Power::L0, Power::L3]);
    assert_eq!(rx.commands.len(), rx_commands);
}
#[test]
fn independent_ear_gain_excludes_companding() {
    for compander in [false, true] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let mut path = playback();
        path.left = None;
        path.right = None;
        path.ear = Some(Ear {
            source: EarSource::Left,
            gain: 10,
            compander,
        });
        let out = Plan::new(Direction::Playback, path.signals().unwrap());
        s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()))
            .unwrap();
        let tx_count = tx.commands.len();
        assert_eq!(
            s.run(c.output_gain(&mut tx, &rx, &s, Output::Ear, 17)),
            Err(Invalid::Gain.into())
        );
        for n in 0..=16 {
            let result = s.run(c.output_gain(&mut tx, &rx, &s, Output::Ear, n));
            if compander {
                assert_eq!(result, Err(Invalid::Busy.into()));
                assert_eq!(tx.commands.len(), tx_count);
            } else {
                result.unwrap();
                assert_eq!(
                    target(&mut tx).value(r::ANA_EAR_COMPANDER_CTL) & 0xfc,
                    0x80 | (n << 2)
                );
                assert_eq!(c.playback().unwrap().ear.unwrap().gain, n);
            }
        }
    }
}
#[test]
fn output_gain_checks_both_assignments_before_writing() {
    for receive in [true, false] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let path = playback();
        let out = Plan::new(Direction::Playback, path.signals().unwrap());
        s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()))
            .unwrap();
        let before = tx.commands.len();
        if receive {
            rx.generation = Some(0);
        } else {
            tx.generation = Some(0);
        }
        assert_eq!(
            s.run(c.output_gain(&mut tx, &rx, &s, Output::Right, 9)),
            Err(Error::Gone)
        );
        assert_eq!(tx.commands.len(), before);
        assert_eq!(c.state(), State::Failed);
    }
}
#[test]
fn rejected_analog_change_never_commits_the_new_level() {
    for reg in [r::HPH_L_EN, r::ANA_TX_CH3] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let path = playback();
        let out = Plan::new(Direction::Playback, path.signals().unwrap());
        let mut input = capture();
        input.analog = 5;
        let routes = Plan::new(Direction::Capture, input.signals(Variant::Wcd9375).unwrap());
        s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()))
            .unwrap();
        s.run(c.record(&mut tx, &s, input, routes.routes()))
            .unwrap();
        s.run(c.adc_power(&mut tx, &s, 1, Power::L1)).unwrap();
        s.run(c.adc_gain(&mut tx, &s, 1, 7)).unwrap();
        assert_eq!(target(&mut tx).value(r::ANA_TX_CH1) & 0x7f, 0x27);
        let old = c.capture();
        target(&mut tx).inject(Some(Drop(reg.offset)));
        let result = if reg.offset == r::HPH_L_EN.offset {
            s.run(c.output_gain(&mut tx, &rx, &s, Output::Left, 2))
        } else {
            s.run(c.adc_gain(&mut tx, &s, 3, 2))
        };
        assert_eq!(result, Err(Error::Device(Fault::Readback(reg.offset))));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.capture(), old);
        assert_eq!(c.playback(), Some(path));
        if reg.offset == r::HPH_L_EN.offset {
            assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
        }
    }
}
#[test]
fn lost_pa_enable_and_watchdog_gate_stop_all_active_outputs() {
    for reg in [r::ANA_HPH, r::AUX_AUXPA, r::DIGITAL_PDM_WD_CTL0] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let mut path = playback();
        path.aux = true;
        let out = Plan::new(Direction::Playback, path.signals().unwrap());
        target(&mut tx).inject(Some(Drop(reg.offset)));
        let result = s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()));
        assert_eq!(result, Err(Error::Device(Fault::Readback(reg.offset))));
        assert_eq!(c.state(), State::Failed);
        assert!(c.playback().is_none());
        assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
        assert_eq!(target(&mut tx).value(r::AUX_AUXPA) & 0x80, 0);
    }
}
#[test]
fn stuck_headphone_gate_does_not_skip_auxiliary_shutdown() {
    let (s, mut c, mut tx) = started();
    let mut rx = rx();
    let mut path = playback();
    path.aux = true;
    let out = Plan::new(Direction::Playback, path.signals().unwrap());
    s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()))
        .unwrap();
    let off = r::ANA_HPH.offset;
    target(&mut tx).inject(Some(Drop(off)));
    assert_eq!(
        s.run(c.emergency_stop(&mut tx, &s)),
        Err(Error::Device(Fault::Readback(off)))
    );
    assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0xc0);
    assert_eq!(target(&mut tx).value(r::AUX_AUXPA) & 0x80, 0);
    assert_eq!(c.state(), State::Failed);
    target(&mut tx).inject(None);
    s.run(c.emergency_stop(&mut tx, &s)).unwrap();
    assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
}
#[test]
fn stale_high_and_stale_low_both_fail_to_rearm() {
    for high in [false, true] {
        let (s, mut c, mut tx) = started();
        let mut rx = rx();
        let path = playback();
        let out = Plan::new(Direction::Playback, path.signals().unwrap());
        s.run(c.play(&mut tx, &mut rx, &s, path, out.routes()))
            .unwrap();
        if high {
            target(&mut tx).raise(Events::LEFT_OCP);
            let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
            assert_eq!(
                s.run(c.protect(&mut tx, &s, irq)),
                Ok(Protection::Rearmed(Events::LEFT_OCP))
            );
        }
        assert_eq!(target(&mut tx).value(r::HPH_OCP_CTL) & 0x10 != 0, high);
        target(&mut tx).inject(Some(Drop(r::HPH_OCP_CTL.offset)));
        target(&mut tx).raise(Events::RIGHT_OCP);
        let irq = s.run(c.interrupts(&mut tx, &s)).unwrap();
        assert_eq!(
            s.run(c.protect(&mut tx, &s, irq)),
            Ok(Protection::Stopped(Events::RIGHT_OCP))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(target(&mut tx).value(r::ANA_HPH) & 0xc0, 0);
    }
}
