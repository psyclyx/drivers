//! Minimum write spacing survives cancellation and adapter recovery.
use core::{pin::pin, time::Duration};
use hw::{exec::step, time::us};
use i2c_model::{PauseAfter, SimI2c};
use s2mpg14::{
    Chip, Controller, State, Timeouts,
    bank::METER,
    ntc::{Frequency, Thermistors},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

const STEP: Duration = us(180);
const ENABLE: Duration = us(52_000);
const RESET: Duration = us(18);
const SENSORS: Thermistors = Thermistors {
    enabled: 0x24,
    rate: Frequency::Hz5,
    coefficients: [0x32; 8],
};
type Fixture = (Sim<FlatRegs>, SimI2c, Controller);

fn setup(chip: Chip) -> Fixture {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(chip));
    let mut cfg = config(chip);
    cfg.timeouts = Timeouts {
        ntc_step: STEP,
        ntc_enable: ENABLE,
        meter_reset: RESET,
        ..cfg.timeouts
    };
    let mut p = Controller::new(cfg);
    h.run(p.start(&mut b, &h)).unwrap();
    let meter = bank(&mut b.bus, METER);
    meter.reg[8] = 0x13;
    meter.reg[12] = 0x8a;
    meter.reg[0x29..0x31].fill(0x11);
    (h, b, p)
}

fn interrupted(stage: usize, reply: bool) -> Fixture {
    let (h, mut b, mut p) = setup(Chip::S2mpg15);
    // Capture, bypass filters, disable channels, reset, then enable.
    let nth = if reply { 0 } else { [4, 6, 8, 9][stage] };
    {
        let mut adapter = PauseAfter::new(&mut b, nth);
        let mut change = pin!(p.configure_ntc(&mut adapter, &h, SENSORS));
        for _ in 0..stage {
            assert!(step(change.as_mut()).is_pending());
            h.advance(STEP);
        }
        assert!(step(change.as_mut()).is_pending());
    }
    assert_eq!(p.state(), State::Thermistors);
    (h, b, p)
}

fn blocked((h, b, p): &mut Fixture) {
    let before = b.transfers;
    assert!(step(pin!(p.recover_ntc(b, h))).is_pending());
    assert_eq!(b.transfers, before, "recovery touched a settling meter");
}

#[test]
fn completed_writes_preserve_the_original_deadline() {
    for (stage, delay) in [STEP, STEP, STEP, ENABLE].into_iter().enumerate() {
        let mut f = interrupted(stage, true);
        f.0.advance(delay / 2);
        blocked(&mut f);
        let (h, mut b, mut p) = f;
        let at = h.now();
        match stage {
            0 => {
                h.run(p.start(&mut b, &h)).unwrap();
            }
            1 => h.run(p.stop(&mut b, &h)).unwrap(),
            _ => h.run(p.recover_ntc(&mut b, &h)).unwrap(),
        }
        assert_eq!(h.now() - at, delay / 2 + STEP);
        let meter = bank(&mut b.bus, METER);
        assert_eq!(
            (meter.reg[8], meter.reg[10], meter.reg[12] & 15),
            (0x13, 0, 10)
        );
        assert_eq!(meter.reg[0x29..0x31], [0x11; 8]);
    }
}

#[test]
fn missing_write_replies_start_the_wait_at_bus_recovery() {
    for (stage, delay) in [STEP, STEP, STEP, ENABLE].into_iter().enumerate() {
        let mut f = interrupted(stage, false);
        // No proof that the write completed before this point.
        f.0.advance(delay);
        let at = f.0.now();
        blocked(&mut f);
        let (h, mut b, mut p) = f;
        h.run(p.recover_ntc(&mut b, &h)).unwrap();
        assert_eq!(h.now() - at, delay + STEP);
        h.run(p.configure_ntc(&mut b, &h, SENSORS)).unwrap();
        assert_eq!(bank(&mut b.bus, METER).reg[10], SENSORS.enabled);
    }
}

#[test]
fn interrupted_recovery_does_not_shorten_a_disable() {
    for lost in [true, false] {
        let mut f = interrupted(3, true);
        f.0.advance(ENABLE);
        {
            let (h, b, p) = &mut f;
            let mut adapter = PauseAfter::new(b, usize::from(lost));
            assert!(step(pin!(p.recover_ntc(&mut adapter, h))).is_pending());
        }
        f.0.advance(STEP / 2);
        blocked(&mut f);
        let (h, mut b, mut p) = f;
        let at = h.now();
        h.run(p.stop(&mut b, &h)).unwrap();
        assert_eq!(h.now() - at, STEP + if lost { STEP } else { STEP / 2 });
        assert_eq!(p.state(), State::Stopped);
    }
}

#[test]
fn shared_meter_reset_must_settle_before_recovery() {
    for (chip, active) in [
        (Chip::S2mpg15, true),
        (Chip::S2mpg15, false),
        (Chip::S2mpg14, false),
    ] {
        let (h, mut b, mut p) = setup(chip);
        if active {
            h.run(p.configure_ntc(&mut b, &h, SENSORS)).unwrap();
        }
        {
            let mut reset = pin!(p.reset_meter(&mut b, &h));
            if active {
                assert!(step(reset.as_mut()).is_pending());
                h.advance(STEP);
            }
            assert!(step(reset.as_mut()).is_pending());
        }
        let mut f = (h, b, p);
        f.0.advance(RESET / 2);
        blocked(&mut f);
        let (h, mut b, mut p) = f;
        let at = h.now();
        h.run(p.recover_ntc(&mut b, &h)).unwrap();
        assert_eq!(
            h.now() - at,
            RESET / 2 + if active { STEP } else { Duration::ZERO }
        );
        assert_eq!(p.state(), State::Running);
        let meter = bank(&mut b.bus, METER);
        assert_eq!(meter.reg[8] & 1, 1);
        assert_eq!(meter.reg[10], 0);
        if active {
            assert_eq!(meter.reg[0x29..0x31], SENSORS.coefficients);
        }
    }
}

#[test]
fn meter_reset_retries_an_unacknowledged_pulse_and_a_lost_enable() {
    for chip in [Chip::S2mpg14, Chip::S2mpg15] {
        let (h, mut b, mut p) = setup(chip);
        let n = if chip == Chip::S2mpg14 { 1 } else { 2 };
        {
            let mut stalled = PauseAfter::new(&mut b, n);
            assert!(step(pin!(p.reset_meter(&mut stalled, &h))).is_pending());
        }
        h.advance(RESET);
        let before = h.now();
        bank(&mut b.bus, METER).ignore = Some(8);
        assert_eq!(
            h.run(p.recover_ntc(&mut b, &h)),
            Err(s2mpg14::Fault::Readback(8).into())
        );
        assert_eq!(p.state(), State::Thermistors);
        assert_eq!(h.now() - before, RESET);
        assert_eq!(bank(&mut b.bus, METER).reg[8] & 1, 0);
        h.run(p.stop(&mut b, &h)).unwrap();
        assert_eq!(bank(&mut b.bus, METER).reg[8] & 1, 1);
    }
}

#[test]
fn thermistor_setup_waits_for_an_interrupted_output_enable() {
    let (h, mut b, mut p) = setup(Chip::S2mpg15);
    let rail = s2mpg14::Rail::Buck(2);
    let delay = p.chip().descriptor(rail).unwrap().settle();
    let at = h.now();
    assert!(step(pin!(p.set_mode(&mut b, &h, rail, s2mpg14::Mode::Normal))).is_pending());
    let transfers = b.transfers;
    assert!(step(pin!(p.configure_ntc(&mut b, &h, SENSORS))).is_pending());
    assert_eq!(b.transfers, transfers);
    assert_eq!(p.state(), State::Running);
    h.run(p.configure_ntc(&mut b, &h, SENSORS)).unwrap();
    assert_eq!(h.now() - at, delay + 3 * STEP + ENABLE);
    assert!(!p.pending_settle());
}
