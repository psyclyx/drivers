//! Logical reset recovery, including an external pulse shared by peers.
mod common;
use common::{Files, config, setup};
use cs40l26::{Controller, Effect, Error, Fault, Invalid, State, Wave};
use cs40l26_model::ModelConfig;
use gpio::{Gpio, Line};
use hw::{Kind, NopHal, testing::assert_send, time::us};

#[derive(Default)]
struct Latch {
    drives: Vec<bool>,
    fail: Option<(usize, Kind)>,
}
impl Gpio for Latch {
    type Pin = ();
    type Error = Kind;
    fn get(&self, (): ()) -> Result<bool, Kind> {
        let level = *self.drives.last().unwrap();
        match self.fail {
            Some((n, Kind::Device)) if n == self.drives.len() => Ok(!level),
            Some((n, k)) if n == self.drives.len() => Err(k),
            _ => Ok(level),
        }
    }
    fn set(&mut self, (): (), value: bool) -> Result<(), Kind> {
        self.drives.push(value);
        Ok(())
    }
}
const LINE: Line<()> = Line {
    pin: (),
    active_low: true,
};
const EFFECT: Effect = Effect {
    wave: Wave::Rom(4),
    duration_ms: 50,
    inverted: false,
};

#[test]
fn interrupt_both_delays_during_playback_recovery() {
    let t = config().timeouts;
    for released in [false, true] {
        let mut files = Files::app();
        let (s, mut io, mut c) = files.run();
        s.run(c.play(&mut io, &s, EFFECT)).unwrap();
        assert_eq!(c.playing(), Some(EFFECT.wave));
        let mut latch = Latch::default();
        let budget = if released { t.reset + us(1) } else { us(1) };
        assert!(
            s.run_within(budget, c.reset(&mut latch, &s, LINE))
                .is_none()
        );
        assert_eq!(c.state(), State::Starting);
        assert_eq!(c.part(), None);
        assert_eq!(c.firmware(), None);
        assert_eq!(c.playing(), None);
        assert!(!c.gpio_playing());
        assert_eq!(LINE.read(&latch).unwrap(), !released);
        assert_eq!(
            s.run(c.start(&mut io, &s)),
            Err(Error::Invalid(Invalid::State))
        );
        let start = s.now();
        s.run(c.reset_checked(&mut latch, &s, LINE)).unwrap();
        assert_eq!(s.now().since(start), t.reset + t.release);
        assert_eq!(c.state(), State::Reset);
        assert!(!LINE.read(&latch).unwrap());
        s.run(c.start(&mut io, &s)).unwrap();
        assert_eq!(c.state(), State::Rom);
    }
}

#[test]
fn failed_pulse_rejects_start_until_external_reset_acknowledged() {
    let t = config().timeouts;
    for edge in 1..=2 {
        for (kind, err) in [
            (Kind::Gone, Error::Gone),
            (Kind::Device, Error::Device(Fault::Gpio)),
        ] {
            let (s, mut io, mut c) = setup(ModelConfig::default());
            let mut g = Latch {
                fail: Some((edge, kind)),
                ..Latch::default()
            };
            assert_eq!(s.run(c.reset_checked(&mut g, &s, LINE)), Err(err));
            assert_eq!(g.drives.len(), edge);
            assert_eq!(c.state(), State::Failed);
            assert_eq!(
                s.run(c.start(&mut io, &s)),
                Err(Error::Invalid(Invalid::State))
            );
            g.fail = None;
            s.run(LINE.pulse_checked(&mut g, &s, t.reset, t.release))
                .unwrap();
            c.after_reset(&s);
            assert_eq!(c.state(), State::Reset);
            s.run(c.start(&mut io, &s)).unwrap();
        }
    }
}

#[test]
fn reset_futures_are_send() {
    let mut g = Latch::default();
    let mut c = Controller::new(config()).unwrap();
    let raw = c.reset(&mut g, &NopHal, LINE);
    assert_send(&raw);
    println!("reset {}", size_of_val(&raw));
    drop(raw);
    let checked = c.reset_checked(&mut g, &NopHal, LINE);
    assert_send(&checked);
    println!("reset_checked {}", size_of_val(&checked));
}
