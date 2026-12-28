//! Program memory update.
mod common;
use common::{dev, run, setup};
use hw::time::ms;
use i2c_model::PauseAfter;
use nu1669::{Error, Fault, Image, Programmed, State, Wait};
use nu1669_model::{Fault as Failure, ModelConfig};

fn image(version: u8) -> Vec<u8> {
    let mut v: Vec<u8> = (0u8..=255).cycle().take(512).collect();
    let at = v.len() - 12;
    v[at] = !version;
    v
}
const EMPTY: ModelConfig = ModelConfig {
    version: None,
    accept: ms(1),
    word: hw::time::us(150),
};

#[test]
fn writes_checks_and_then_skips_the_same_version() {
    for cfg in [EMPTY, ModelConfig::default()] {
        let (s, mut b, mut p, mut c) = setup(cfg);
        let data = image(0x42);
        let new = Image::new(&data).unwrap();
        assert_eq!(run(&s, c.program(&mut b, &s, new)), Ok(Programmed::Updated));
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(dev(&mut b).memory(), data);
        assert_eq!(dev(&mut b).violations(), 0);
        assert_eq!(run(&s, c.program(&mut b, &s, new)), Ok(Programmed::Current));
        run(&s, c.start(&mut b, &s, &mut p.lend())).unwrap();
        assert!(run(&s, c.program(&mut b, &s, new)).is_err());
    }
}

#[test]
fn rejects_malformed_images() {
    let good = image(0x42);
    for bad in [
        &good[..0],
        &good[..12],
        &good[..511],
        &image(0),
        &image(255),
    ] {
        assert!(Image::new(bad).is_err());
    }
}

#[test]
fn failures_are_reported_and_a_retry_works() {
    for fault in [Failure::Locked, Failure::Word, Failure::Damage] {
        let (s, mut b, _, mut c) = setup(EMPTY);
        let data = image(0x42);
        let new = Image::new(&data).unwrap();
        dev(&mut b).inject(Some(fault));
        let error = run(&s, c.program(&mut b, &s, new)).unwrap_err();
        match fault {
            Failure::Locked => {
                assert!(matches!(
                    error,
                    Error::Timeout {
                        waiting_for: Wait::Unlock,
                        ..
                    }
                ));
                assert_eq!(dev(&mut b).memory(), []);
            }
            Failure::Word => assert!(matches!(
                error,
                Error::Timeout {
                    waiting_for: Wait::Program,
                    ..
                }
            )),
            _ => assert_eq!(error, Fault::Firmware(0xff).into()),
        }
        assert_eq!(c.state(), State::Failed);
        dev(&mut b).inject(None);
        let again = if fault == Failure::Damage {
            // The model repairs the word when the condition is cleared.
            Programmed::Current
        } else {
            Programmed::Updated
        };
        assert_eq!(run(&s, c.program(&mut b, &s, new)), Ok(again));
        assert_eq!(dev(&mut b).memory(), data);
    }
}

/// Drop `program` along the whole sequence. Without power in between the
/// chip can be anywhere, so the caller removes the supply and retries.
#[test]
fn cancelled_programming_is_recovered_by_a_power_cycle() {
    let data = image(0x42);
    let new = Image::new(&data).unwrap();
    for nth in (1..900).step_by(7) {
        let (s, b, _, mut c) = setup(EMPTY);
        let mut paused = PauseAfter::new(b, nth);
        let done = s.run_within(ms(1000), c.program(&mut paused, &s, new));
        let mut b = paused.into_inner();
        if done.is_none() {
            assert_eq!(c.state(), State::Changing);
            assert!(run(&s, c.program(&mut b, &s, new)).is_err());
            dev(&mut b).power_cycle();
            c.power_removed(&s);
            assert_eq!(run(&s, c.program(&mut b, &s, new)), Ok(Programmed::Updated));
        }
        assert_eq!(dev(&mut b).memory(), data, "after {nth}");
        assert_eq!(dev(&mut b).violations(), 0);
    }
}
