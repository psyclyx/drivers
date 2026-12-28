//! The unified optical and ultrasonic driver on the OnePlus 15.
use fp_tee::{Chip, Controller, DETAIL, Notice, State, Timeouts};
use fp_tee_model::{Model, Pin};
use hw::time::ms;
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn power_reset_holds_the_sensor_after_the_supply() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut config = Model::config(Chip::Goodix);
    config.timeouts = Timeouts::UFF;
    let mut c = Controller::new(config).unwrap();
    let mut m = Model::default();
    s.go(c.start(&mut m.power(), &s)).unwrap();
    // Rails 7, settle 30, pulse 5 and recovery 10.
    let start = s.now();
    s.go(c.cycle(&mut m.power(), &s)).unwrap();
    // Off 30 and 50, on 7 and 30, hold 10, recovery 3.
    assert_eq!(s.now() - start, ms(130));
    assert_eq!(c.state(), State::Running);
    assert!(c.armed());
    assert_eq!(m.pins.writes.last(), Some(&(Pin::Reset, true)));

    // Reset stays asserted for the whole additional hold.
    let writes = m.pins.writes.len();
    assert!(s.run_within(ms(126), c.cycle(&mut m.power(), &s)).is_none());
    assert!(!m.pins.reset);
    assert_eq!(m.pins.writes.len(), writes + 3);
    s.go(c.shutdown(&mut m.power(), &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn records_match_the_kernel_layout() {
    let r = Notice::Contact(true).encode(&[1, 2, 3]).unwrap();
    assert_eq!(r.len(), 272);
    assert_eq!(r[..12], [0, 0, 0, 0, 4, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(r[140..148], [3, 0, 0, 0, 1, 2, 3, 0]);
    let r = Notice::Interrupt.encode(&[]).unwrap();
    assert_eq!((r[0], r[4], r[140]), (3, 1, 0));
    assert_eq!(Notice::Stop.encode(&[1]), None);
    assert_eq!(Notice::Film.encode(&[0; DETAIL + 1]), None);
    assert!(Notice::Film.encode(&[7; DETAIL]).is_some());
    for (notice, code) in [
        (Notice::Contact(false), (0, 5)),
        (Notice::Ready, (1, 6)),
        (Notice::Vanished, (1, 7)),
        (Notice::Light, (1, 14)),
        (Notice::Stop, (2, 8)),
        (Notice::Water, (4, 13)),
        (Notice::Grip(false), (5, 11)),
        (Notice::Grip(true), (5, 12)),
    ] {
        assert_eq!(notice.code(), code);
    }
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}
