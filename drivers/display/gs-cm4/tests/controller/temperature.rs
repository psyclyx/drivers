//! Burn-in compensation cadence, stale data and PMIC integration.
use super::{HIGH, fixture, glass};
use core::time::Duration;
use dsi_model::{CHANNEL, TargetBus};
use gs_cm4::{
    Config, Controller, Error, Invalid, Rate, Revision, Scan, State, ThermalEvent as Event,
    ThermalOutcome as Outcome,
};
use gs_cm4_model::Glass;
use hw::{
    Diag, Kind, Sleep,
    time::{ms, s},
};
use sim::{FlatRegs, Sim};
use thermal::{Connection, Sensor};

struct Input {
    reading: Result<i32, Kind>,
    pause: Duration,
    reads: u32,
}
impl Input {
    fn new() -> Self {
        Self {
            reading: Ok(35_500),
            pause: Duration::ZERO,
            reads: 0,
        }
    }
    fn run(
        &mut self,
        panel: &mut Controller,
        b: &mut TargetBus,
        h: &Sim<FlatRegs>,
        event: Event,
    ) -> gs_cm4::Result<Outcome> {
        h.run(panel.service_temperature(
            b,
            h,
            Connection {
                provider: self,
                bus: &mut (),
            },
            event,
        ))
    }
}
impl Sensor for Input {
    type Error = Kind;
    async fn temperature<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
    ) -> Result<i32, Kind> {
        self.reads += 1;
        if !self.pause.is_zero() {
            hw::wait::delay(h, self.pause).await;
        }
        self.reading
    }
}

const COMMIT: Event = Event::Commit(Rate::Hz120);
const FIRST: Outcome = Outcome::Measured {
    milli_c: 35_500,
    code: 26,
    changed: true,
};

#[test]
fn active_requests_coalesce_and_read_once_at_commit() {
    let (h, mut b, mut panel) = fixture();
    let mut input = Input::new();
    assert_eq!(panel.next_temperature(), None);
    assert_eq!(
        input.run(&mut panel, &mut b, &h, Event::Active),
        Ok(Outcome::Inactive)
    );
    h.run(panel.enable(&mut b, &h, HIGH)).unwrap();
    let start = h.now();
    assert_eq!(panel.next_temperature(), Some(start + s(30)));
    h.advance(ms(29_999));
    assert_eq!(
        input.run(&mut panel, &mut b, &h, COMMIT),
        Ok(Outcome::NotDue)
    );
    assert_eq!(panel.next_temperature(), Some(start + s(30)));
    let mark = b.log.len();
    h.advance(ms(1));
    for period in [30, 90, 150] {
        assert_eq!(
            input.run(&mut panel, &mut b, &h, Event::Active),
            Ok(Outcome::Pending)
        );
        assert_eq!(panel.next_temperature(), Some(start + s(period + 30)));
        assert!(panel.temperature_pending());
        assert_eq!(input.reads, 0);
        assert_eq!(b.log.len(), mark);
        h.advance(s(60));
    }
    assert_eq!(input.run(&mut panel, &mut b, &h, COMMIT), Ok(FIRST));
    assert_eq!(panel.next_temperature(), Some(h.now() + s(30)));
    assert!(!panel.temperature_pending());
    assert_eq!(panel.temperature_code(), Some(26));
    assert_eq!(input.reads, 1);
    assert_eq!(glass(&mut b).param(0x67, 3), Some([26].as_slice()));
    let tail = &b.log[b.log.len() - 4..];
    assert_eq!(tail[0].data, [0xf0, 0x5a, 0x5a]);
    assert_eq!(tail[1].data, [0xb0, 0, 3, 0x67]);
    assert_eq!(tail[2].data, [0x67, 26]);
    assert_eq!(tail[3].data, [0xf0, 0xa5, 0xa5]);
    let mark = b.log.len();
    h.advance(s(30));
    assert_eq!(
        input.run(&mut panel, &mut b, &h, Event::SelfRefresh),
        Ok(Outcome::Measured {
            milli_c: 35_500,
            code: 26,
            changed: false
        })
    );
    assert_eq!(input.reads, 2);
    assert_eq!(b.log.len(), mark);
    assert_eq!(
        input.run(&mut panel, &mut b, &h, Event::SelfRefresh),
        Ok(Outcome::NotDue)
    );
    assert_eq!(input.reads, 2);
}

#[test]
fn cancellation_before_conversion_and_provider_error_do_not_replay_stale_data() {
    let (h, mut b, mut panel) = fixture();
    let mut input = Input::new();
    h.run(panel.enable(&mut b, &h, HIGH)).unwrap();
    h.advance(s(30));
    let mark = b.log.len();
    input.pause = ms(10);
    let mut bus = ();
    let future = panel.service_temperature(
        &mut b,
        &h,
        Connection {
            provider: &mut input,
            bus: &mut bus,
        },
        COMMIT,
    );
    assert_eq!(h.run_within(ms(1), future), None);
    assert!(panel.temperature_pending());
    assert_eq!(panel.state(), State::Running);
    assert_eq!(panel.temperature_code(), None);
    assert_eq!(b.log.len(), mark);
    input.reading = Ok(43_900);
    assert_eq!(
        input.run(&mut panel, &mut b, &h, Event::SelfRefresh),
        Ok(Outcome::Measured {
            milli_c: 43_900,
            code: 34,
            changed: true
        })
    );
    assert_eq!(b.log.len(), mark + 4);
    assert_eq!(input.reads, 2);
    assert_eq!(glass(&mut b).param(0x67, 3), Some([34].as_slice()));
    input.reading = Err(Kind::Gone);
    h.advance(s(30));
    assert_eq!(
        input.run(&mut panel, &mut b, &h, COMMIT),
        Ok(Outcome::Unavailable(Kind::Gone))
    );
    assert_eq!(input.reads, 3);
    assert_eq!(panel.state(), State::Running);
    assert_eq!(glass(&mut b).param(0x69, 0x67), Some([0].as_slice()));
    assert_eq!(panel.temperature_code(), Some(34));
    assert!(!panel.temperature_pending());
    assert_eq!(
        input.run(&mut panel, &mut b, &h, COMMIT),
        Ok(Outcome::NotDue)
    );
    assert_eq!(input.reads, 3);
    h.advance(s(30));
    input.reading = Ok(-18_000);
    assert_eq!(
        input.run(&mut panel, &mut b, &h, COMMIT),
        Ok(Outcome::Measured {
            milli_c: -18_000,
            code: 10,
            changed: true
        })
    );
}

#[test]
fn stale_timer_and_code_are_discarded_across_power_transitions() {
    let (h, mut b, mut panel) = fixture();
    let mut input = Input::new();
    h.run(panel.enable(&mut b, &h, HIGH)).unwrap();
    for transition in 0..3 {
        h.advance(s(30));
        assert_eq!(
            input.run(&mut panel, &mut b, &h, Event::SelfRefresh),
            Ok(FIRST)
        );
        h.advance(s(30));
        assert_eq!(
            input.run(&mut panel, &mut b, &h, Event::Active),
            Ok(Outcome::Pending)
        );
        match transition {
            0 => {
                let mut ambient = HIGH;
                ambient.mode.scan = Scan::LowPower;
                h.run(panel.update(&mut b, &h, ambient)).unwrap();
            }
            1 => h.run(panel.blank(&mut b, &h)).unwrap(),
            _ => h.run(panel.disable(&mut b, &h)).unwrap(),
        }
        h.advance(s(90));
        assert_eq!(panel.next_temperature(), None);
        assert!(!panel.temperature_pending());
        assert_eq!(panel.temperature_code(), None);
        assert_eq!(
            input.run(&mut panel, &mut b, &h, Event::SelfRefresh),
            Ok(Outcome::Inactive)
        );
        match transition {
            0 => h.run(panel.update(&mut b, &h, HIGH)).unwrap(),
            1 => h.run(panel.unblank(&mut b, &h, HIGH)).unwrap(),
            _ => {
                panel.prepared(&h);
                b = Glass::bus(CHANNEL);
                h.run(panel.enable(&mut b, &h, HIGH)).unwrap();
            }
        }
        assert_eq!(panel.next_temperature(), Some(h.now() + s(30)));
        assert_eq!(
            input.run(&mut panel, &mut b, &h, COMMIT),
            Ok(Outcome::NotDue)
        );
        assert_eq!(panel.temperature_code(), None);
    }
    assert_eq!(input.reads, 3);
}

#[test]
fn failed_commit_at_every_packet_invalidates_even_a_written_temperature() {
    let mut failed = 0;
    for after in 0..20 {
        let (h, mut b, mut panel) = fixture();
        let mut input = Input::new();
        h.run(panel.enable(&mut b, &h, HIGH)).unwrap();
        h.advance(s(30));
        b.inject(after, Kind::Gone);
        let result = input.run(&mut panel, &mut b, &h, COMMIT);
        if result == Ok(FIRST) {
            break;
        }
        failed += 1;
        assert_eq!(result, Err(Error::Gone));
        assert_eq!(panel.state(), State::Failed);
        assert_eq!(panel.temperature_code(), None);
        assert_eq!(panel.next_temperature(), None);
        assert_eq!(input.reads, 1);
        panel.prepared(&h);
        b = Glass::bus(CHANNEL);
        h.run(panel.enable(&mut b, &h, HIGH)).unwrap();
        assert_eq!(
            input.run(&mut panel, &mut b, &h, COMMIT),
            Ok(Outcome::NotDue)
        );
        h.advance(s(30));
        input.reading = Ok(90_000);
        assert_eq!(
            input.run(&mut panel, &mut b, &h, Event::SelfRefresh),
            Ok(Outcome::Measured {
                milli_c: 90_000,
                code: 49,
                changed: true
            })
        );
        assert_eq!(input.reads, 2);
    }
    assert_eq!(failed, 8);
}

#[test]
fn custom_period_and_invalid_frame_rate_are_preflighted() {
    let (h, mut b, _) = fixture();
    let mut cfg = Config::new(CHANNEL, Revision::Proto11);
    cfg.timeouts.normal_work = Duration::ZERO;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Timing))
    ));
    cfg.timeouts.normal_work = ms(100);
    let mut panel = Controller::new(cfg).unwrap();
    panel.prepared(&h);
    let mut fixed = HIGH;
    fixed.mode.scan = Scan::Fixed(Rate::Hz60);
    h.run(panel.enable(&mut b, &h, fixed)).unwrap();
    let mut input = Input::new();
    h.advance(ms(100));
    assert_eq!(
        input.run(&mut panel, &mut b, &h, COMMIT),
        Err(Error::Invalid(Invalid::Mode))
    );
    assert_eq!(input.reads, 0);
    assert_eq!(panel.state(), State::Running);
    assert_eq!(
        input.run(&mut panel, &mut b, &h, Event::Commit(Rate::Hz60)),
        Ok(Outcome::Measured {
            milli_c: 35_500,
            code: 36,
            changed: true
        })
    );
    let hal = hw::NopHal::new();
    let mut bus = ();
    let future = panel.service_temperature(
        &mut b,
        &hal,
        Connection {
            provider: &mut input,
            bus: &mut bus,
        },
        COMMIT,
    );
    hw::testing::assert_send(&future);
    let size = core::mem::size_of_val(&future);
    eprintln!("thermal worker {size} bytes");
    assert!(size < 4096);
}
