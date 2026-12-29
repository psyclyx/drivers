//! The optional second chance of a focus write: which failures get
//! one, how many and how far apart, and what is known afterwards.
#[path = "common/lens.rs"]
mod common;
use camera_ctrl::{Actuator, Error, Fault, State, Width, actuator::Retry};
use camera_ctrl_model::{
    CameraModel, Fault as BusFault, ModelConfig as Target,
    lens::{Chip, Fault as Inject},
};
use common::*;
use hw::{
    Mmio,
    time::{ms, us},
};
use i2c::ErrorKind;
use i2c_model::{Fault as Adapter, SimI2c};
use probe::{Faulty, Removal};
use proptest::prelude::*;
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing};
use qcom_cci_model::{CciModel, Fault as CciFault, ModelConfig as HostModel};
use sim::{DMA_BASE, FlatRegs, Sim};

type S = Sim<FlatRegs>;

/// Started and moved to 500, on a drive without a status poll.
fn started(retry: Retry) -> (S, SimI2c, Actuator<i2c::Addr>) {
    let (s, mut b) = world(Chip::Ak737x);
    let mut a = Actuator::ak737x(AK, MOTION).unwrap().with_retry(retry);
    s.run(a.start(&mut b, &s, 500)).unwrap();
    s.run(a.set(&mut b, &s, 500)).unwrap();
    (s, b, a)
}
fn refuse(b: &mut SimI2c, writes: usize) {
    lens(b).inject(Inject::Bus(BusFault::Refuse(writes)));
}
fn failure(kind: ErrorKind) -> Error {
    Fault::I2c(kind).into()
}

#[test]
fn no_retry_unless_asked_for() {
    let (s, mut b) = world(Chip::Ak737x);
    let mut a = Actuator::ak737x(AK, MOTION).unwrap();
    assert_eq!(a.retry(), Retry::NONE);
    s.run(a.start(&mut b, &s, 500)).unwrap();
    s.run(a.set(&mut b, &s, 500)).unwrap();
    refuse(&mut b, 1);
    let before = s.now();
    assert_eq!(
        s.run_within(ms(100), a.set(&mut b, &s, 300)),
        Some(Err(failure(ErrorKind::NoAck)))
    );
    assert_eq!(s.now(), before);
    assert_eq!((a.state(), a.position()), (State::Failed, None));
    assert_eq!(lens(&mut b).positions(), &[500]);
}

#[test]
fn a_refused_write_is_repeated_at_once_then_every_three_milliseconds() {
    assert_eq!(
        (Retry::ONEPLUS15.limit, Retry::ONEPLUS15.pause),
        (10, ms(3))
    );
    for refused in 1..=10u32 {
        let (s, mut b, mut a) = started(Retry::ONEPLUS15);
        refuse(&mut b, refused as usize);
        let before = s.now();
        s.run_within(ms(100), a.set(&mut b, &s, 300))
            .unwrap()
            .unwrap();
        assert_eq!(s.now(), before + ms(3) * (refused - 1) + MOTION.settle);
        assert_eq!((a.state(), a.position()), (State::Streaming, Some(300)));
        assert_eq!(lens(&mut b).positions(), &[500, 300]);
        assert_eq!(lens(&mut b).violations(), 0);
    }
}

#[test]
fn the_eleventh_refusal_is_final_and_leaves_no_position() {
    let (s, mut b, mut a) = started(Retry::ONEPLUS15);
    refuse(&mut b, 11);
    let (before, transfers) = (s.now(), b.transfers);
    assert_eq!(
        s.run_within(ms(100), a.set(&mut b, &s, 300)),
        Some(Err(failure(ErrorKind::NoAck)))
    );
    // The write and ten more, no pause after the last.
    assert_eq!(b.transfers, transfers + 11);
    assert_eq!(s.now(), before + ms(27));
    assert_eq!((a.state(), a.position()), (State::Failed, None));
    assert_eq!(lens(&mut b).positions(), &[500]);
    // Stop does not ramp from a position nobody knows.
    s.run_within(ms(100), a.stop(&mut b, &s)).unwrap().unwrap();
    assert_eq!(lens(&mut b).positions(), &[500]);
    assert_eq!(lens(&mut b).byte(2), 0x40);
}

#[test]
fn both_halves_of_a_split_write_are_repeated() {
    let (s, mut b, mut a) = started(Retry::ONEPLUS15);
    // The low byte arrives, the high one is refused.
    lens(&mut b).inject(Inject::Bus(BusFault::RejectAfter(1)));
    let from = lens(&mut b).messages().len();
    s.run_within(ms(100), a.set(&mut b, &s, 0x32f))
        .unwrap()
        .unwrap();
    let target = lens(&mut b);
    let bytes: Vec<u32> = target.messages()[from..].iter().map(|m| m.0).collect();
    assert_eq!(bytes, [0, 0, 1]);
    assert_eq!(target.positions(), &[500, 0x32f]);
    assert_eq!(a.position(), Some(0x32f));
}

#[test]
fn only_what_the_vendor_repeats_is_repeated() {
    use ErrorKind as K;
    for kind in [
        K::NoAck,
        K::DataNak,
        K::Io,
        K::ArbitrationLost,
        K::Timeout,
        K::Pec,
        K::Protocol,
        K::Busy,
        K::Unsupported,
        K::Invalid,
        K::Overflow,
        K::Gone,
    ] {
        let (s, mut b, mut a) = started(Retry::ONEPLUS15);
        b.inject(Adapter::Fail { kind, times: 1 });
        let transfers = b.transfers;
        let r = s.run_within(ms(100), a.set(&mut b, &s, 300)).unwrap();
        if matches!(kind, K::NoAck | K::DataNak | K::Io) {
            assert_eq!(r, Ok(()), "{kind:?}");
            assert_eq!(a.position(), Some(300));
            continue;
        }
        let gone = kind == K::Gone;
        let error = if gone { Error::Gone } else { failure(kind) };
        assert_eq!(r, Err(error));
        assert_eq!(b.transfers, transfers + 1, "{kind:?} was repeated");
        assert_eq!(a.position(), None);
        let state = if gone { State::Gone } else { State::Failed };
        assert_eq!(a.state(), state);
    }
}

#[test]
fn a_timeout_or_removal_ends_the_retries() {
    for kind in [ErrorKind::Timeout, ErrorKind::Gone] {
        let (s, b, mut a) = started(Retry::ONEPLUS15);
        let mut flaky = Turning {
            bus: b,
            refusals: 2,
            then: kind,
            writes: 0,
        };
        let r = s.run_within(ms(100), a.set(&mut flaky, &s, 300)).unwrap();
        let gone = kind == ErrorKind::Gone;
        assert_eq!(r, Err(if gone { Error::Gone } else { failure(kind) }));
        assert_eq!(flaky.writes, 3);
        assert_eq!(a.position(), None);
    }
}

/// Refuses some writes, then fails for good with another error.
struct Turning {
    bus: SimI2c,
    refusals: u32,
    then: ErrorKind,
    writes: u32,
}
impl i2c::Adapter for Turning {
    type Error = ErrorKind;
    fn functionality(&self) -> i2c::Func {
        self.bus.functionality()
    }
}
impl i2c::I2c for Turning {
    async fn transfer<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [i2c::Msg<'_>],
    ) -> Result<(), ErrorKind> {
        if msgs.iter().any(i2c::Msg::is_read) {
            return self.bus.transfer(h, msgs).await;
        }
        self.writes += 1;
        Err(if self.writes <= self.refusals {
            ErrorKind::NoAck
        } else {
            self.then
        })
    }
}

#[test]
fn a_refused_status_read_is_not_repeated() {
    let (s, mut b) = world(Chip::Sem1215s);
    let mut a = drive().with_retry(Retry::ONEPLUS15);
    s.run(a.start(&mut b, &s, 500)).unwrap();
    refuse(&mut b, 1);
    let transfers = b.transfers;
    assert_eq!(
        s.run_within(ms(100), a.set(&mut b, &s, 300)),
        Some(Err(failure(ErrorKind::NoAck)))
    );
    assert_eq!(b.transfers, transfers + 1);
    // No command went out, so the lens is where it was.
    assert_eq!((a.state(), a.position()), (State::Failed, Some(500)));
    assert_eq!(lens(&mut b).positions(), &[]);
}

#[test]
fn a_move_goes_on_after_a_refused_step() {
    let (s, mut b, mut a) = started(Retry::ONEPLUS15);
    refuse(&mut b, 3);
    s.run_within(ms(200), a.move_to(&mut b, &s, 300))
        .unwrap()
        .unwrap();
    assert_eq!(lens(&mut b).positions(), &[500, 420, 340, 300]);
    assert_eq!(a.position(), Some(300));
}

#[test]
fn cancelled_at_any_moment_the_position_is_unknown_and_stop_works() {
    for t in 0..32 {
        let (s, mut b, mut a) = started(Retry::ONEPLUS15);
        refuse(&mut b, 10);
        let cut = s.run_within(ms(t) + us(500), a.set(&mut b, &s, 300));
        if cut.is_some() {
            assert_eq!(a.position(), Some(300));
            continue;
        }
        assert_eq!(a.position(), None, "at {t} ms");
        lens(&mut b).inject(Inject::Bus(BusFault::Refuse(0)));
        s.run_within(ms(100), a.stop(&mut b, &s)).unwrap().unwrap();
        assert_eq!(a.state(), State::Stopped);
        assert_eq!(lens(&mut b).byte(2), 0x40);
        // Only the latch may move the lens, never a parking ramp.
        assert!(lens(&mut b).positions().len() <= 2);
    }
}

proptest! {
    /// Any budget: it succeeds just when the refusals fit in it, and
    /// takes the pauses it says.
    #[test]
    fn budget_and_pause_are_kept(limit in 0u8..20, pause in 0u64..5000, refused in 0usize..24) {
        let (s, mut b, mut a) = started(Retry { limit, pause: us(pause) });
        refuse(&mut b, refused);
        let before = s.now();
        let r = s.run_within(ms(200), a.set(&mut b, &s, 300)).unwrap();
        let done = refused <= usize::from(limit);
        prop_assert_eq!(r.is_ok(), done);
        prop_assert_eq!(a.position(), done.then_some(300));
        let retries = refused.min(usize::from(limit)) as u64;
        let mut took = us(pause * retries.saturating_sub(1));
        if done {
            took += MOTION.settle;
        }
        prop_assert_eq!(s.now(), before + took);
    }
}

/// A lens on a CCI. Each fault hits one transfer.
async fn on_cci<M: Mmio>(s: &Sim<CciModel>, m: M, fault: Option<CciFault>) -> Result<(), Error> {
    fn gone(e: qcom_cci::Error) -> Error {
        assert_eq!(e, qcom_cci::Error::Gone);
        Error::Gone
    }
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(m, cfg).map_err(gone)?;
    host.start(s).await.map_err(gone)?;
    let mut a = Actuator::new(AK, camera_ctrl::Motor::AK7375)?.with_retry(Retry::ONEPLUS15);
    a.start(&mut host.port(M0), s, 0).await?;
    if let Some(fault) = fault {
        s.with_device(|m, _| m.inject(fault));
    } else {
        s.with_device(|m, _| {
            let lens = m.bus_mut(M0).target_mut::<CameraModel>(AF).unwrap();
            // The CCI itself starts a refused command three more times.
            lens.inject(BusFault::Refuse(5));
        });
    }
    let r = a.set(&mut host.port(M0), s, 0x123).await;
    if r.is_err() {
        assert_eq!(a.position(), None);
    }
    r?;
    assert_eq!(a.position(), Some(0x123));
    a.stop(&mut host.port(M0), s).await?;
    host.stop(s).await.map_err(gone)
}
fn cci() -> Sim<CciModel> {
    let mut model = CciModel::new(HostModel::default());
    let lens = CameraModel::new(Target {
        offset: Width::U8,
        ..Target::default()
    });
    model.bus_mut(M0).attach(AF, lens);
    Sim::new(model, DMA_BASE)
}

#[test]
fn a_cci_which_was_refused_recovers_and_repeats() {
    let s = cci();
    s.run_within(ms(5000), on_cci(&s, s.mmio(), None))
        .unwrap()
        .unwrap();
}

#[test]
fn a_cci_which_times_out_does_not() {
    let s = cci();
    let r = s.run_within(ms(2000), on_cci(&s, s.mmio(), Some(CciFault::Stall(M0))));
    // One transfer timeout of 1.5 s: a second would not have fitted.
    assert_eq!(r, Some(Err(failure(ErrorKind::Timeout))));
}

#[test]
fn removal_around_a_retry() {
    let run = |k| {
        let s = cci();
        let plan = Removal::after(k);
        let regs = Faulty::new(s.mmio(), &plan);
        let r = s
            .run_within(ms(5000), on_cci(&s, regs, None))
            .unwrap_or_else(|| panic!("hung at {k}"));
        match r {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
        plan.accesses()
    };
    let count = run(u64::MAX);
    eprintln!("focus retry over CCI: removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
