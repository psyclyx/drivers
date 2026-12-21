//! Handoff, reversible multi-core updates and lost acknowledgements.
use hw::{Kind, NopHal as H, hal::block_on};
use qcom_core_hang::{
    Change, Config, Controller, Error, Fault, Invalid, Registers, Settings, State,
};
use qcom_core_hang_model::{Bank, Injection, Model, ModelConfig};
const A: Registers = Registers {
    threshold: 0x28,
    config: 0x1_0000_0020,
};
const B: Registers = Registers {
    threshold: 0x10e0,
    config: 0x1000,
};
const INITIAL: [Bank; 2] = [
    Bank {
        regs: A,
        control: 0x8004_1773,
        threshold: 0x1000,
    },
    Bank {
        regs: B,
        control: 0x24,
        threshold: 0,
    },
];
const CFG: Config<3> = Config {
    cpus: [Some(A), None, Some(B)],
};
const UPDATE: Change = Change {
    event: Some(6),
    enabled: Some(true),
    threshold: Some(9000),
};
const NEW: Settings = Settings {
    event: 6,
    enabled: true,
    threshold: 9000,
};
fn setup() -> (Controller<3>, Model) {
    (
        Controller::new(CFG).unwrap(),
        Model::new(ModelConfig {
            banks: INITIAL.to_vec(),
        }),
    )
}
fn run<F: Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}

#[test]
fn observe_and_change() {
    let (mut c, mut m) = setup();
    assert_eq!(c.config(), &CFG);
    assert_eq!(m.calls.len(), 0);
    assert!(run(c.apply(&mut m, &H, UPDATE)).is_err());
    run(c.start(&mut m, &H)).unwrap();
    assert!(m.calls.iter().all(|r| r.command == scm::service::IO_READ));
    for cpu in [1, 3, usize::MAX] {
        assert_eq!(
            run(c.sample(&mut m, &H, cpu)),
            Err(Error::Invalid(Invalid::Cpu))
        );
        assert_eq!(c.target(cpu), None);
    }
    for (idx, bank) in INITIAL.iter().enumerate() {
        let cpu = idx * 2;
        assert_eq!(run(c.sample(&mut m, &H, cpu)).unwrap(), bank.settings());
        assert_eq!(c.target(cpu), Some(bank.settings()));
    }
    let n = m.calls.len();
    for change in [
        Change::default(),
        Change {
            threshold: Some(0),
            ..UPDATE
        },
        Change {
            event: Some(16),
            ..UPDATE
        },
        Change {
            enabled: Some(true),
            ..Change::default()
        },
    ] {
        assert!(run(c.apply(&mut m, &H, change)).is_err());
        assert_eq!(m.calls.len(), n);
        assert_eq!(c.state(), State::Running);
    }
    assert_eq!(c.target(0), Some(INITIAL[0].settings()));
    run(c.apply(&mut m, &H, UPDATE)).unwrap();
    let n = m.calls.len();
    run(c.apply(&mut m, &H, UPDATE)).unwrap();
    assert_eq!(m.calls.len() - n, 4);
    assert!(
        m.calls[n..]
            .iter()
            .all(|r| r.command == scm::service::IO_READ)
    );
    for cpu in [0, 2] {
        assert_eq!(run(c.sample(&mut m, &H, cpu)).unwrap(), NEW);
    }
    m.banks[0].control = 0x4000;
    m.banks[1].threshold = 0;
    run(c.recover(&mut m, &H)).unwrap();
    assert_eq!(m.banks[0].control, 0x4062);
    assert_eq!(m.banks[1].settings(), NEW);
    run(c.apply(
        &mut m,
        &H,
        Change {
            threshold: Some(u32::MAX),
            ..Change::default()
        },
    ))
    .unwrap();
    assert_eq!(run(c.sample(&mut m, &H, 0)).unwrap().threshold, u32::MAX);
    run(c.stop(&mut m, &H)).unwrap();
    assert_eq!(m.banks[0].control, 0x4072);
    assert_eq!(m.banks[0].settings(), INITIAL[0].settings());
    assert_eq!(m.banks[1], INITIAL[1]);
    assert_eq!(c.target(0), None);
    assert_eq!(c.state(), State::Stopped);
    assert!(m.valid);
}

#[test]
fn lost_and_rejected_calls() {
    let (mut c, mut m) = setup();
    run(c.start(&mut m, &H)).unwrap();
    run(c.apply(&mut m, &H, UPDATE)).unwrap();
    run(c.stop(&mut m, &H)).unwrap();
    let len = m.calls.len();
    for failure in [Injection::Lost, Injection::Reject(Kind::Device)] {
        for ip in 0..len {
            let (mut c, mut m) = setup();
            m.inject(ip, failure);
            let handoff = run(c.start(&mut m, &H));
            if handoff.is_err() {
                assert_eq!(c.state(), State::Starting);
                run(c.start(&mut m, &H)).unwrap();
            }
            let apply = run(c.apply(&mut m, &H, UPDATE));
            if apply.is_err() {
                assert_eq!(c.state(), State::Updating);
                assert_eq!(c.target(2), Some(NEW));
                run(c.recover(&mut m, &H)).unwrap();
            }
            assert!(m.banks.iter().all(|b| b.settings() == NEW));
            let stop = run(c.stop(&mut m, &H));
            if stop.is_err() {
                assert_eq!(c.state(), State::Stopping);
                assert_eq!(c.target(2), Some(INITIAL[1].settings()));
                run(c.stop(&mut m, &H)).unwrap();
            }
            assert_eq!(
                [handoff, apply, stop]
                    .into_iter()
                    .filter(Result::is_err)
                    .count(),
                1
            );
            assert_eq!(m.banks, INITIAL);
            assert!(m.valid);
        }
    }
    println!("{len} calls");
}

#[test]
fn ignored_writes() {
    for index in [2, 4, 6, 10, 12] {
        let (mut c, mut m) = setup();
        run(c.start(&mut m, &H)).unwrap();
        m.inject(index, Injection::Ignore);
        assert_eq!(
            run(c.apply(&mut m, &H, UPDATE)),
            Err(Error::Device(Fault::Readback(if index < 8 {
                0
            } else {
                2
            })))
        );
        run(c.stop(&mut m, &H)).unwrap();
        assert_eq!(m.banks, INITIAL);
        assert!(m.valid);
    }
}

#[test]
fn gone() {
    let (mut c, mut m) = setup();
    m.vanish();
    assert_eq!(run(c.start(&mut m, &H)), Err(Error::Gone));
    run(c.stop(&mut m, &H)).unwrap();
    assert_eq!(m.calls.len(), 1);
}

#[test]
fn audit() {
    use qcom_scm_model::fixture::{exercise, kind, sweep};
    let n = sweep(&async |s, plan| {
        let (mut c, mut m) = setup();
        s.with_device(|d, _| {
            d.respond_with(move |_, req| {
                (req.command != scm::service::INFO_AVAILABLE).then(|| m.respond(req).unwrap())
            });
        });
        exercise(s, plan, async |svc| {
            c.start(svc, s).await.map_err(kind)?;
            c.apply(svc, s, UPDATE).await.map_err(kind)?;
            assert_eq!(c.sample(svc, s, 2).await.map_err(kind)?, NEW);
            c.stop(svc, s).await.map_err(kind)?;
            Ok(())
        })
        .await
    });
    println!("{n} accesses");
}

#[test]
fn futures() {
    let (mut c, mut m) = setup();
    {
        let f = c.start(&mut m, &H);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.apply(&mut m, &H, UPDATE);
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = c.recover(&mut m, &H);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut m, &H);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

/// A transport that yields once before accepting each command.
struct Deferred<'a>(&'a mut Model);
impl scm::Scm for Deferred<'_> {
    type Error = Kind;
    async fn call<T: hw::Hal + ?Sized>(
        &mut self,
        _: &T,
        r: &scm::Request,
    ) -> Result<scm::Reply, Kind> {
        let mut first = true;
        core::future::poll_fn(|cx| {
            if core::mem::take(&mut first) {
                cx.waker().wake_by_ref();
                core::task::Poll::Pending
            } else {
                core::task::Poll::Ready(())
            }
        })
        .await;
        self.0.respond(r)
    }
}
#[test]
fn cancellation() {
    for at in 0..14 {
        let (mut c, mut m) = setup();
        run(c.start(&mut m, &H)).unwrap();
        {
            let mut service = Deferred(&mut m);
            let mut f = core::pin::pin!(c.apply(&mut service, &H, UPDATE));
            for _ in 0..=at {
                assert!(hw::exec::step(f.as_mut()).is_pending());
            }
        }
        assert_eq!(c.state(), State::Updating);
        if at % 2 == 0 {
            run(c.recover(&mut m, &H)).unwrap();
            assert!(m.banks.iter().all(|b| b.settings() == NEW));
        }
        run(c.stop(&mut m, &H)).unwrap();
        assert_eq!(m.banks, INITIAL);
        assert!(m.valid);
    }
}
