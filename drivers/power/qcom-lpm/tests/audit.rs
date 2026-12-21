//! Register ordering and surprise removal on every access boundary.
use hw::{Instant, Mmio};
use probe::{Faulty, Removal, audit};
use qcom_lpm::{Controller, Error, Limits, Request, regs::MAP};
use qcom_lpm_model::{Model, fixture::config};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut controller = Controller::<_, 2, 1>::new([Some(m)], config([3], 3))?;
        controller.start(&s)?;
        let t = Instant::from_nanos(20_000_000);
        for cpu in 0..2 {
            controller.begin(
                &s,
                &(),
                &(),
                Request::idle(
                    cpu,
                    Limits {
                        wake: Some(t),
                        ..Limits::ANY
                    },
                ),
            )?;
            controller.commit(&s, cpu, &(), &mut (), 0)?;
        }
        s.advance_to(t);
        controller.exit(&s, 0, &mut ())?;
        controller.exit(&s, 1, &mut ())?;
        controller.stop(&s)?;
        Ok(())
    })();
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
use hw::error::BusError;
use qcom_mpm_model::{IPC_BASE, map};
fn convert(e: qcom_mpm::Error) -> Error {
    if e.bus_kind() == hw::Kind::Gone {
        Error::Gone
    } else {
        qcom_lpm::Fault::Bus(e.bus_kind()).into()
    }
}

fn wake_run(plan: &Removal) -> (Sim<qcom_mpm_model::Model>, Result<(), Error>) {
    let s = Sim::new(qcom_mpm_model::Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut wake =
                qcom_mpm::Controller::new(m.window(0), m.window(IPC_BASE), qcom_mpm::Config::HOLI);
            wake.start(&s).map_err(convert)?;
            let mut controller =
                Controller::<hw::testing::ZeroMmio, 1, 1>::new([None], config([1], 1))?;
            controller.start(&s)?;
            let mut votes = rpm_model::Model::default();
            controller.begin(&s, &votes, &wake, Request::idle(0, Limits::ANY))?;
            controller
                .prepare_system(&s, &mut votes, &mut wake, Some(1000), 1)
                .await?;
            controller.commit(&s, 0, &votes, &mut wake, 0)?;
            controller.exit(&s, 0, &mut wake)?;
            controller.stop(&s)?;
            wake.stop(&s).await.map_err(convert)?;

            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn wake_sweep() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = wake_run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match wake_run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
