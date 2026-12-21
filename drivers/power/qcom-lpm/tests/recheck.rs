//! The final idle lock must see both a complete vote set and a current timer.
use hw::{Mmio, testing::ZeroMmio};
use ipc_model::Boot;
use qcom_lpm::{Controller, Invalid, Limits, Request, State};
use qcom_lpm_model::fixture::config;
use qcom_mpm_model::{IPC_BASE, Model};
use rpm::{Resource, Rpm, Set, Vote, sleep::Votes};
use sim::{DMA_BASE, Sim, trace};

#[test]
fn failed_refresh_invalidates_the_old_compare() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let regs = h.mmio();
    let mut wake = qcom_mpm::Controller::new(
        regs.window(0),
        regs.window(IPC_BASE),
        qcom_mpm::Config::HOLI,
    );
    wake.start(&h).unwrap();
    let mut scratch = [0; 128];
    let mut slots = [qcom_rpm::SleepSlot::<1>::EMPTY; 1];
    let mut rpm = qcom_rpm::Controller::new(
        qcom_rpm::Config {
            defer_sleep: true,
            ..qcom_rpm_model::CONFIG
        },
        &mut scratch,
        &mut slots,
    )
    .unwrap();
    rpm.start(&h).unwrap();
    let mut fw = Boot::new(qcom_rpm_model::Firmware::default(), 1);
    let mut c = Controller::<ZeroMmio, 1, 1>::new([None], config([1], 1)).unwrap();
    c.start(&h).unwrap();
    let mut votes = rpm.bus(&mut fw);
    let req = Request::idle(0, Limits::ANY);
    assert!(c.begin(&h, &votes, &wake, req).unwrap().notify);
    h.run(c.prepare_system(&h, &mut votes, &mut wake, Some(18000), 1))
        .unwrap();
    h.run(votes.vote(
        &h,
        Set::Sleep,
        Resource::new(*b"busa", 0),
        &[Vote::word(1, 19200)],
    ))
    .unwrap();
    assert_eq!(
        h.run(c.prepare_system(&h, &mut votes, &mut wake, Some(12000), 0)),
        Err(Invalid::Busy.into())
    );

    // An independent flush is insufficient. The earlier deadline also
    // needs to reach the MPM request image.
    assert_eq!(votes.flush(1), Ok(0));
    assert_eq!(
        c.commit(&h, 0, &votes, &mut wake, 0),
        Err(Invalid::State.into())
    );
    assert_eq!(trace::count_writes(&h.records(), IPC_BASE), 0);
    assert_eq!(c.state(), State::Preparing);
    h.run(c.prepare_system(&h, &mut votes, &mut wake, Some(12000), 1))
        .unwrap();
    c.commit(&h, 0, &votes, &mut wake, 0).unwrap();
    assert_eq!(h.with_device(|m, _| m.deadline()), 12000);
    c.exit(&h, 0, &mut wake).unwrap();

    // Even an empty vote table must retain the boot identity between
    // preparation and the final doorbell.
    assert!(c.begin(&h, &votes, &wake, req).unwrap().notify);
    h.run(c.prepare_system(&h, &mut votes, &mut wake, Some(15000), 1))
        .unwrap();
    fw.generation = Some(2);
    let stale = rpm.bus(&mut fw);
    assert_eq!(
        c.commit(&h, 0, &stale, &mut wake, 0),
        Err(Invalid::Busy.into())
    );
    c.exit(&h, 0, &mut wake).unwrap();
    assert_eq!(trace::count_writes(&h.records(), IPC_BASE), 1);
    assert_eq!(wake.state(), qcom_mpm::State::Ready);
    c.stop(&h).unwrap();
    h.run(wake.stop(&h)).unwrap();
}
