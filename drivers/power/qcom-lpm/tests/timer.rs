//! RIMPS handoff, failed timer transitions and peer wakeup.
use hw::{Instant, Mmio};
use qcom_lpm::{
    Controller, Error, Fault, Invalid, Limits, Request,
    regs::{TIMER_CTRL, TIMER_THRESHOLD},
};
use qcom_lpm_model::{Injection, Model, ModelConfig, fixture::config};
use sim::{DMA_BASE, Sim};

fn timer(threshold: u32) -> Sim<Model> {
    Sim::new(
        Model::new(ModelConfig {
            threshold,
            control: 0x20,
            pending: false,
        }),
        DMA_BASE,
    )
}

fn request(cpu: usize) -> Request {
    Request::idle(
        cpu,
        Limits {
            wake: Some(Instant::from_nanos(10_000_000)),
            ..Limits::ANY
        },
    )
}

#[test]
fn threshold_handoff() {
    let first = timer(11);
    let second = timer(22);
    let mut ctrl =
        Controller::<_, 2, 2>::new([Some(first.mmio()), Some(second.mmio())], config([1, 2], 3))
            .unwrap();
    second.with_device(|device, _| device.inject(Some(Injection::DropThreshold)));
    assert_eq!(ctrl.start(&first), Err(Error::Device(Fault::Timer(1))));
    assert_eq!(first.mmio().read(TIMER_THRESHOLD), 4800);
    assert_eq!(second.mmio().read(TIMER_THRESHOLD), 22);
    assert_eq!(ctrl.start(&first), Err(Invalid::State.into()));
    assert_eq!(
        ctrl.begin(&first, &(), &(), request(0)),
        Err(Invalid::State.into())
    );
    second.with_device(|device, _| device.inject(None));
    ctrl.stop(&first).unwrap();
    assert_eq!(first.mmio().read(TIMER_THRESHOLD), 11);
    assert_eq!(second.mmio().read(TIMER_THRESHOLD), 22);

    ctrl.start(&first).unwrap();
    second.with_device(|device, _| device.inject(Some(Injection::DropThreshold)));
    assert_eq!(ctrl.stop(&first), Err(Error::Device(Fault::Timer(1))));
    assert_eq!(
        ctrl.begin(&first, &(), &(), request(1)),
        Err(Invalid::State.into())
    );
    second.with_device(|device, _| device.inject(None));
    ctrl.stop(&first).unwrap();
    assert_eq!(first.mmio().read(TIMER_THRESHOLD), 11);
    assert_eq!(second.mmio().read(TIMER_THRESHOLD), 22);
}

#[test]
fn inherited_full_width_threshold() {
    let first = timer(u32::MAX);
    let mut ctrl = Controller::<_, 1, 1>::new([Some(first.mmio())], config([1], 1)).unwrap();
    ctrl.start(&first).unwrap();
    ctrl.stop(&first).unwrap();
    assert_eq!(first.mmio().read(TIMER_THRESHOLD), u32::MAX);
}

#[test]
fn request_needs_timer_enable() {
    let first = timer(0);
    let mut ctrl = Controller::<_, 1, 1>::new([Some(first.mmio())], config([1], 1)).unwrap();
    ctrl.start(&first).unwrap();
    ctrl.begin(&first, &(), &(), request(0)).unwrap();
    first.with_device(|device, _| device.inject(Some(Injection::DropControl(true))));
    assert_eq!(
        ctrl.commit(&first, 0, &(), &mut (), 0),
        Err(Error::Device(Fault::Timer(0)))
    );
    assert_eq!(first.mmio().read(TIMER_CTRL), 0x20);
    assert!(first.with_device(|device, _| device.deadline()).is_none());
    ctrl.exit(&first, 0, &mut ()).unwrap();
    first.with_device(|device, _| device.inject(None));
    ctrl.begin(&first, &(), &(), request(0)).unwrap();
    ctrl.commit(&first, 0, &(), &mut (), 0).unwrap();
    assert_eq!(first.mmio().read(TIMER_CTRL), 0x21);
    ctrl.exit(&first, 0, &mut ()).unwrap();
    ctrl.stop(&first).unwrap();
    assert_eq!(first.with_device(|device, _| device.errors), 0);
}

#[test]
fn wake_cancels_a_peer_even_when_timer_disable_fails() {
    let first = timer(1);
    let second = timer(2);
    let mut ctrl =
        Controller::<_, 2, 2>::new([Some(first.mmio()), Some(second.mmio())], config([1, 2], 3))
            .unwrap();
    ctrl.start(&first).unwrap();
    ctrl.begin(&first, &(), &(), request(0)).unwrap();
    ctrl.commit(&first, 0, &(), &mut (), 0).unwrap();
    ctrl.begin(&first, &(), &(), request(1)).unwrap();
    first.with_device(|device, _| device.inject(Some(Injection::DropControl(false))));
    assert_eq!(
        ctrl.exit(&first, 0, &mut ()),
        Err(Error::Device(Fault::Timer(0)))
    );
    assert_eq!(first.mmio().read(TIMER_CTRL), 0x21);
    assert_eq!(ctrl.idle(), 3);
    assert_eq!(
        ctrl.commit(&first, 1, &(), &mut (), 0),
        Err(Invalid::State.into())
    );
    ctrl.exit(&first, 1, &mut ()).unwrap();
    assert_eq!(
        ctrl.begin(&first, &(), &(), request(1)),
        Err(Invalid::State.into())
    );
    first.with_device(|device, _| device.inject(None));
    ctrl.exit(&first, 0, &mut ()).unwrap();
    assert_eq!(first.mmio().read(TIMER_CTRL), 0x20);
    assert_eq!(ctrl.idle(), 0);
    ctrl.stop(&first).unwrap();
}

#[test]
fn single_wake_snapshot_when_a_group_stays_armed() {
    use qcom_lpm::State;
    use qcom_mpm::{Config, Pin, Trigger};
    use qcom_mpm_model::IPC_BASE;

    for first_retry in [0, 1] {
        let mpm = Sim::new(qcom_mpm_model::Model::default(), DMA_BASE);
        let device = mpm.mmio();
        let mut wake =
            qcom_mpm::Controller::new(device.window(0), device.window(IPC_BASE), Config::HOLI);
        wake.start(&mpm).unwrap();
        let pin = Pin::new(17).unwrap();
        mpm.run(wake.configure(&mpm, pin, Trigger::Rising, true))
            .unwrap();
        let mut votes = rpm_model::Model::default();

        let first = timer(1);
        let second = timer(2);
        let mut ctrl = Controller::<_, 2, 2>::new(
            [Some(first.mmio()), Some(second.mmio())],
            config([1, 2], 3),
        )
        .unwrap();
        ctrl.start(&mpm).unwrap();
        for cpu in 0..2 {
            let plan = ctrl.begin(&mpm, &votes, &wake, request(cpu)).unwrap();
            assert_eq!(plan.notify, cpu == 1);
            if plan.notify {
                mpm.run(ctrl.prepare_system(&mpm, &mut votes, &mut wake, Some(12_345), 1))
                    .unwrap();
            }
            ctrl.commit(&mpm, cpu, &votes, &mut wake, 0).unwrap();
        }
        assert_eq!(ctrl.state(), State::Sleeping);
        mpm.with_device(|device, _| device.input(pin, true));
        first.with_device(|device, _| device.inject(Some(Injection::DropControl(false))));
        assert_eq!(
            ctrl.exit(&mpm, 0, &mut wake),
            Err(Error::Device(Fault::Timer(0)))
        );
        assert_eq!(ctrl.state(), State::Waking);
        assert_eq!(wake.state(), qcom_mpm::State::Sleeping);
        first.with_device(|device, _| device.inject(None));
        let event = ctrl.exit(&mpm, first_retry, &mut wake).unwrap().unwrap();
        assert_eq!(event.replay().collect::<Vec<_>>(), [pin]);
        assert_eq!(wake.state(), qcom_mpm::State::Ready);
        if first_retry == 1 {
            assert_eq!(ctrl.state(), State::Interrupted);
        }
        assert_eq!(ctrl.exit(&mpm, 1 - first_retry, &mut wake).unwrap(), None);
        assert_eq!(ctrl.state(), State::Running);
        assert_eq!(first.mmio().read(TIMER_CTRL), 0x20);
        assert_eq!(second.mmio().read(TIMER_CTRL), 0x20);
        ctrl.stop(&mpm).unwrap();
        mpm.run(wake.stop(&mpm)).unwrap();
    }
}
