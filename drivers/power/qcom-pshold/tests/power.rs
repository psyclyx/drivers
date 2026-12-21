//! Route programming, cancellation, storage and terminal sequencing.
use hw::{
    Kind, NopHal,
    testing::ZeroMmio,
    time::{ms, us},
};
use qcom_pshold::{
    Action, Config, Controller, Error, Fault, Invalid, Mode, Pmic, Reason, Request, Routes, State,
    Storage, Timeouts, Trigger, Unsupported, wire,
};
use qcom_pshold_model::{Injection, Model, ModelConfig, PRIMARY, Pon, SECONDARY, windows};
use sim::{DMA_BASE, Sim};
use spmi_model::Injection as BusFault;
const REBOOT: Request = Request::reboot(Some(Reason::Bootloader), false, true);
#[test]
fn secondary() {
    let cfg = ModelConfig::default();
    let mut bus = cfg.bus();
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let follower = Pmic {
        page: SECONDARY,
        hold: Routes {
            hard: None,
            ..Routes::LINUX
        },
        resin: Some(Routes {
            hard: Some(Action::DvddHard),
            ..Routes::LINUX
        }),
    };
    let mut controller = Controller::new(
        hold,
        imem,
        Storage::spare(PRIMARY, false),
        Config {
            pmics: [Pmic::new(PRIMARY), follower],
            timeouts: Timeouts::LINUX,
        },
    )
    .unwrap();
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    assert_eq!(
        sim.run(controller.causes(&mut bus, &sim, 1)),
        Err(Unsupported::Gen3.into())
    );
    let at = sim.now();
    sim.run(controller.prepare(&mut bus, &sim, REBOOT)).unwrap();
    assert_eq!(sim.now().since(at), us(1500));
    let q = bus.target::<Pon>(SECONDARY).unwrap();
    assert_eq!(q.route(), [0x91, 0x19]);
    assert_eq!(q.page[0x46], 0x98);
    assert_eq!(q.page[0x47], 0x99);
    assert!(q.valid);
    let p = bus.target::<Pon>(PRIMARY).unwrap();
    assert_eq!(
        p.writes,
        [(0x5b, 0x19), (0x5a, 0x97), (0x5b, 0x99), (0x8f, 5)]
    );
    sim.run(controller.stop(&mut bus, &sim)).unwrap();
    assert_eq!(controller.state(), State::Stopped);
    let q = bus.target::<Pon>(SECONDARY).unwrap();
    assert_eq!(q.route(), [0x91, 0x99]);
    assert_eq!(q.page[0x46], 0x91);
    assert!(q.valid);
}
#[test]
fn cancel_in_delay() {
    let mut bus = ModelConfig::default().bus();
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let mut controller = Controller::new(
        hold,
        imem,
        Storage::spare(PRIMARY, false),
        Config::single(PRIMARY),
    )
    .unwrap();
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    assert!(
        sim.run_within(us(200), controller.prepare(&mut bus, &sim, REBOOT))
            .is_none()
    );
    assert_eq!(controller.state(), State::Preparing);
    assert_eq!(controller.request(), Some(REBOOT));
    assert_eq!(bus.target::<Pon>(PRIMARY).unwrap().route(), [0x91, 0x19]);
    let mut scm = scm_model::Model::default();
    assert_eq!(
        sim.run(controller.issue(&mut scm, &sim)),
        Err(Invalid::State.into())
    );
    assert_eq!(scm.calls.len(), 0);
    assert_eq!(
        sim.run(controller.prepare(&mut bus, &sim, Request::SHUTDOWN)),
        Err(Invalid::State.into())
    );
    assert!(
        sim.run_within(us(200), controller.cancel(&mut bus, &sim))
            .is_none()
    );
    assert_eq!(controller.state(), State::Restoring);
    sim.run(controller.cancel(&mut bus, &sim)).unwrap();
    assert_eq!(controller.request(), None);
    let p = bus.target::<Pon>(PRIMARY).unwrap();
    assert_eq!(p.route(), [0x91, 0x99]);
    assert!(p.valid);
    sim.run(controller.prepare(&mut bus, &sim, REBOOT)).unwrap();
    assert_eq!(controller.state(), State::Armed);
}
#[test]
fn readback_and_replay() {
    let cfg = ModelConfig::default();
    let mut bus = cfg.bus();
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let mut controller = Controller::new(
        hold,
        imem,
        Storage::spare(PRIMARY, false),
        Config::single(PRIMARY),
    )
    .unwrap();
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    bus.target::<Pon>(PRIMARY)
        .unwrap()
        .page
        .inject(BusFault::Ignore(0x5a));
    assert_eq!(
        sim.run(controller.prepare(&mut bus, &sim, REBOOT)),
        Err(Fault::Field(0x5a).into())
    );
    sim.with_device(|d, _| d.inject(Injection::IgnoreReason));
    assert_eq!(
        sim.run(controller.prepare(&mut bus, &sim, REBOOT)),
        Err(Fault::Imem.into())
    );
    bus.target::<Pon>(PRIMARY)
        .unwrap()
        .page
        .inject(BusFault::Ignore(0x8f));
    assert_eq!(
        sim.run(controller.prepare(&mut bus, &sim, REBOOT)),
        Err(Fault::Reason.into())
    );
    bus.target::<Pon>(PRIMARY)
        .unwrap()
        .page
        .inject(BusFault::Write(0x5b, Kind::Timeout));
    assert_eq!(
        sim.run(controller.cancel(&mut bus, &sim)),
        Err(Fault::Bus(Kind::Timeout).into())
    );
    assert_eq!(controller.state(), State::Restoring);
    sim.run(controller.cancel(&mut bus, &sim)).unwrap();
    assert_eq!(sim.with_device(|d, _| d.word), cfg.word);
    assert_eq!(bus.target::<Pon>(PRIMARY).unwrap().page[0x8f], cfg.spare);
    bus.target::<Pon>(PRIMARY).unwrap().page.vanish();
    assert_eq!(
        sim.run(controller.prepare(&mut bus, &sim, REBOOT)),
        Err(Error::Gone)
    );
    assert_eq!(controller.state(), State::Running);
}
#[test]
fn sdam() {
    use qpnp::monitor::Sdam;
    use qpnp_model::{Page, SDAM};
    let mut bus = ModelConfig::default().bus().with(SDAM, Page::new(SDAM));
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let mut page = sim.run(Sdam::probe(&mut bus, &sim, SDAM)).unwrap();
    sim.run(page.write(&mut bus, &sim, 0x48, &[0x58, 0x80]))
        .unwrap();
    let storage = Storage::cell(page, nvmem::Cell::bytes(0x48, 1).unwrap()).unwrap();
    let mut controller = Controller::new(hold, imem, storage, Config::single(PRIMARY)).unwrap();
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    sim.run(controller.prepare(&mut bus, &sim, REBOOT)).unwrap();
    let page = bus.target::<Page>(SDAM).unwrap();
    assert_eq!((page.reg(0x48), page.reg(0x49)), (2, 128));
    assert_eq!(
        bus.target::<Pon>(PRIMARY).unwrap().page[0x8f],
        ModelConfig::default().spare
    );
    sim.run(controller.stop(&mut bus, &sim)).unwrap();
    assert_eq!(bus.target::<Page>(SDAM).unwrap().reg(0x48), 0x58);
}
#[test]
fn latches() {
    let mut bus = ModelConfig::default().bus();
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let mut controller =
        Controller::new(hold, imem, Storage::none(), Config::single(PRIMARY)).unwrap();
    let page = &mut bus.target::<Pon>(PRIMARY).unwrap().page;
    for (index, v) in [
        (0xc0, 1),
        (0xc2, 2),
        (0xc5, 4),
        (0xc7, 8),
        (0xc8, 16),
        (0xc9, 32),
        (0xca, 64),
        (0x80, 0x81),
    ] {
        page[index] = v;
    }
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    let v = sim.run(controller.causes(&mut bus, &sim, 0)).unwrap();
    assert_eq!(
        (v.on, v.warm, v.off, v.class, v.fault, v.stage3),
        (1, 2, 4, 8, 0x2010, 64)
    );
    sim.run(controller.trigger(&mut bus, &sim, Trigger::UsbCharger, true))
        .unwrap();
    sim.run(controller.trigger(&mut bus, &sim, Trigger::MomentaryLoss, true))
        .unwrap();
    sim.run(controller.watchdog(&mut bus, &sim, true)).unwrap();
    let page = &bus.target::<Pon>(PRIMARY).unwrap().page;
    assert_eq!((page[0x80], page[0x7f], page[0x57]), (0x91, 128, 128));
}
#[test]
fn irreversible() {
    let cfg = ModelConfig::default();
    let mut bus = cfg.bus();
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let mut config = Config::single(PRIMARY);
    config.timeouts.shutdown = ms(20);
    let mut controller = Controller::new(hold, imem, Storage::none(), config).unwrap();
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    let mut scm = scm_model::Model::default();
    scm.replies.push_back(Err(Kind::Unsupported));
    sim.with_device(|d, _| d.inject(Injection::Stuck));
    sim.run(controller.prepare(&mut bus, &sim, Request::SHUTDOWN))
        .unwrap();
    let p = bus.target::<Pon>(PRIMARY).unwrap();
    assert_eq!(p.route(), [0x94, 0x99]);
    sim.run(controller.issue(&mut scm, &sim)).unwrap();
    assert_eq!(controller.state(), State::Issued);
    assert_eq!(
        sim.run(controller.cancel(&mut bus, &sim)),
        Err(Invalid::State.into())
    );
    assert_eq!(
        sim.run(controller.issue(&mut scm, &sim)),
        Err(Invalid::State.into())
    );
    assert_eq!(scm.calls, [wire::deassert()]);
    assert_eq!(sim.with_device(|d, _| d.issued.clone()), [cfg.word]);
    assert!(sim.events().iter().any(|e| e.contains("ignored Firmware")));
    let at = sim.now();
    assert!(sim.run_within(ms(8), controller.wait(&sim)).is_none());
    assert_eq!(sim.run(controller.wait(&sim)), Err(Fault::Returned.into()));
    assert_eq!(sim.now().since(at), ms(20));
    assert_eq!(
        sim.run(controller.start(&mut bus, &sim)),
        Err(Invalid::State.into())
    );
}
#[test]
fn invalid() {
    let p = Pmic::new(PRIMARY);
    assert!(matches!(
        Controller::new(
            ZeroMmio,
            ZeroMmio,
            Storage::none(),
            Config {
                pmics: [p, p],
                timeouts: Timeouts::LINUX
            }
        ),
        Err(Error::Invalid(Invalid::Pmic))
    ));
    let mut cfg = Config::single(PRIMARY);
    cfg.pmics[0].hold.shutdown = None;
    let mut bus = ModelConfig::default().bus();
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mmio = sim.mmio();
    let (hold, imem) = windows(&mmio);
    let mut controller = Controller::new(hold, imem, Storage::none(), cfg).unwrap();
    sim.run(controller.start(&mut bus, &sim)).unwrap();
    assert_eq!(
        sim.run(controller.prepare(
            &mut bus,
            &sim,
            Request {
                mode: Mode::Shutdown,
                ..REBOOT
            }
        )),
        Err(Invalid::Request.into())
    );
    assert_eq!(
        sim.run(controller.prepare(&mut bus, &sim, Request::SHUTDOWN)),
        Err(Invalid::Route.into())
    );
    assert_eq!(bus.target::<Pon>(PRIMARY).unwrap().writes.len(), 0);
}
#[test]
fn send() {
    let mut controller = Controller::new(
        ZeroMmio,
        ZeroMmio,
        Storage::spare(PRIMARY, false),
        Config::single(PRIMARY),
    )
    .unwrap();
    let h = NopHal;
    let mut bus =
        qcom_spmi::Controller::new(qcom_spmi_model::windows(&ZeroMmio), qcom_spmi::Config::HOLI);
    let mut scm = scm_model::Model::default();
    {
        let f = controller.start(&mut bus, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = controller.prepare(&mut bus, &h, REBOOT);
        hw::testing::assert_send(&f);
        println!("prepare {}", size_of_val(&f));
    }
    {
        let f = controller.cancel(&mut bus, &h);
        hw::testing::assert_send(&f);
        println!("cancel {}", size_of_val(&f));
    }
    {
        let f = controller.issue(&mut scm, &h);
        hw::testing::assert_send(&f);
        println!("issue {}", size_of_val(&f));
    }
    {
        let f = controller.wait(&h);
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
}
