//! Register ordering and surprise removal on every access boundary.
use adapter::regs::HSI2C;
use exynos_usi as adapter;
use exynos_usi_model::{ModelConfig, UsiModel};
use max77779::{
    Charger, Controller, Direction, Error, Gauge, Pin, Scratch, Sense, Timeouts,
    calibration::Retries,
};
use max77779_model::{CHG, FG, LIMITS, NV, PMIC, SP, pack};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const CFG: adapter::Config = exynos_usi_model::I2C_CONFIG;
fn model(op: u8) -> UsiModel {
    let mut dev = UsiModel::new(ModelConfig {
        protocol: CFG.protocol,
    });
    dev.i2c = if op == 6 {
        max77779_model::firmware::Model::new(image_config()).bus()
    } else if op == 13 {
        max77779_model::ModelConfig {
            pending: max77779::Source::Gpio.bit(),
            gpio: 1 << 4,
            por: false,
        }
        .bus()
    } else {
        max77779_model::ModelConfig::default().bus()
    };
    if matches!(op, 16 | 17) {
        let mut cfg = at24_model::ModelConfig::new(i2c::Addr::new(0x54), at24::Chip::C08, 16);
        if op == 16 {
            cfg.fill = 1;
        }
        cfg.cycle = hw::time::ms(0);
        at24_model::install(&mut dev.i2c, cfg).unwrap();
    }
    if op == 9 {
        let bank = &mut dev
            .i2c
            .target_mut::<max77779_model::ByteBank>(PMIC.addr)
            .unwrap()
            .device;
        bank.reg[0x30] = 1;
        bank.droop([true; 4]);
    }
    if op == 15 {
        dev.i2c
            .target_mut::<max77779_model::WordBank>(FG)
            .unwrap()
            .device
            .reg[0xe0] = 128;
        max77779_model::intb(&mut dev.i2c);
    }
    if op == 14 {
        dev.i2c
            .target_mut::<max77779_model::ByteBank>(CHG)
            .unwrap()
            .device
            .reg[0xb1] = 0x10;
        max77779_model::intb(&mut dev.i2c);
    }
    if op == 8 {
        dev.i2c = dev.i2c.with(
            max77759_model::ADDRESS,
            max77759_model::Target::new(max77759_model::Port::default()),
        );
    }
    dev
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal, op: u8) -> (Sim<UsiModel>, Result<(), Error>) {
    let s = Sim::new(model(op), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(3500), async {
            let mut b = adapter::Controller::new(m, CFG).map_err(transport)?;
            b.start(&s).await.map_err(transport)?;
            match op {
                0 => {
                    let mut p = Controller::new(PMIC);
                    p.start(&mut b, &s).await?;
                    let pin = Pin::new(3).unwrap();
                    p.configure(&mut b, &s, pin, Direction::Output(false), gpio::Bias::Up)
                        .await?;
                    p.set(&mut b, &s, pin, true).await?;
                    p.level(&mut b, &s, pin).await?;
                    let pending = p.pending(&mut b, &s).await?;
                    p.ack(&mut b, &s, pending).await?;
                    p.stop(&mut b, &s).await?;
                }
                1 => {
                    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
                    gauge.sample(&mut b, &s).await?;
                    gauge.ack(&mut b, &s, 128).await?;
                }
                2 => {
                    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
                    gauge
                        .load(&mut b, &s, NV, (3, 8), &pack(), Retries::LINUX)
                        .await?;
                }
                3 => {
                    let mut c = Charger::new(CHG);
                    c.configure(&mut b, &s, LIMITS).await?;
                    c.enable(&mut b, &s).await?;
                    c.status(&mut b, &s).await?;
                    c.stop(&mut b, &s).await?;
                }
                4 => {
                    let mut a = Scratch::new(SP, 253, 8)?;
                    a.write(&mut b, &s, 0, &[1, 2, 3, 4]).await?;
                    a.read(&mut b, &s, 0, &mut [0; 4]).await?;
                }
                5 => {
                    let mut vi = max77779::vimon::Monitor::new(max77779_model::VI);
                    vi.start(&mut b, &s, 1, 3).await?;
                    vi.capture(&mut b, &s, &mut [0; 12]).await?;
                    vi.stop(&mut b, &s).await?;
                }
                6 => {
                    use max77779::firmware::{Config, Image, Updater};
                    let mut main = Controller::new(PMIC);
                    main.start(&mut b, &s).await?;
                    let mut fg = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
                    let mut vi = max77779::vimon::Monitor::new(max77779_model::VI);
                    let mut chg = Charger::new(CHG);
                    let mut fwu = Updater::new(
                        &mut main,
                        &mut fg,
                        &mut chg,
                        &mut vi,
                        Config::linux(max77779::Input::Wired),
                    )?;
                    let bytes = image_config().image();
                    let info = fwu.update(&mut b, &s, Image::parse(&bytes)?).await?;
                    assert_eq!(info.version, (3, 9));
                }
                7 => {
                    use max77779::protection::{Overcurrent, Timeouts as Policy};
                    let mut c = Charger::new(CHG);
                    c.set_overcurrent(
                        &mut b,
                        &s,
                        Overcurrent {
                            warn_ua: 420_000,
                            limit_ua: 1_100_000,
                            debounce: 3,
                            watchdog: true,
                            enable: true,
                        },
                    )
                    .await?;
                    c.watchdog(&mut b, &s, true).await?;
                    c.topoff(&mut b, &s, 250, 1200).await?;
                    c.configure(&mut b, &s, LIMITS).await?;
                    c.enable(&mut b, &s).await?;
                    c.set_current(&mut b, &s, 800_000, Policy::LINUX).await?;
                    c.kick(&mut b, &s).await?;
                    c.stop(&mut b, &s).await?;
                }
                8 => {
                    use max77779::paths::{Boost, Config, Route, Router, Switch, Timeouts};
                    let mut tc = max77759::Controller::new(max77759_model::CONFIG);
                    tc.start(&mut b, &s).await.map_err(|e| {
                        assert_eq!(e, max77759::Error::Gone);
                        Error::Gone
                    })?;
                    let mut cfg = Config::new(Timeouts::LINUX);
                    cfg.bind(
                        Switch::External,
                        gpio::Line {
                            pin: (),
                            active_low: false,
                        },
                    )?;
                    let mut router = Router::new(Charger::new(CHG), cfg);
                    router
                        .set(&mut tc, &mut b, &s, Route::Usb(Boost::External, None))
                        .await?;
                    router.stop(&mut tc, &mut b, &s).await?;
                }
                9 => {
                    use max77779::droop::Cause;
                    let mut c = Controller::new(PMIC);
                    c.start(&mut b, &s).await?;
                    c.counters(&mut b, &s, Some(3), [3; 4]).await?;
                    c.droop_unmask(&mut b, &s, 0xff).await?;
                    c.take_droop(&mut b, &s).await?;
                    c.event_count(&mut b, &s, Cause::Uvlo2).await?;
                    let pending = c.droop_pending(&mut b, &s).await?;
                    c.droop_ack(&mut b, &s, pending).await?;
                }
                10 => {
                    Charger::new(CHG)
                        .detectors(&mut b, &s, max77779_model::DETECTORS)
                        .await?;
                }
                11 => {
                    use max77779::health::{Full, Update};
                    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
                    gauge.history(&mut b, &s, NV).await?;
                    gauge
                        .tune(
                            &mut b,
                            &s,
                            Update::Full(Full {
                                percent: 95,
                                fus: 2,
                                termination: 120,
                            }),
                        )
                        .await?;
                    gauge
                        .tune(&mut b, &s, Update::Convergence(NV, 0x3221))
                        .await?;
                }
                12 => {
                    use charger::{Buck, Input, Route};
                    use max77779::{
                        adapter::{Bypass, Primary},
                        paths::{Config, Router, Timeouts as Switching},
                    };
                    let mut router = Router::new(Charger::new(CHG), Config::new(Switching::LINUX));
                    let mut primary = Primary {
                        router: &mut router,
                        outputs: &mut (),
                        bypass: Bypass::Internal,
                        protection: None,
                    };
                    primary
                        .route(
                            &mut b,
                            &s,
                            Route::Direct {
                                input: Input::Usb,
                                input_ua: 1_200_000,
                                charge_ua: 2_400_000,
                            },
                        )
                        .await?;
                    primary.check(&mut b, &s).await?;
                    primary.route(&mut b, &s, Route::Off).await?;
                }
                13 => {
                    let mut p = Controller::new(PMIC);
                    p.start(&mut b, &s).await?;
                    let pin = Pin::new(4).unwrap();
                    let direction =
                        Direction::Input(max77779::Debounce::Ms7, Some(gpio::Trigger::Low));
                    p.configure(&mut b, &s, pin, direction, gpio::Bias::Up)
                        .await?;
                    let causes = p.gpio_pending(&mut b, &s).await?;
                    assert_eq!(causes, pin.bit());
                    p.gpio_ack(&mut b, &s, causes).await?;
                    p.ack(&mut b, &s, max77779::Source::Gpio.bit()).await?;
                    assert_eq!(p.pending(&mut b, &s).await?, 0);
                }
                14 => {
                    use max77779::{Source, irq::Causes};
                    let mut p = Controller::new(PMIC);
                    let mut chg = Charger::new(CHG);
                    p.start(&mut b, &s).await?;
                    p.unmask(&mut b, &s, Source::Charger.bit()).await?;
                    chg.mask(&mut b, &s, u16::MAX).await?;
                    chg.set_interrupts(&mut b, &s, Causes::COP_WARN, Causes::COP_WARN)
                        .await?;
                    let pending = p.pending(&mut b, &s).await?;
                    assert_eq!(pending, Source::Charger.bit());
                    let flags = chg
                        .interrupts(&mut b, &s, Causes::COP_WARN, Causes::INTERNAL)
                        .await?;
                    assert_eq!(flags.nested, Causes::COP_WARN);
                    chg.ack(&mut b, &s, flags.nested.0).await?;
                    p.ack(&mut b, &s, pending).await?;
                    p.stop(&mut b, &s).await?;
                }
                15 => {
                    use max77779::{Source, ctrl::alarm::Alerts};
                    let mut pmic = Controller::new(PMIC);
                    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
                    pmic.start(&mut b, &s).await?;
                    gauge
                        .mask(&mut b, &s, Alerts::MASK.without(Alerts::SOC).0)
                        .await?;
                    assert_eq!(pmic.pending(&mut b, &s).await?, Source::Gauge.bit());
                    let alerts = gauge.alerts(&mut b, &s).await?;
                    assert_eq!(alerts, Alerts::SOC);
                    let at = pmic.ack_gauge(&mut b, &s, &mut gauge, alerts).await?;
                    hw::wait::delay(&s, at.since(s.now())).await;
                    assert_eq!(pmic.rearm_gauge(&mut b, &s, &mut gauge).await?, None);
                    pmic.stop(&mut b, &s).await?;
                }
                16 | 17 => {
                    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
                    let mut cfg = at24::Config::new(i2c::Addr::new(0x54), at24::Chip::C08);
                    cfg.page_size = 16;
                    let mut n = at24::Controller::new(cfg).unwrap();
                    n.start(&mut b, &s).await.map_err(|e| {
                        assert_eq!(e, at24::Error::Gone);
                        Error::Gone
                    })?;
                    let mut cell = max77779::record::Cycles::load(&mut n, &mut b, &s, 34).await?;
                    let count = cell.refresh(&mut gauge, &mut b, &s).await?;
                    assert_eq!(count, if op == 16 { 64 } else { 14 });
                    cell.flush(&mut n, &mut b, &s).await?;
                    assert!(!cell.dirty());
                }
                18 => {
                    use max77779::{
                        Input, Limits, Source,
                        irq::Causes,
                        paths::{Buck, Config, Route, Router, Timeouts},
                        termination::Completion,
                    };
                    let mut pmic = Controller::new(PMIC);
                    pmic.start(&mut b, &s).await?;
                    let cfg = Config::new(Timeouts::LINUX).with_charge_disable_notification();
                    let mut path = Router::new(Charger::new(CHG), cfg);
                    let mut done = Completion::linux(4000)?;
                    let buck = |charge| {
                        Route::Buck(Buck {
                            limits: Limits {
                                input: Input::Wireless,
                                ..LIMITS
                            },
                            charge,
                        })
                    };
                    path.set(&mut pmic, &mut b, &s, buck(true)).await?;
                    s.with_device(|usi, _| {
                        let chg = &mut usi
                            .i2c
                            .target_mut::<max77779_model::ByteBank>(CHG)
                            .unwrap()
                            .device;
                        chg.finish_charge();
                        max77779_model::intb(&mut usi.i2c);
                    });
                    assert_eq!(pmic.pending(&mut b, &s).await?, Source::Charger.bit());
                    let pending = path
                        .charger()
                        .interrupts(&mut b, &s, Causes::NONE, Causes::INTERNAL)
                        .await?;
                    assert!(done.on_irq(pending, Some(4_100_000)).charger);
                    path.ack(&mut b, &s, pending.internal.0).await?;
                    pmic.ack(&mut b, &s, Source::Charger.bit()).await?;
                    assert!(path.recharge(&mut b, &s, &mut done).await?);
                    path.set(&mut pmic, &mut b, &s, buck(false)).await?;
                    path.verify(&mut b, &s).await?;
                    path.stop(&mut pmic, &mut b, &s).await?;
                    pmic.stop(&mut b, &s).await?;
                }
                _ => unreachable!(),
            }
            b.stop(&s);
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn audit_and_removal(op: u8) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, op);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, HSI2C).count(), 0);
    assert_eq!(audit::sync(&trace, HSI2C).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, op).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn pmic() {
    audit_and_removal(0);
}
#[test]
fn sample() {
    audit_and_removal(1);
}
#[test]
fn model_load() {
    audit_and_removal(2);
}
#[test]
fn charger() {
    audit_and_removal(3);
}
#[test]
fn storage() {
    audit_and_removal(4);
}

#[test]
fn monitor() {
    audit_and_removal(5);
}

fn image_config() -> max77779_model::firmware::ModelConfig {
    max77779_model::firmware::ModelConfig {
        packets: 1,
        ..max77779_model::firmware::ModelConfig::default()
    }
}
#[test]
fn update() {
    audit_and_removal(6);
}

#[test]
fn overcurrent() {
    audit_and_removal(7);
}

#[test]
fn path() {
    audit_and_removal(8);
}

#[test]
fn counters() {
    audit_and_removal(9);
}
#[test]
fn detectors() {
    audit_and_removal(10);
}
#[test]
fn aging() {
    audit_and_removal(11);
}
#[test]
fn primary() {
    audit_and_removal(12);
}
#[test]
fn pmic_level_and_pull() {
    audit_and_removal(13);
}

#[test]
fn nested_charger() {
    audit_and_removal(14);
}

#[test]
fn deferred_gauge() {
    audit_and_removal(15);
}

#[test]
fn cycle_restore() {
    audit_and_removal(16);
}
#[test]
fn cycle_save() {
    audit_and_removal(17);
}
#[test]
fn wireless_completion_and_disable() {
    audit_and_removal(18);
}
