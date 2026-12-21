//! Full sideband lifecycle on an actual TLMM controller adapter.
use fp_tee::{Chip, Config, Controller, Power, Rail, Supply, Timeouts};
use gpio::{Bias, Line, output::Checked};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller as Tlmm, Mode, Pin, regs::TLMM};
use qcom_tlmm_model::TlmmModel;
use regulator::FixedLevel;
use sim::{DMA_BASE, Sim};
fn map<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn run(plan: &Removal) -> (Sim<TlmmModel>, Result<(), Kind>) {
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(400), async {
            let mut gpio = Tlmm::new(m);
            let irq = Pin::new(22).unwrap();
            let reset = Pin::new(10).unwrap();
            let switch = Pin::new(12).unwrap();
            gpio.configure(irq, Mode::Input, Bias::Down, 4)
                .map_err(map)?;
            gpio.configure(reset, Mode::Output(false), Bias::None, 4)
                .map_err(map)?;
            gpio.configure(switch, Mode::Output(false), Bias::None, 4)
                .map_err(map)?;
            let rails = [
                Rail {
                    supply: Supply::Regulator { index: 0, level: 1 },
                    delay: ms(1),
                },
                Rail {
                    supply: Supply::Enable(Line {
                        pin: switch,
                        active_low: false,
                    }),
                    delay: ms(1),
                },
            ];
            let cfg = Config {
                chip: Chip::Goodix,
                irq: Line {
                    pin: irq,
                    active_low: false,
                },
                reset: Some(Line {
                    pin: reset,
                    active_low: true,
                }),
                rails: &rails,
                clocks: None::<fp_tee::Clocks<()>>,
                timeouts: Timeouts::LINUX,
            };
            let mut driver = Controller::new(cfg).unwrap();
            let mut p = Power {
                gpio: &mut Checked(&mut gpio),
                regulators: &mut [FixedLevel(1)],
                bus: &mut (),
            };
            driver.start(&mut p, &s).await.map_err(map)?;
            driver.cycle(&mut p, &s).await.map_err(map)?;
            driver.reset(p.gpio, &s).await.map_err(map)?;
            p.gpio.0.interrupt(irq, cfg.trigger()).map_err(map)?;
            p.gpio.0.wake(irq, driver.armed()).map_err(map)?;
            driver.suspend(&s).unwrap();
            s.with_device(|d, _| d.input(irq, true));
            if p.gpio.0.take_irq(irq).map_err(map)? {
                assert!(driver.interrupt(s.now()).is_some());
                assert!(driver.sample(p.gpio).map_err(map)?);
            }
            driver.resume(&s).unwrap();
            p.gpio.0.mask(irq).map_err(map)?;
            p.gpio.0.wake(irq, false).map_err(map)?;
            driver.shutdown(&mut p, &s).await.map_err(map)?;
            Ok(())
        })
        .expect("sideband did not quiesce");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, TLMM).count(), 0);
    assert_eq!(audit::sync(&records, TLMM).count(), 0);
    assert!(plan.accesses() > 30);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let fault = Removal::after(k);
        match run(&fault).1 {
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}

/// The regulator requires a complete level vote. Verify it survives while
/// reset is held and disappears only after the trusted client quiesces.
#[test]
fn ldo_over_rpm_glink_with_tlmm() {
    use qcom_rpm::Controller as Transport;
    use qcom_rpm_model::{CONFIG as SERVICE, link};
    use qcom_rpm_regulator::{
        Config as SupplyConfig, Controller as Regulator, Generation, Key, Parameters, Scope, Type,
    };
    use rpm::{Resource, Set};

    link::sweep(&async |port, s| {
        let mut bytes = [0; 320];
        let mut endpoint = Transport::<1>::new(SERVICE, &mut bytes, &mut []).map_err(map)?;
        endpoint.start(s).map_err(map)?;
        let mut bus = endpoint.bus(port);
        let ty = Type::Ldo(Generation::Pmic5);
        let mut supply = Regulator::<1>::new(SupplyConfig {
            resource: Resource::new(*b"ldob", 2),
            ty,
            enable_time: ms(1),
            slew_uv_per_us: 0,
        });
        supply.start(&mut bus, s).await.map_err(map)?;
        let levels = [Parameters::EMPTY
            .with(ty, Key::Voltage, 1_800_000)
            .unwrap()
            .load(ty, 20_000, 12_000)
            .unwrap()];

        let pins = Sim::new(TlmmModel::default(), DMA_BASE);
        let mut gpio = Tlmm::new(pins.mmio());
        let irq = Pin::new(22).unwrap();
        let reset = Pin::new(10).unwrap();
        gpio.configure(irq, Mode::Input, Bias::Down, 4)
            .map_err(map)?;
        gpio.configure(reset, Mode::Output(false), Bias::None, 4)
            .map_err(map)?;
        let rails = [Rail {
            supply: Supply::Regulator { index: 0, level: 1 },
            delay: ms(1),
        }];
        let cfg: Config<'_, Pin> = Config {
            chip: Chip::Goodix,
            rails: &rails,
            irq: Line {
                pin: irq,
                active_low: false,
            },
            reset: Some(Line {
                pin: reset,
                active_low: true,
            }),
            clocks: None,
            timeouts: Timeouts::LINUX,
        };
        let mut driver = Controller::new(cfg).unwrap();
        {
            let mut regulators = [supply.preset(0, Scope::Both, &levels).unwrap()];
            let mut p = Power {
                gpio: &mut Checked(&mut gpio),
                regulators: &mut regulators,
                bus: &mut bus,
            };
            driver.power_up(&mut p, s).await.map_err(map)?;
        }
        assert_eq!(supply.aggregate(Set::Active), levels[0].enabled(true));
        assert!(!driver.armed());
        driver
            .reset(&mut Checked(&mut gpio), s)
            .await
            .map_err(map)?;
        gpio.interrupt(irq, cfg.trigger()).map_err(map)?;
        pins.with_device(|d, _| d.input(irq, true));
        assert!(gpio.take_irq(irq).map_err(map)?);
        assert!(driver.interrupt(s.now()).is_some());
        gpio.mask(irq).map_err(map)?;
        {
            let mut regulators = [supply.preset(0, Scope::Both, &levels).unwrap()];
            let mut p = Power {
                gpio: &mut Checked(&mut gpio),
                regulators: &mut regulators,
                bus: &mut bus,
            };
            driver.shutdown(&mut p, s).await.map_err(map)?;
        }
        assert_eq!(supply.client(0), Ok(None));
        supply.stop(&mut bus, s).await.map_err(map)?;
        endpoint.stop(s).map_err(map)
    });
}
