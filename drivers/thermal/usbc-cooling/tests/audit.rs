//! A latched thermal trip through real TCPCI and USI accesses.
use exynos_usi as adapter;
use exynos_usi_model::{I2C_CONFIG, ModelConfig, UsiModel};
use gpio::Line;
use hw::{
    Kind,
    error::BusError,
    time::{ms, s},
};
use max77759::{Mode, charging::Connector};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use usbc_cooling::{Controller, Demand, Handoff, Intervals, State};
fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn world() -> UsiModel {
    let mut d = UsiModel::new(ModelConfig {
        protocol: I2C_CONFIG.protocol,
    });
    d.i2c = max77759_model::Port::default().bus();
    d
}
fn run(plan: &Removal, full: bool) -> (Sim<UsiModel>, Result<(), Kind>) {
    let hal = Sim::new(world(), DMA_BASE);
    let regs = Faulty::new(hal.mmio(), plan);
    let mut pins = gpio_model::Model::new(gpio_model::ModelConfig {
        levels: [false],
        delay: ms(1),
    });
    let mut inhibited = false;
    let result = hal
        .run_within(s(1), async {
            let mut bus = adapter::Controller::new(regs, I2C_CONFIG).map_err(kind)?;
            bus.start(&hal).await.map_err(kind)?;
            let mut tcpc = max77759::Controller::new(max77759_model::CONFIG);
            tcpc.start(&mut bus, &hal).await.map_err(kind)?;
            tcpc.role(&mut bus, &hal, Mode::Sink).await.map_err(kind)?;
            let mut gate = Connector {
                controller: &mut tcpc,
                outputs: &mut pins,
                inlet: Some(Line {
                    pin: 0,
                    active_low: true,
                }),
                normal: Mode::Sink,
                detect: Mode::Sink,
                inhibit: async |_: &mut adapter::Controller<_>, hold| {
                    inhibited = hold;
                    Ok(())
                },
            };
            let mut c = Controller::new(Intervals {
                poll: ms(5),
                unplug: ms(2),
                connected: ms(5),
            })
            .unwrap();
            c.start(&hal, Handoff::Open(true)).unwrap();
            let update = c
                .step(&mut bus, &hal, &mut gate, Demand::Hot)
                .await
                .map_err(kind)?;
            assert_eq!(update.state, State::Blocked);
            assert!(gate.outputs.levels()[0]);
            if full {
                for state in [
                    State::Detecting,
                    State::Waiting,
                    State::Detecting,
                    State::Open,
                ] {
                    if let Some(at) = c.next() {
                        hal.advance(at.since(hal.now()));
                    }
                    let u = c
                        .step(&mut bus, &hal, &mut gate, Demand::Cool)
                        .await
                        .map_err(kind)?;
                    assert_eq!(u.state, state);
                    assert_eq!(u.resumed.is_some(), state == State::Open);
                    assert_eq!(gate.outputs.levels()[0], state != State::Open);
                }
                c.stop(&mut bus, &hal, &mut gate).await.map_err(kind)?;
            }
            bus.stop(&hal);
            assert!(inhibited);
            Ok(())
        })
        .expect("hung");
    (hal, result)
}
#[test]
fn immediate_isolation() {
    let plan = Removal::after(u64::MAX);
    let (hal, result) = run(&plan, false);
    result.unwrap();
    let records = hal.records();
    assert_eq!(audit::fences(&records, adapter::regs::HSI2C).count(), 0);
    assert_eq!(audit::sync(&records, adapter::regs::HSI2C).count(), 0);
    println!("inhibit {} accesses", plan.accesses());
}
#[test]
fn removal_during_cycle() {
    let plan = Removal::after(u64::MAX);
    let (hal, result) = run(&plan, true);
    result.unwrap();
    let records = hal.records();
    assert_eq!(audit::fences(&records, adapter::regs::HSI2C).count(), 0);
    assert_eq!(audit::sync(&records, adapter::regs::HSI2C).count(), 0);
    assert!(plan.accesses() > 2);
    println!("full cycle {} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, true).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
