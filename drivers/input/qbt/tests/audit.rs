//! QBT GPIO delivery through Exynos pinctrl, including access removal.
mod common;
use common::POLICY;
use exynos_pinctrl::{Controller as Pinctrl, Group, Mode, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use gpio::{Bias, Line};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qbt::{Config, Controller, DETECT_TRIGGER, IPC_TRIGGER, Interrupts, Timeouts};
use qbt_model::Model;
use sim::{DMA_BASE, Sim};
fn map<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn run(plan: &Removal) -> (Sim<PinModel>, Result<(), Kind>) {
    let group = Group::Peric0;
    let sim = Sim::new(PinModel::new(group), DMA_BASE);
    let mmio = Faulty::new(sim.mmio(), plan);
    let result = sim
        .run_within(ms(50), async {
            let mut pins = Pinctrl::new(mmio, group);
            let detector = group.named("gpp1", 0).unwrap();
            let intr2 = group.named("gpp1", 1).unwrap();
            let ipc = group.named("gpp1", 2).unwrap();
            let mut client = Controller::new(Config {
                detect: Some(Line {
                    pin: detector,
                    active_low: false,
                }),
                intr2: Some(Line {
                    pin: intr2,
                    active_low: true,
                }),
                timeouts: Timeouts::LINUX,
            });
            pins.configure(detector, Mode::Input, Bias::Down, 1)
                .map_err(map)?;
            pins.configure(ipc, Mode::Input, Bias::Up, 1).map_err(map)?;
            pins.configure(intr2, Mode::Output(true), Bias::None, 1)
                .map_err(map)?;
            client.start(&mut pins, &sim).map_err(map)?;
            client.configure(POLICY).unwrap();
            client
                .touch(&mut pins, &sim, &Model::frame(&[(4, 140, 350)]), |_| {})
                .map_err(map)?;
            client.clear(&mut pins, &sim, |_| {}).map_err(map)?;
            client
                .arm(Interrupts {
                    ipc: true,
                    detect: true,
                })
                .unwrap();
            pins.interrupt(detector, DETECT_TRIGGER, None)
                .map_err(map)?;
            pins.interrupt(ipc, IPC_TRIGGER, None).map_err(map)?;
            sim.with_device(|d, _| {
                d.input(ipc, true);
                d.input(detector, true);
                d.input(ipc, false);
            });
            if pins.take_irq(ipc).map_err(map)? {
                assert!(client.ipc().is_some());
            }
            if pins.take_irq(detector).map_err(map)? {
                let event = client.sample(&pins, &sim).map_err(map)?.unwrap();
                assert_eq!(event.phase, qbt::Phase::Down);
            }
            if !plan.is_gone() {
                assert!(client.sample(&pins, &sim).map_err(map)?.is_none());
            }
            client.stop(&mut pins, &sim, |_| {}).map_err(map)?;
            pins.mask(ipc).map_err(map)?;
            pins.mask(detector).map_err(map)?;
            Ok(())
        })
        .expect("QBT handler hung");
    (sim, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (sim, result) = run(&plan);
    result.unwrap();
    let records = sim.records();
    assert_eq!(audit::fences(&records, PINCTRL).count(), 0);
    assert_eq!(audit::sync(&records, PINCTRL).count(), 0);
    assert!(plan.accesses() > 20);
    println!("{} accesses", plan.accesses());
    for index in 0..=plan.accesses() {
        let removal = Removal::after(index);
        match run(&removal).1 {
            Err(e) => assert_eq!(e, Kind::Gone, "index={index}"),
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "index={index}"),
        }
    }
}
