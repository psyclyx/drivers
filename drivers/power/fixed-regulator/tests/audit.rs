//! Register ordering and surprise removal on every access boundary.
use exynos_pinctrl::{Controller as Pins, Group, Mode, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use fixed_regulator::{Config, Controller, Error, Timing};
use gpio::{Gpio, Line, output::Local};
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn pad(e: exynos_pinctrl::Error) -> Error {
    assert_eq!(e, exynos_pinctrl::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<PinModel>, Result<(), Error>) {
    let s = Sim::new(PinModel::new(Group::Peric0), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut pins = Pins::new(m, Group::Peric0);
            let pin = Group::Peric0.pin(0, 1).unwrap();
            let mut cfg = Config::switched(
                Line {
                    pin,
                    active_low: true,
                },
                None,
            );
            cfg.timing = Timing {
                startup: ms(2),
                off_on: ms(1),
            };
            let mut c = Controller::new(cfg)?;
            pins.configure(pin, Mode::Output(true), gpio::Bias::None, 2)
                .map_err(pad)?;
            c.start(&mut Local(&mut pins), &mut (), &s).await?;
            c.set_enabled(&mut Local(&mut pins), &mut (), &s, true)
                .await?;
            assert!(!pins.get(pin).map_err(pad)?);
            c.stop(&mut Local(&mut pins), &mut (), &s).await?;
            assert!(pins.get(pin).map_err(pad)?);
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, PINCTRL).count(), 0);
    assert_eq!(audit::sync(&trace, PINCTRL).count(), 0);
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
