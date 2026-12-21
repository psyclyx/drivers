//! Register ordering and surprise removal on every access boundary.
use exynos_pinctrl::{Controller as Pins, Group, Mode, regs::PINCTRL};
use exynos_pinctrl_model::{Injection, PinModel};
use gpio::{Line, input::Local};
use gpio_keys::{Button, Config, Controller, Error, Wake};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const GROUP: Group = Group::Alive;
fn pad(e: exynos_pinctrl::Error) -> Error {
    assert_eq!(e, exynos_pinctrl::Error::Gone);
    Error::Gone
}

fn run(plan: &Removal) -> (Sim<PinModel>, Result<(), Error>) {
    let s = Sim::new(PinModel::new(GROUP), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let pin = GROUP.pin(0, 1).unwrap();
            let mut pins = Pins::new(m, GROUP);
            pins.configure(pin, Mode::Input, gpio::Bias::Up, 1)
                .map_err(pad)?;
            let mut button = Button::key(
                Line {
                    pin,
                    active_low: true,
                },
                42,
            );
            button.wake = Wake::Assert;
            let mut c = Controller::new(Config { buttons: [button] })?;
            s.with_device(|d, _| d.inject(Injection::Input(pin, true)));
            c.start(&mut Local(&mut pins), &mut (), &s).await?;
            pins.interrupt(pin, c.route(0)?.trigger.unwrap(), None)
                .map_err(pad)?;
            s.with_device(|d, _| d.inject(Injection::Input(pin, false)));
            assert!(pins.take_irq(pin).map_err(pad)?);
            c.on_irq(0, s.now())?;
            s.advance_to(c.deadline().unwrap());
            let changes = c.service(&mut Local(&mut pins), &mut (), &s).await?;
            assert_eq!(changes[0].unwrap().value, 1);
            c.suspend(&s)?;
            pins.interrupt(pin, c.route(0)?.trigger.unwrap(), None)
                .map_err(pad)?;
            s.with_device(|d, _| d.inject(Injection::Input(pin, true)));
            let changes = c.resume(&mut Local(&mut pins), &mut (), &s).await?;
            assert_eq!(changes[0].unwrap().value, 0);
            pins.mask(pin).map_err(pad)?;
            c.stop(&s);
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
