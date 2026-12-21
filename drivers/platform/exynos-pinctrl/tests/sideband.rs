//! GPIO signal fan-out using readable outputs on two pin banks.
use exynos_pinctrl::{
    Controller, Fault, Group, Mode, regs,
    suspend::{Image, Retention},
};
use exynos_pinctrl_model::{Injection, PinModel};
use gpio::{
    Bias, Direction, Gpio, Line,
    mux::{Mux, Source},
    output::{Checked, Local},
};
use hw::Kind;
use sim::{DMA_BASE, Sim};

#[test]
fn matching_input_cannot_mask_a_failed_direction_change() {
    let g = Group::Peric0;
    let p = g.pin(0, 1).unwrap();
    let h = Sim::new(PinModel::new(g), DMA_BASE);
    let mut ctrl = Controller::new(h.mmio(), g);
    let line = Line {
        pin: p,
        active_low: true,
    };
    h.with_device(|d, _| {
        d.input(p, true);
        d.inject(Injection::Ignore(regs::CON));
    });
    assert_eq!(line.output_checked(&mut ctrl, false), Err(Kind::Device));
    assert!(ctrl.get(p).unwrap());
    line.output_checked(&mut ctrl, false).unwrap();
    h.with_device(|d, _| d.inject(Injection::Ignore(regs::CON)));
    assert_eq!(
        ctrl.set_direction(p, None),
        Err(Fault::Readback(regs::CON.offset).into())
    );
    ctrl.set_direction(p, None).unwrap();
}

#[test]
fn retry_only_uncertain_outputs_and_refresh_on_power_loss() {
    let g = Group::Peric0;
    let h = Sim::new(PinModel::new(g), DMA_BASE);
    let mut ctrl = Controller::new(h.mmio(), g);
    let first = g.pin(0, 0).unwrap();
    let inverse = g.pin(1, 1).unwrap();
    let third = g.pin(0, 2).unwrap();
    for p in [first, inverse, third] {
        ctrl.configure(p, Mode::Output(false), Bias::None, 2)
            .unwrap();
    }
    let mut mux = Mux::new(
        [
            (
                Line {
                    pin: first,
                    active_low: false,
                },
                Source::Signal(0),
            ),
            (
                Line {
                    pin: inverse,
                    active_low: true,
                },
                Source::Signal(0),
            ),
            (
                Line {
                    pin: third,
                    active_low: false,
                },
                Source::Signal(1),
            ),
        ],
        [false, false],
    )
    .unwrap();
    let refresh = |controller: &mut Controller<_>, mux: &mut Mux<_, 3, 2>| {
        h.run(mux.sync(&mut Local(&mut Checked(controller)), &mut (), &h))
    };
    refresh(&mut ctrl, &mut mux).unwrap();
    assert!(ctrl.get(inverse).unwrap());
    mux.set(0, true).unwrap();
    h.with_device(|d, _| d.inject(Injection::Ignore(regs::DAT.at(1, 32))));
    assert_eq!(refresh(&mut ctrl, &mut mux), Err(Kind::Device));
    assert!(mux.pending() && ctrl.get(first).unwrap() && ctrl.get(inverse).unwrap());
    // A lost write in the first bank now cannot affect the second
    // bank retry. It will be consumed on the next selector change.
    h.with_device(|d, _| d.inject(Injection::Ignore(regs::DAT)));
    refresh(&mut ctrl, &mut mux).unwrap();
    assert!(!mux.pending() && !ctrl.get(inverse).unwrap());
    mux.select(2, Source::Signal(0)).unwrap();
    assert_eq!(refresh(&mut ctrl, &mut mux), Err(Kind::Device));
    refresh(&mut ctrl, &mut mux).unwrap();
    assert!(ctrl.get(third).unwrap());
    let mut images = [Image::default(); 18];
    {
        let mut retention = Retention::new(&mut ctrl, &mut images).unwrap();
        retention.suspend(&h).unwrap();
        h.with_device(|d, _| {
            d.power_cycle();
            d.inject(Injection::Ignore(regs::DAT));
        });
        retention.resume(&h).unwrap();
    }
    // The pin bank cannot verify a preload that occurred while in
    // input mode. Reassert and check all lines after power returns.
    assert!(!ctrl.get(first).unwrap());
    mux.refresh();
    assert!(mux.pending());
    refresh(&mut ctrl, &mut mux).unwrap();
    assert!(ctrl.get(first).unwrap() && ctrl.get(third).unwrap() && !ctrl.get(inverse).unwrap());
    assert!(!mux.pending());
}
