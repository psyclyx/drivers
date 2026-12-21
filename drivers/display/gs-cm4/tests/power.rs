//! The asynchronous supply path through ACPM and GPIO-gated outputs.
use dsi_model::CHANNEL;
use exynos_pinctrl::{Controller as Bank, Group, Mode as Function, regs::DAT};
use exynos_pinctrl_model::PinModel;
use gpio::{Bias, Gpio, Line, output::Local};
use gs_acpm_model::{CONFIG, Firmware, bind};
use gs_cm4::{
    Config, Controller, Error, Invalid, Mode, Resolution, Revision, Scan, Settings, State, Te,
    power::{Pins, Power, State as Stage},
};
use gs_cm4_model::Glass;
use hw::{Kind, time::ms};
use i2c_acpm::{Config as BusConfig, Controller as Adapter};
use i2c_acpm_model::Speedy;
use regulator::{FixedLevel, sequence::Either};
use s2mpg14::{
    Chip::S2mpg14 as Main,
    Mode as SupplyMode, Rail,
    supply::{Power as SupplyBus, Switch},
};
use s2mpg14_model::{bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

const HIGH: Settings = Settings::new(Mode {
    resolution: Resolution::Wqhd,
    scan: Scan::Variable(Te::Hz120),
});

#[test]
fn mixed_supplies() {
    let mut fw = Firmware::new(Speedy::default().with(0, bus(Main)));
    fw.add(2, gs_acpm::Kind::Queue, 8, 4, true);
    let h = Sim::new(fw, DMA_BASE);
    let mut ipc = bind(h.mmio(), CONFIG).unwrap();
    ipc.start(&h).unwrap();
    let mut ch = ipc.channel::<4, _>(2, &h).unwrap();
    let mut i2c = Adapter::new(&mut ch, BusConfig { channel: 0 }).unwrap();
    let mut pmic = s2mpg14::Controller::new(config(Main));
    h.run(pmic.start(&mut i2c, &h)).unwrap();
    let mut b = SupplyBus {
        pmic: &mut pmic,
        bus: &mut i2c,
    };

    let group = Group::Peric0;
    let pins = Sim::new(PinModel::new(group), DMA_BASE);
    let mut outputs = Bank::new(pins.mmio(), group);
    let [reset, normal] = [1, 2].map(|i| {
        let pin = group.pin(0, i).unwrap();
        outputs
            .configure(pin, Function::Output(false), Bias::None, 2)
            .unwrap();
        Line {
            pin,
            active_low: i == 1,
        }
    });
    let mut g = Local(&mut outputs);
    let mut power = Power::new(
        Pins {
            reset,
            normal: Some(normal),
        },
        [1; 3],
    )
    .unwrap();
    let group = Group::Peric1;
    let gate = Sim::new(PinModel::new(group), DMA_BASE);
    let mut output = Bank::new(gate.mmio(), group);
    let pin = group.pin(0, 1).unwrap();
    output
        .configure(pin, Function::Output(false), Bias::None, 2)
        .unwrap();
    let line = Line {
        pin,
        active_low: false,
    };
    let mut enable = Local(&mut output);
    let mut fixed =
        fixed_regulator::Controller::new(fixed_regulator::Config::switched(line, None)).unwrap();
    h.run(fixed.start(&mut enable, &mut b, &h)).unwrap();
    let levels = || gate.with_device(|d, _| d.reg(DAT.at(0, 0x20)));
    let rail = |n| Either::First(Switch::new(Main, Rail::Ldo(n), SupplyMode::Normal).unwrap());
    let mut votes = [rail(1), rail(2), Either::Second(fixed.port(&mut enable))];

    let mut display = Glass::bus(CHANNEL);
    let mut panel = Controller::new(Config::new(CHANNEL, Revision::Latest)).unwrap();
    let t = h.now();
    h.run(power.prepare(&mut votes, &mut g, &mut b, &h))
        .unwrap();
    assert_eq!(power.state(), Stage::Powered);
    assert!(normal.read(g.0).unwrap() && reset.read(g.0).unwrap());
    assert_eq!(power.held(), 2);
    assert_eq!(levels() & 2, 0);
    assert_eq!(
        h.run(power.post_enable(&mut votes, &mut b, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    h.run(power.reset(&mut panel, &mut g, &mut b, &h)).unwrap();
    assert_eq!(power.state(), Stage::Prepared);
    assert!(!reset.read(g.0).unwrap());
    let identity = h.run(panel.identify(&mut display, &h)).unwrap();
    assert_eq!(identity.revision(), Revision::Mp);
    assert_eq!(panel.revision(), Revision::Mp);
    assert_eq!(levels() & 2, 0);
    h.run(power.post_enable(&mut votes, &mut b, &h)).unwrap();
    assert_eq!(levels() & 2, 2);
    assert!(h.now().since(t) >= ms(19));
    assert_eq!(power.state(), Stage::Active);
    h.run(panel.enable(&mut display, &h, HIGH)).unwrap();

    let mut ambient = HIGH;
    ambient.mode.scan = Scan::LowPower;
    h.run(panel.update(&mut display, &h, ambient)).unwrap();
    h.run(power.ambient(true, &mut g, &mut b, &h)).unwrap();
    assert_eq!(power.state(), Stage::Ambient);
    assert!(!normal.read(g.0).unwrap());
    h.run(power.ambient(false, &mut g, &mut b, &h)).unwrap();
    assert!(normal.read(g.0).unwrap());
    h.run(panel.update(&mut display, &h, HIGH)).unwrap();

    h.run(panel.blank(&mut display, &h)).unwrap();
    assert_eq!(power.held(), 3);
    assert_eq!(levels() & 2, 2);
    assert_eq!(
        h.run(b.pmic.mode(b.bus, &h, Rail::Ldo(2))),
        Ok(SupplyMode::Normal)
    );
    h.run(panel.disable(&mut display, &h)).unwrap();
    let t = h.now();
    h.run(power.off(&mut panel, &mut votes, &mut g, &mut b, &h))
        .unwrap();
    assert_eq!(power.state(), Stage::Off);
    assert_eq!(power.held(), 0);
    assert_eq!(panel.state(), State::Stopped);
    assert!(reset.read(g.0).unwrap());
    assert_eq!(levels() & 2, 0);
    assert!(h.now().since(t) >= ms(3));
    for n in [2, 1] {
        assert_eq!(
            h.run(b.pmic.mode(b.bus, &h, Rail::Ldo(n))),
            Ok(SupplyMode::Off)
        );
    }
    assert!(g.0.get(normal.pin).unwrap());
}

const PINS: Pins<()> = Pins {
    reset: Line {
        pin: (),
        active_low: true,
    },
    normal: None,
};
#[test]
fn interrupted_steps() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut panel = Controller::new(Config::new(CHANNEL, Revision::Mp)).unwrap();
    let mut lines = gs_cm4_model::Power::default();
    let mut g = Local(&mut lines);
    let mut votes = [FixedLevel(1); 3];
    assert!(matches!(
        Power::new(PINS, [1, 0, 1]),
        Err(Error::Invalid(Invalid::Supply))
    ));
    for cut in [0, 1, 3, 7] {
        let mut power = Power::new(PINS, [1; 3]).unwrap();
        let t = h.now();
        assert_eq!(
            h.run_within(ms(cut), power.prepare(&mut votes, &mut g, &mut (), &h)),
            None
        );
        assert_eq!(power.state(), Stage::Changing);
        assert_eq!(
            h.run(power.prepare(&mut votes, &mut g, &mut (), &h)),
            Err(Error::Invalid(Invalid::State))
        );
        let expected = if power.held() == 1 { ms(2) } else { ms(13) };
        h.run(power.off(&mut panel, &mut votes, &mut g, &mut (), &h))
            .unwrap();
        assert_eq!(h.now().since(t), expected);
        assert_eq!(power.held(), 0);
        assert_eq!(g.0.levels.last(), Some(&false));
    }
    let mut power = Power::adopt(PINS, [1; 3], true).unwrap();
    assert_eq!(power.state(), Stage::Ambient);
    assert_eq!(
        h.run_within(
            ms(1),
            power.off(&mut panel, &mut votes, &mut g, &mut (), &h)
        ),
        None
    );
    assert_eq!(power.state(), Stage::Changing);
    h.run(power.off(&mut panel, &mut votes, &mut g, &mut (), &h))
        .unwrap();
    assert_eq!(power.state(), Stage::Off);
}
#[test]
fn failed_digital_vote() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut panel = Controller::new(Config::new(CHANNEL, Revision::Mp)).unwrap();
    let mut lines = gs_cm4_model::Power::default();
    let mut g = Local(&mut lines);
    let mut votes = [FixedLevel(1); 3];
    let mut p = Power::new(PINS, [1, 1, 2]).unwrap();
    h.run(p.prepare(&mut votes, &mut g, &mut (), &h)).unwrap();
    h.run(p.reset(&mut panel, &mut g, &mut (), &h)).unwrap();
    assert_eq!(
        h.run(p.post_enable(&mut votes, &mut (), &h)),
        Err(Error::Device(gs_cm4::Fault::Power(Kind::Unsupported)))
    );
    assert_eq!(p.state(), Stage::Changing);
    assert_eq!(p.held(), 3);
    h.run(p.off(&mut panel, &mut votes, &mut g, &mut (), &h))
        .unwrap();
    assert_eq!(p.held(), 0);
    assert_eq!(panel.state(), State::Stopped);
}

#[test]
fn cancellation_cannot_shortcut_the_sleep_delays() {
    for (wake, cut, ready) in [(true, 9, 120), (false, 9, 20), (false, 41, 120)] {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut panel = Controller::new(Config::new(CHANNEL, Revision::Mp)).unwrap();
        let mut power = Power::adopt(PINS, [1; 3], false).unwrap();
        let mut lines = gs_cm4_model::Power::default();
        let mut votes = [FixedLevel(1); 3];
        let mut bus = Glass::bus(CHANNEL);
        panel.prepared(&h);
        if !wake {
            h.run(panel.enable(&mut bus, &h, HIGH)).unwrap();
        }
        let t = h.now();
        let result = if wake {
            h.run_within(ms(cut), panel.enable(&mut bus, &h, HIGH))
        } else {
            h.run_within(ms(cut), panel.disable(&mut bus, &h))
        };
        assert_eq!(result, None);
        assert_eq!(panel.state(), State::Changing);
        let n = bus.log.len();
        let mut g = Local(&mut lines);
        assert_eq!(
            h.run_within(
                ms(4),
                power.off(&mut panel, &mut votes, &mut g, &mut (), &h)
            ),
            None
        );
        assert_eq!(g.0.levels.len(), 0);
        assert_eq!(power.held(), 3);
        h.run(power.off(&mut panel, &mut votes, &mut g, &mut (), &h))
            .unwrap();
        assert_eq!(h.now().since(t), ms(ready + 3));
        assert_eq!(bus.log.len(), n);
        assert_eq!(power.state(), Stage::Off);
        assert_eq!(panel.state(), State::Stopped);
    }
}
