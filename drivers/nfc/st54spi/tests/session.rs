//! Transport and power sequences.
use gpio::Line;
use hw::{
    Instant, Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::{Mode, Transfer};
use spi_model::{Fault as SpiFault, SimSpi, TargetBus};
use st54spi::{
    Config, Controller, Counts, Error, Fault, GpioPins, Invalid, Pins, Power, Release, Signal,
    State, Unsupported,
};
use st54spi_model::{CLIENT, Change, Control, Injection, Model, ModelConfig};
fn endpoint(mode: Power) -> Controller {
    Controller::new(Config::new(CLIENT, mode)).unwrap()
}
fn clock() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(8), DMA_BASE)
}
#[test]
fn modes() {
    for (mode, levels, millis) in [
        (Power::St54Jse, vec![Change::Reset(true)], 5),
        (
            Power::St54J,
            vec![Change::Reset(true), Change::Reset(false)],
            8,
        ),
        (
            Power::St54L,
            vec![
                Change::Mosi(false),
                Change::Reset(false),
                Change::Reset(true),
            ],
            15,
        ),
        (
            Power::St54LEnable,
            vec![
                Change::Mosi(false),
                Change::Enable(true),
                Change::Reset(false),
                Change::Reset(true),
            ],
            15,
        ),
        (Power::External, vec![], 0),
    ] {
        let h = clock();
        let mut pins = Control::default();
        let mut c = endpoint(mode);
        h.run(c.start(&mut pins, &h)).unwrap();
        assert_eq!(h.now(), Instant::ZERO + ms(millis));
        assert_eq!(pins.changes, levels);
        assert_eq!(c.state(), State::Ready);
        assert_eq!(
            h.run(c.start(&mut pins, &h)),
            Err(Error::Invalid(Invalid::State))
        );
        if mode != Power::St54LEnable {
            assert_eq!(
                h.run(c.pulse_enable(&mut pins, &h)),
                Err(Error::Unsupported(Unsupported::Line))
            );
        }
        c.power_off(&mut pins, &h, Release::Retain).unwrap();
        assert_eq!(pins.changes, levels);
        h.run(c.power_on(&mut pins, &h)).unwrap();
        c.stop(&mut pins, &h, Release::Idle).unwrap();
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(pins.reset, mode.switched());
    }
}
#[test]
fn chip_enable() {
    let h = clock();
    let mut pins = Control::default();
    let mut c = endpoint(Power::St54LEnable);
    c.handoff(&h).unwrap();
    assert_eq!(pins.changes, []);
    c.enable(&mut pins, &h, false).unwrap();
    assert_eq!(c.state(), State::Disabled);
    assert_eq!(c.level(&pins, Signal::Enable), Ok(false));
    assert_eq!(
        h.run(c.power_on(&mut pins, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    c.enable(&mut pins, &h, true).unwrap();
    h.run(c.pulse_enable(&mut pins, &h)).unwrap();
    assert_eq!(h.now(), Instant::ZERO + ms(2));
    assert_eq!(
        pins.changes,
        [
            Change::Enable(false),
            Change::Enable(true),
            Change::Enable(false),
            Change::Enable(true)
        ]
    );
    assert_eq!(c.level(&pins, Signal::Enable), Ok(true));
    pins.vanish();
    assert_eq!(c.level(&pins, Signal::Enable), Err(Error::Gone));
}
#[test]
fn duplex_and_read_levels() {
    let h = clock();
    let mut pins = Control::default();
    let mut c = endpoint(Power::St54L);
    c.handoff(&h).unwrap();
    let mut chip = Model::new(ModelConfig::default());
    chip.reply(&[0x42, 0x99]);
    chip.reply(&[7, 8, 9]);
    chip.reply(&[1, 2]);
    let mut spi = SimSpi::new(TargetBus::default().with(CLIENT.cs, chip));
    let mut rx = [0; 2];
    h.run(c.read(&mut spi, &mut pins, &h, &mut rx)).unwrap();
    assert_eq!(rx, [0x42, 0x99]);
    assert_eq!(pins.changes, []);
    let got = h
        .run(c.message(
            &mut spi,
            &mut pins,
            &h,
            &mut [Transfer::Write(&[1]), Transfer::Duplex(&[2, 3], &mut rx)],
        ))
        .unwrap();
    assert_eq!(
        got,
        Counts {
            tx: 3,
            rx: 2,
            total: 3
        }
    );
    assert_eq!(rx, [8, 9]);
    h.run(c.message(
        &mut spi,
        &mut pins,
        &h,
        &mut [Transfer::Read(&mut rx, 0xff)],
    ))
    .unwrap();
    assert_eq!(rx, [1, 2]);
    assert_eq!(
        pins.changes,
        [
            Change::Mosi(true),
            Change::Mosi(false),
            Change::Mosi(true),
            Change::Mosi(false)
        ]
    );
    assert_eq!(
        spi.bus.messages,
        [(0, vec![0, 0]), (0, vec![1, 2, 3]), (0, vec![0xff; 2])]
    );
    spi.bus
        .target::<Model>(0)
        .unwrap()
        .inject(Injection::Stuck(0x55));
    h.run(c.read(&mut spi, &mut pins, &h, &mut rx)).unwrap();
    assert_eq!(rx, [0x55; 2]);
    spi.bus.target::<Model>(0).unwrap().vanish();
    h.run(c.read(&mut spi, &mut pins, &h, &mut rx)).unwrap();
    assert_eq!(rx, [0xff; 2]);
}
#[test]
fn independent_limits() {
    let h = clock();
    let mut c = Controller::new(Config {
        limit: 4,
        ..Config::new(CLIENT, Power::St54L)
    })
    .unwrap();
    let mut pins = Control::default();
    c.handoff(&h).unwrap();
    let mut bus = SimSpi::default();
    let mut reply = [0; 4];
    assert_eq!(
        h.run(c.write(&mut bus, &mut pins, &h, &[0; 5])),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(
        h.run(c.message(
            &mut bus,
            &mut pins,
            &h,
            &mut [Transfer::Duplex(&[1], &mut reply)]
        )),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(pins.changes, []);
    assert_eq!(bus.bus.messages, []);
    let ok = h
        .run(c.message(
            &mut bus,
            &mut pins,
            &h,
            &mut [Transfer::Write(&[0; 4]), Transfer::Read(&mut reply, 0)],
        ))
        .unwrap();
    assert_eq!(
        ok,
        Counts {
            tx: 4,
            rx: 4,
            total: 8
        }
    );
    assert_eq!(
        c.configure(Mode::Mode1, CLIENT.max_hz + 1),
        Err(Error::Invalid(Invalid::Client))
    );
    c.configure(Mode::Mode1, 1_000_000).unwrap();
    assert_eq!(c.client().mode, Mode::Mode1);
    c.stop(&mut pins, &h, Release::Idle).unwrap();
    assert_eq!(c.client(), CLIENT);
}
#[test]
fn fault_and_reopen() {
    let h = clock();
    let mut c = endpoint(Power::St54LEnable);
    let mut pins = Control::default();
    let mut spi = SimSpi::default();
    pins.inject(Change::Reset(true));
    assert_eq!(
        h.run(c.start(&mut pins, &h)),
        Err(Error::Device(Fault::Pin(Kind::Device)))
    );
    assert_eq!(c.state(), State::Resetting);
    h.run(c.recover(&mut pins, &h)).unwrap();
    spi.inject(SpiFault::FailAfter(1));
    assert_eq!(
        h.run(c.write(&mut spi, &mut pins, &h, &[0; 6])),
        Err(Error::Device(Fault::Bus(Kind::Device)))
    );
    assert!(!pins.routed);
    assert_eq!(c.state(), State::Failed);
    h.run(c.recover(&mut pins, &h)).unwrap();
    spi.vanish();
    assert_eq!(
        h.run(c.write(&mut spi, &mut pins, &h, &[0; 6])),
        Err(Error::Gone)
    );
    assert!(!pins.routed);
}
#[test]
fn cancelled_in_setup() {
    let cfg = exynos_usi::Config {
        input_hz: 32_000_000,
        ..exynos_usi_model::SPI_CONFIG
    };
    let model = exynos_usi_model::UsiModel::new(exynos_usi_model::ModelConfig {
        protocol: cfg.protocol,
    });
    let h = Sim::new(model, DMA_BASE);
    let mut bus = exynos_usi::Controller::new(h.mmio(), cfg).unwrap();
    h.run(bus.start(&h)).unwrap();
    let mut pins = Control::default();
    let mut c = endpoint(Power::St54LEnable);
    c.handoff(&h).unwrap();
    assert!(
        h.run_within(us(1), c.write(&mut bus, &mut pins, &h, &[1, 2]))
            .is_none()
    );
    assert!(pins.routed);
    assert_eq!(c.state(), State::Transferring);
    bus.stop(&h);
    h.run(c.recover(&mut pins, &h)).unwrap();
    assert!(!pins.routed);
    assert!(h.run_within(ms(1), c.pulse_enable(&mut pins, &h)).is_none());
    assert!(!pins.enabled);
    h.run(c.recover(&mut pins, &h)).unwrap();
    assert!(pins.enabled);
}
#[test]
fn reset_deadlines_survive_cancelled_recovery() {
    for cut in [1, 4, 6, 14] {
        let h = clock();
        let mut c = endpoint(Power::St54LEnable);
        let mut pins = Control::default();
        assert_eq!(h.run_within(ms(cut), c.start(&mut pins, &h)), None);
        assert_eq!(c.state(), State::Resetting);
        let before = pins.changes.len();
        assert_eq!(
            c.stop(&mut pins, &h, Release::Idle),
            Err(Invalid::State.into())
        );
        assert_eq!(h.run_within(us(500), c.recover(&mut pins, &h)), None);
        assert_eq!(pins.changes.len(), before);
        h.run(c.settle(&h));
        assert_eq!(h.now() - Instant::ZERO, ms(if cut < 5 { 5 } else { 15 }));
        c.stop(&mut pins, &h, Release::Idle).unwrap();
    }
    let h = clock();
    let mut c = endpoint(Power::St54LEnable);
    let mut pins = Control::default();
    c.handoff(&h).unwrap();
    assert_eq!(h.run_within(ms(1), c.pulse_enable(&mut pins, &h)), None);
    h.run(c.recover(&mut pins, &h)).unwrap();
    assert_eq!(h.now() - Instant::ZERO, ms(17));
}
#[test]
fn polarity() {
    let h = clock();
    let mut p = GpioPins {
        gpio: Control::default(),
        reset: Some(Line {
            pin: Signal::Reset,
            active_low: true,
        }),
        enable: None,
        select: |g: &mut Control, b| g.mosi(b),
    };
    let mut c = endpoint(Power::St54L);
    h.run(c.start(&mut p, &h)).unwrap();
    assert_eq!(
        p.gpio.changes,
        [
            Change::Mosi(false),
            Change::Reset(true),
            Change::Reset(false)
        ]
    );
    assert_eq!(c.level(&p, Signal::Reset), Ok(true));
    assert_eq!(p.get(Signal::Enable), Err(Kind::Invalid));
}
proptest! {
#[test]
fn counts(tx in any::<usize>(),rx in any::<usize>(),limit in any::<usize>()){
let got=Counts::default().add(tx,rx,limit);
let n=tx.max(rx);
prop_assert_eq!(got.is_some(),n!=0&&n<=limit&&i32::try_from(n).is_ok()&&(tx==0||rx==0||tx==rx));
}
}
#[test]
fn futures() {
    let mut spi =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let h = hw::NopHal::new();
    let mut pins = Control::default();
    let mut c = endpoint(Power::St54LEnable);
    {
        let f = c.start(&mut pins, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.pulse_enable(&mut pins, &h);
        hw::testing::assert_send(&f);
        println!("pulse {}", size_of_val(&f));
    }
    {
        let f = c.write(&mut spi, &mut pins, &h, &[0; 8]);
        hw::testing::assert_send(&f);
        println!("write {}", size_of_val(&f));
    }
    {
        let f = c.recover(&mut pins, &h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}
