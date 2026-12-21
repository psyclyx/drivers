//! Use both independent SPMI sequencers on one target bus.
mod common;
use common::world;
use hw::time::us;
use s51xx_power::{Flags, Operation, Request, Reset, Signal};
use s5910::regs::DCXO_LPM;
use spmi_model::TargetBus;

const ON: [s5910::Step; 1] = [s5910::Step {
    register: DCXO_LPM,
    value: 8,
    delay: us(40),
}];
const OFF: [s5910::Step; 1] = [s5910::Step {
    register: DCXO_LPM,
    value: 0x21,
    delay: us(20),
}];
const WARM: [cp_pmic::Step; 1] = [cp_pmic::Step {
    register: 0x678,
    value: 0xa4,
    delay: us(42),
}];

fn targets() -> TargetBus {
    let mut bus = TargetBus::default();
    s5910_model::Model::attach(
        &mut bus,
        12,
        s5910_model::ModelConfig {
            mode: 0x21,
            identification: 0x48,
        },
    )
    .unwrap();
    cp_pmic_model::Model::attach(
        &mut bus,
        5,
        cp_pmic_model::ModelConfig {
            otp: 0x4ae,
            version: 0x15,
        },
    )
    .unwrap();
    bus
}

#[test]
fn repeat_clock_restart_and_warm_pmic() {
    let (s, mut c, mut m) = world(Flags::DCXO | Flags::PMIC);
    let mut bus = targets();
    let mut clock = s5910::Controller::new(s5910::Config::new(12, &ON, &OFF)).unwrap();
    let mut pmic = cp_pmic::Controller::new(cp_pmic::Config::new(5, 0x4ae, &WARM)).unwrap();
    let peer = m.clone();
    let mut callbacks = async |r| {
        peer.request(r)?;
        match r {
            Request::ClockRestart => {
                let v = clock.restart(&mut bus, &s).await.unwrap();
                assert_eq!((v.before, v.after), (0x21, 8));
            }
            Request::PmicReset => {
                assert_eq!(pmic.otp_version(&mut bus, &s).await.unwrap(), 0x15);
                pmic.warm_reset(&mut bus, &s).await.unwrap();
            }
            Request::ClockShutdown => clock.shutdown(&mut bus, &s).await.unwrap(),
            other => panic!("unexpected {other:?}"),
        }
        Ok(())
    };
    for op in [
        Operation::Start,
        Operation::Reset(Reset::Cold),
        Operation::Reset(Reset::Warm),
    ] {
        s.run(c.apply(&s, &mut m, &mut callbacks, op)).unwrap();
    }
    m.signal(Signal::PeerActive, true);
    s.run(c.apply(&s, &mut m, &mut callbacks, Operation::Shutdown))
        .unwrap();
    assert_eq!(
        common::requests(&m),
        [
            Request::ClockRestart,
            Request::PmicReset,
            Request::ClockShutdown
        ]
    );
    assert_eq!(pmic.state(), cp_pmic::State::Ready);
    assert_eq!(clock.state(), s5910::State::Off);
    assert_eq!(m.violations(), 0);
}

/// Both peripherals share the same GPIO owner and bus turnaround.
#[test]
fn shared_gpio_spmi_with_clock_retry() {
    use hw::time::ms;
    use probe::Removal;
    use s51xx_power_model::{Model, ModelConfig};
    use spmi_bitbang_model::{
        Fault, Model as Wires,
        fixture::{self, kind},
    };

    let s = fixture::world();
    let mut pins = Model::new(s.clone(), ModelConfig::default());
    let mut c = s51xx_power::Controller::new(s51xx_power::Config {
        flags: Flags::PMIC | Flags::DCXO,
        ..s51xx_power::Config::new(pins.config().pins())
    })
    .unwrap();
    c.configure(&mut pins).unwrap();
    let mut wires = Wires::default();
    wires.bus = targets();
    wires.inject(Fault::Nack);
    let plan = Removal::after(u64::MAX);
    let mut clock = s5910::Controller::new(s5910::Config::new(12, &ON, &OFF)).unwrap();
    let mut pmic = cp_pmic::Controller::new(cp_pmic::Config::new(5, 0x4ae, &WARM)).unwrap();
    let run = fixture::exercise(&s, &plan, &mut wires, async |bus| {
        let peer = pins.clone();
        let mut callback = async |req| {
            match req {
                Request::ClockRestart => {
                    let v = clock.restart(bus, &s).await.map_err(kind)?;
                    assert_eq!((v.before, v.after), (0x21, 8));
                }
                Request::PmicReset => {
                    assert_eq!(pmic.otp_version(bus, &s).await.map_err(kind)?, 0x15);
                    pmic.warm_reset(bus, &s).await.map_err(kind)?;
                }
                Request::ClockShutdown => clock.shutdown(bus, &s).await.map_err(kind)?,
                other => panic!("unexpected request {other:?}"),
            }
            peer.request(req)
        };
        for op in [
            Operation::Start,
            Operation::Reset(Reset::Cold),
            Operation::Reset(Reset::Warm),
        ] {
            c.apply(&s, &mut pins, &mut callback, op)
                .await
                .map_err(kind)?;
        }
        pins.signal(Signal::PeerActive, true);
        c.apply(&s, &mut pins, &mut callback, Operation::Shutdown)
            .await
            .map_err(kind)
    });
    s.run_within(ms(3000), run).expect("bounded").unwrap();
    fixture::verify(&s);
    assert_eq!(wires.errors, 0);
    assert_eq!(pins.violations(), 0);
    let traffic = wires
        .history
        .iter()
        .map(|t| (t.page.sid(), t.accepted))
        .collect::<Vec<_>>();
    assert_eq!(
        traffic,
        [
            (12, true),
            (12, false),
            (12, true),
            (12, true),
            (12, true),
            (5, true),
            (5, true),
            (12, true),
            (12, true)
        ]
    );
    assert_eq!(clock.state(), s5910::State::Off);
    assert_eq!(pmic.state(), cp_pmic::State::Ready);
    println!("shared SPMI {} MMIO accesses", plan.accesses());
}
