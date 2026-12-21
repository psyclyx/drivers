//! Gated calibration, alias recovery and voice coil drivers.
use camera_ctrl::{Config, Gate, Register, Width};
use camera_ctrl_model::{CameraModel, ModelConfig};
use i2c::Addr;
const ADDR: Addr = Addr::new(0x32);
const CFG: Config<Addr> = Config::new(ADDR, Width::U16, Width::U8);
const fn gate(offset: u32) -> Gate {
    let reg = Register::new(offset, Width::U8);
    Gate {
        enable: reg.set(1),
        release: reg.set(0),
    }
}

const HOLD: Gate = gate(0x320);

use camera_ctrl::{Controller, Error, Fault, Invalid, Poll, State, Wait};
use camera_ctrl_model::Fault as Failure;
use hw::{Bound, time::ms};
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
type S = Sim<FlatRegs>;

fn setup(cfg: Config<Addr>) -> (S, SimI2c, Controller<Addr>) {
    let model = CameraModel::new(ModelConfig {
        offset: cfg.offset,
        fifo: Some(0x800),
        reset: 0,
    });
    let bus = SimI2c::new(TargetBus::new().with(cfg.target, model));
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        bus,
        Controller::new(cfg).unwrap(),
    )
}
fn target(bus: &mut SimI2c) -> &mut CameraModel {
    bus.bus.target_mut(ADDR).unwrap()
}

use camera_ctrl::{Actuator, Motor, Page, Progress, Unsupported};
use hw::Instant;

const SECOND: Addr = Addr::new(0x34);
const PAGE: Page<Addr> = Page {
    target: Some(SECOND),
    select: Some(CFG.reg(0x400).set(7)),
    gate: Some(HOLD),
    ready: Some(Poll {
        reg: CFG.reg(0x324),
        mask: 1,
        expected: 0,
        bound: Bound::new(ms(2), ms(1)),
    }),
    offset: 0x200,
    len: 5,
};
fn alias(bus: &mut SimI2c) -> &mut CameraModel {
    bus.bus.target_mut(SECOND).unwrap()
}

#[test]
fn calibration_pages_concatenate_selected_target_then_alias() {
    let (s, mut bus, mut c) = setup(Config {
        read_limit: 2,
        ..CFG
    });
    bus.bus
        .attach(SECOND, CameraModel::new(ModelConfig::default()));
    target(&mut bus).load(0x200, b"ABCDE");
    alias(&mut bus).load(0x200, b"FGHIJ");
    let pages = [
        Page {
            target: None,
            ..PAGE
        },
        PAGE,
    ];
    let mut out = [0; 11];
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(s.run(c.read_pages(&mut bus, &s, &pages, &mut out)), Ok(10));
    assert_eq!(&out, b"ABCDEFGHIJ\x00");
    assert_eq!(
        alias(&mut bus).writes(),
        &[(0x400, 7), (0x320, 1), (0x320, 0)]
    );
    assert_eq!(
        target(&mut bus).writes(),
        &[(0x400, 7), (0x320, 1), (0x320, 0)]
    );
    assert_eq!(
        c.progress(),
        Progress {
            completed: 2,
            output: 10,
            batch: 0
        }
    );
}

#[test]
fn calibration_rejects_second_page_before_enable() {
    let (s, mut bus, mut c) = setup(CFG);
    s.run(c.start(&mut bus, &s)).unwrap();
    let bad = Page {
        target: Some(Addr::new(0)),
        ..PAGE
    };
    assert_eq!(
        s.run(c.read_pages(&mut bus, &s, &[PAGE, bad], &mut [0; 10])),
        Err(Invalid::Target.into())
    );
    assert_eq!(
        s.run(c.read_pages(&mut bus, &s, &[PAGE], &mut [0; 4])),
        Err(Invalid::Buffers {
            output: 5,
            scratch: 0
        }
        .into())
    );
    assert_eq!(bus.transfers, 0);
    let cfg = Config {
        read_only: true,
        ..CFG
    };
    assert_eq!(cfg.page_bytes(&[PAGE]), Err(Unsupported::ReadOnly.into()));
    assert_eq!(
        cfg.page_bytes(&[Page {
            select: None,
            gate: None,
            ..PAGE
        }]),
        Ok(5)
    );
}

#[test]
fn failed_alias_read_saves_short_count_and_releases_correct_target() {
    let (s, mut bus, mut c) = setup(Config {
        read_limit: 2,
        ..CFG
    });
    bus.bus
        .attach(SECOND, CameraModel::new(ModelConfig::default()));
    alias(&mut bus).inject(Failure::Read(0x204));
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(c.read_pages(&mut bus, &s, &[PAGE], &mut [0; 5])),
        Err(Fault::I2c(i2c::ErrorKind::NoAck).into())
    );
    assert_eq!(
        c.progress(),
        Progress {
            completed: 0,
            output: 4,
            batch: 4
        }
    );
    assert!(!c.held());
    assert_eq!(alias(&mut bus).writes().last(), Some(&(0x320, 0)));
    assert_eq!(target(&mut bus).writes(), &[]);
}

#[test]
fn page_timeout_and_failed_release_retained_until_stop() {
    for nack in [false, true] {
        let (s, mut bus, mut c) = setup(CFG);
        bus.bus
            .attach(SECOND, CameraModel::new(ModelConfig::default()));
        alias(&mut bus).load(0x324, &[1]);
        if nack {
            alias(&mut bus).inject(Failure::RejectAfter(2));
        }
        s.run(c.start(&mut bus, &s)).unwrap();
        let e = s
            .run(c.read_pages(&mut bus, &s, &[PAGE], &mut [0; 5]))
            .unwrap_err();
        if nack {
            assert_eq!(e, Fault::I2c(i2c::ErrorKind::DataNak).into());
        } else {
            assert!(matches!(
                e,
                Error::Timeout {
                    waiting_for: Wait::Value(0x324),
                    ..
                }
            ));
        }
        assert_eq!(c.held(), nack);
        s.run(c.stop(&mut bus, &s)).unwrap();
        assert_eq!(alias(&mut bus).byte(0x320), 0);
        assert_eq!(target(&mut bus).writes(), &[]);
    }
}

fn lens(m: Motor) -> (S, SimI2c, Actuator<Addr>) {
    let cfg = Config::new(ADDR, Width::U8, Width::U8);
    let (s, b, _) = setup(cfg);
    (s, b, Actuator::new(cfg, m).unwrap())
}

#[test]
fn ak7375_ramps_in_64_step_codes_and_parks() {
    let (s, mut bus, mut a) = lens(Motor::AK7375);
    s.run(a.start(&mut bus, &s, 0)).unwrap();
    s.run(a.move_to(&mut bus, &s, 130)).unwrap();
    assert_eq!(a.position(), Some(130));
    assert_eq!(
        target(&mut bus).writes(),
        &[(2, 0), (0, 4), (1, 0), (0, 8), (1, 0), (0, 8), (1, 0x20)]
    );
    assert_eq!(
        s.run(a.set(&mut bus, &s, 4096)),
        Err(Invalid::Position(4096).into())
    );
    s.run(a.stop(&mut bus, &s)).unwrap();
    assert_eq!(a.position(), None);
    assert_eq!(
        target(&mut bus).writes()[7..],
        [
            (0, 4),
            (1, 0x20),
            (0, 0),
            (1, 0x20),
            (0, 0),
            (1, 0),
            (2, 0x40)
        ]
    );
}

#[test]
fn dw9807_waits_for_busy_before_moving_and_reports_stuck_park() {
    let (s, mut bus, mut a) = lens(Motor::DW9807);
    target(&mut bus).load(5, &[1]);
    target(&mut bus).inject(Failure::Change {
        at: Instant::ZERO + ms(3),
        offset: 5,
        value: 0,
    });
    s.run(a.start(&mut bus, &s, 0)).unwrap();
    s.run(a.set(&mut bus, &s, 999)).unwrap();
    assert_eq!(target(&mut bus).reads(), &[5; 4]);
    assert_eq!(target(&mut bus).writes(), &[(2, 0), (3, 3), (4, 0xe7)]);
    target(&mut bus).load(5, &[1]);
    assert!(matches!(
        s.run_within(ms(12), a.stop(&mut bus, &s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Value(5),
            ..
        }))
    ));
    assert_eq!(target(&mut bus).byte(2), 1);
    assert_eq!(a.state(), State::Stopped);
}

#[test]
fn interrupted_motion_forgets_position_and_shuts_down_without_guessing() {
    let (s, mut bus, mut a) = lens(Motor::AK7375);
    s.run(a.start(&mut bus, &s, 0)).unwrap();
    assert!(s.run_within(ms(2), a.move_to(&mut bus, &s, 400)).is_none());
    assert_eq!(a.position(), None);
    let n = target(&mut bus).writes().len();
    s.run(a.stop(&mut bus, &s)).unwrap();
    assert_eq!(&target(&mut bus).writes()[n..], &[(2, 0x40)]);
}

#[test]
fn motor_profile_checks_every_field() {
    for m in [
        Motor {
            fixed: 0x40,
            ..Motor::AK7375
        },
        Motor {
            step: 0,
            ..Motor::DW9807
        },
        Motor {
            max: 0,
            ..Motor::DW9807
        },
        Motor {
            shift: 32,
            ..Motor::DW9807
        },
        Motor {
            dac: CFG.reg(4),
            ..Motor::AK7375
        },
    ] {
        assert!(matches!(
            Actuator::new(CFG, m),
            Err(Error::Invalid(Invalid::Motor))
        ));
    }
    let m = Motor {
        fixed: 0x81,
        shift: 1,
        max: 40,
        dac: CFG.reg(4),
        ..Motor::DW9807
    };
    assert_eq!(m.encode(3).unwrap().value, 0x87);
}
