//! Split focus messages, DSP acknowledgement and application service.
#[path = "common/lens.rs"]
mod common;
use camera_ctrl::{
    Actuator, Error, Fault, Invalid, State, Unsupported, Wait,
    actuator::{
        Ak737x, Travel,
        sem1215::{APP_BYTES, Application, Outcome, Payload, Status},
    },
    lc898128::{Axes, Command, Controller, Entry, Info, Mode},
};
use camera_ctrl_model::{
    Fault as BusFault,
    lens::{Chip, Fault as Inject},
};
use common::*;
use hw::time::{ms, us};
use proptest::prelude::*;

#[test]
fn split_profiles_check_bus_and_travel_before_access() {
    for travel in [
        Travel {
            minimum: 251,
            ..MOTION
        },
        Travel {
            maximum: 249,
            ..MOTION
        },
        Travel { step: 0, ..MOTION },
        Travel {
            maximum: 4096,
            ..MOTION
        },
    ] {
        assert!(matches!(
            Actuator::ak737x(AK, travel),
            Err(Error::Invalid(Invalid::Motor))
        ));
        assert!(Actuator::sem1215s(SEM, travel, fast()).is_err());
    }
    assert!(Actuator::ak737x(SEM, MOTION).is_err());
    assert!(Actuator::sem1215s(AK, MOTION, fast()).is_err());
    assert!(Controller::new(SEM, fast()).is_err());
    let mut cfg = OIS;
    cfg.write_limit = 3;
    assert!(Controller::new(cfg, fast()).is_err());
}

#[test]
fn ak737x_two_messages_per_step_and_raw_telemetry() {
    let (sim, mut b) = world(Chip::Ak737x);
    let mut cfg = AK;
    cfg.write_limit = 1;
    cfg.identity = Some(Ak737x::Ak7377.identity(0x4a));
    let mut a = Actuator::ak737x(cfg, MOTION).unwrap();
    assert_eq!(
        sim.run(a.start(&mut b, &sim, 99)),
        Err(Invalid::Position(99).into())
    );
    assert_eq!(lens(&mut b).messages(), &[]);
    sim.run(a.start(&mut b, &sim, 100)).unwrap();
    sim.run(a.move_to(&mut b, &sim, 300)).unwrap();
    assert_eq!(
        sim.run(a.move_to(&mut b, &sim, 921)),
        Err(Invalid::Position(921).into())
    );
    assert_eq!(a.position(), Some(300));
    assert_eq!(sim.run(a.hall(&mut b, &sim)), Ok(0xabc));
    assert_eq!(sim.run(a.voltage(&mut b, &sim)), Ok(0x4a));
    let before = sim.now();
    assert_eq!(sim.run(a.temperature(&mut b, &sim)), Ok(0x56));
    assert!(sim.now() >= before + us(300));
    assert!(matches!(
        a.sem1215_service(),
        Err(Error::Unsupported(Unsupported::Control))
    ));
    sim.run(a.stop(&mut b, &sim)).unwrap();
    let target = lens(&mut b);
    assert_eq!(target.positions(), &[180, 260, 300, 250]);
    assert_eq!(
        &target.messages()[..5],
        &[(2, 1), (0, 1), (1, 1), (0, 1), (1, 1)]
    );
    assert_eq!(target.byte(2), 0x40);
    assert_eq!(target.violations(), 0);
}

#[test]
fn ak737x_product_and_active_checks() {
    let (sim, mut b) = world(Chip::Ak737x);
    let mut cfg = AK;
    cfg.identity = Some(Ak737x::Ak7314.identity(0x4a));
    let mut a = Actuator::ak737x(cfg, MOTION).unwrap();
    assert_eq!(
        sim.run(a.start(&mut b, &sim, 120)),
        Err(Fault::Identity {
            expected: 0x19,
            observed: 0x13
        }
        .into())
    );
    assert_eq!(lens(&mut b).messages(), &[]);
    lens(&mut b).load(0x4a, &[0x19]);
    sim.run(a.start(&mut b, &sim, 120)).unwrap();
    lens(&mut b).load(2, &[0x20]);
    assert_eq!(sim.run(a.hall(&mut b, &sim)), Err(Fault::Mode(0x20).into()));
}

#[test]
fn sem_focus_serializes_the_shared_controller() {
    let (sim, mut b) = world(Chip::Sem1215s);
    let mut a = drive();
    let initial = Status {
        version: 0x0123_4567,
        focus: 1,
        stabilizer: 1,
    };
    assert_eq!(
        sim.run(a.sem1215_service().unwrap().status(&mut b, &sim)),
        Ok(initial)
    );
    sim.run(a.start(&mut b, &sim, 500)).unwrap();
    assert_eq!(
        sim.run(a.hall(&mut b, &sim)),
        Err(Unsupported::Control.into())
    );
    assert_eq!(
        sim.run(a.sem1215_service().unwrap().quiesce(&mut b, &sim)),
        Err(Invalid::State.into())
    );
    sim.run(a.set(&mut b, &sim, 0x32f)).unwrap();
    assert_eq!(
        sim.run(a.sem1215_service().unwrap().status(&mut b, &sim)),
        Ok(Status {
            focus: 2,
            ..initial
        })
    );
    let target = lens(&mut b);
    assert_eq!(target.messages(), &[(0x200, 1), (0x204, 1), (0x205, 1)]);
    assert_eq!((target.byte(0x204), target.byte(0x205)), (0x2f, 3));
    assert_eq!(target.positions(), &[0x32f]);
    sim.run(a.stop(&mut b, &sim)).unwrap();
    let target = lens(&mut b);
    assert_eq!(target.positions().last(), Some(&MOTION.park));
    assert_eq!(target.byte(0x201), 1);
    assert_eq!(target.violations(), 0);
}

#[test]
fn sem_activation_and_status_waits_are_bounded() {
    for (fault, reg) in [(Inject::LostEnable, 0x200), (Inject::Stuck, 0x201)] {
        let (sim, mut b) = world(Chip::Sem1215s);
        let mut a = drive();
        lens(&mut b).inject(fault);
        let timeout = sim.run_within(ms(8), async {
            a.start(&mut b, &sim, 500).await?;
            a.set(&mut b, &sim, 513).await
        });
        assert!(
            matches!(timeout,Some(Err(Error::Timeout{waiting_for:Wait::Value(r),..})) if r==reg)
        );
        assert_eq!(a.state(), State::Failed);
        sim.run(a.stop(&mut b, &sim)).unwrap();
        assert_eq!(lens(&mut b).positions(), &[]);
        assert_eq!(lens(&mut b).byte(0x200), 0);
    }
}

#[test]
fn interrupted_split_does_not_park_from_a_guessed_code() {
    for nack in [false, true] {
        let (sim, mut b) = world(Chip::Sem1215s);
        let mut a = drive();
        sim.run(a.start(&mut b, &sim, 500)).unwrap();
        if nack {
            lens(&mut b).inject(Inject::Bus(BusFault::RejectAfter(1)));
            assert_eq!(
                sim.run(a.set(&mut b, &sim, 278)),
                Err(Fault::I2c(i2c::ErrorKind::DataNak).into())
            );
        } else {
            assert!(sim.run_within(us(1500), a.set(&mut b, &sim, 278)).is_none());
        }
        assert_eq!(a.position(), None);
        let n = lens(&mut b).messages().len();
        sim.run(a.stop(&mut b, &sim)).unwrap();
        assert_eq!(&lens(&mut b).messages()[n..], &[(0x200, 1)]);
        assert_eq!(lens(&mut b).positions().len(), usize::from(!nack));
    }
}

fn image(version: u32) -> Vec<u8> {
    let mut data: Vec<u8> = (0..APP_BYTES).map(|i| i.wrapping_mul(101) as u8).collect();
    data[APP_BYTES - 12..APP_BYTES - 8].copy_from_slice(&version.to_le_bytes());
    data
}

#[test]
fn sem_image_and_scratch_validation_precede_programming() {
    assert!(Application::parse(&[0; 48]).is_err());
    assert!(Application::parse(&image(0)).is_err());
    let (sim, mut b) = world(Chip::Sem1215s);
    let mut cfg = SEM;
    cfg.write_limit = 64;
    let mut a = Actuator::sem1215s(cfg, MOTION, fast()).unwrap();
    let data = image(0x0123_4567);
    let app = Application::parse(&data).unwrap();
    let mut svc = a.sem1215_service().unwrap();
    assert_eq!(
        sim.run(svc.install(&mut b, &sim, app, Payload::Bytes128, &mut [0; 130])),
        Err(Invalid::Length(128).into())
    );
    assert_eq!(
        sim.run(svc.install(&mut b, &sim, app, Payload::Bytes64, &mut [0; 65])),
        Err(Invalid::Buffers {
            output: 0,
            scratch: 66
        }
        .into())
    );
    assert_eq!(
        sim.run(svc.install(&mut b, &sim, app, Payload::Bytes32, &mut [0; 34])),
        Ok(Outcome::Current)
    );
    assert_eq!(svc.transferred(), 0);
    assert_eq!(lens(&mut b).messages(), &[]);
}

#[test]
fn sem_application_payloads_and_handshake() {
    let data = image(0x3a45_8cfe);
    let app = Application::parse(&data).unwrap();
    for p in [
        Payload::Bytes32,
        Payload::Bytes64,
        Payload::Bytes128,
        Payload::Bytes256,
    ] {
        let (sim, mut b) = world(Chip::Sem1215s);
        lens(&mut b).load(0, &[1, 2]);
        lens(&mut b).load(0x200, &[1, 2]);
        let mut a = drive();
        let mut svc = a.sem1215_service().unwrap();
        let initial = sim.now();
        let mut scratch = vec![0; p.staging()];
        let r = sim.run_within(ms(23_000), svc.install(&mut b, &sim, app, p, &mut scratch));
        assert_eq!(
            r,
            Some(Ok(Outcome::Installed {
                previous: 0x0123_4567
            }))
        );
        let blocks = APP_BYTES / p.bytes();
        assert!(sim.now() >= initial + ms(460 + 20 * blocks as u64));
        assert_eq!(svc.transferred(), APP_BYTES);
        let target = lens(&mut b);
        assert_eq!(target.application(), &data);
        assert_eq!(&target.messages()[..3], &[(0, 1), (0x200, 1), (0x1000, 1)]);
        assert_eq!(target.messages().len(), blocks + 5);
        assert!(
            target.messages()[3..blocks + 3]
                .iter()
                .all(|item| *item == (0x1100, p.bytes()))
        );
        assert_eq!(
            &target.messages()[blocks + 3..],
            &[(0x1002, 2), (0x1000, 1)]
        );
        assert_eq!(target.violations(), 0);
        assert_eq!(
            sim.run(svc.status(&mut b, &sim)).unwrap().version,
            app.version()
        );
    }
}

#[test]
fn sem_interruption_has_whole_block_progress_only() {
    let (sim, mut b) = world(Chip::Sem1215s);
    let data = image(0x8765_4321);
    let app = Application::parse(&data).unwrap();
    let mut a = drive();
    let mut svc = a.sem1215_service().unwrap();
    let mut scratch = [0; 258];
    assert!(
        sim.run_within(
            ms(91),
            svc.install(&mut b, &sim, app, Payload::Bytes256, &mut scratch)
        )
        .is_none()
    );
    assert_eq!(svc.transferred(), 512);
    assert_eq!(
        sim.run(svc.install(&mut b, &sim, app, Payload::Bytes256, &mut scratch)),
        Err(Invalid::State.into())
    );
    let target = lens(&mut b);
    assert_eq!(target.application(), &data[..512]);
    assert_eq!(target.byte(0x1000), 7);
    assert!(a.interrupted_update());
    assert_eq!(sim.run(a.stop(&mut b, &sim)), Err(Invalid::State.into()));
    assert_eq!(
        sim.run(a.start(&mut b, &sim, 200)),
        Err(Invalid::State.into())
    );
}

#[test]
fn sem_failed_check_or_reset_cannot_report_success() {
    let data = image(0x3a45_8cfe);
    let app = Application::parse(&data).unwrap();
    for (fault, why, reset) in [
        (
            Inject::Checksum,
            Fault::Checksum {
                expected: app.checksum(),
                observed: app.checksum() ^ 1,
            },
            false,
        ),
        (Inject::Loader(9), Fault::Update(9), false),
        (
            Inject::Version,
            Fault::Version {
                expected: app.version(),
                observed: 0x0123_4567,
            },
            true,
        ),
    ] {
        let (sim, mut b) = world(Chip::Sem1215s);
        let mut a = drive();
        lens(&mut b).inject(fault);
        assert_eq!(
            sim.run(a.sem1215_service().unwrap().install(
                &mut b,
                &sim,
                app,
                Payload::Bytes256,
                &mut [0; 258]
            )),
            Err(why.into())
        );
        assert_eq!(a.state(), State::Failed);
        assert_eq!(lens(&mut b).byte(0x1000) == 0x80, reset);
    }
}

const ENABLE: Command = Command::Enable {
    retain: true,
    drift: true,
};

#[test]
fn lc898128_boot_preview_and_standby_order() {
    let (sim, mut b) = world(Chip::Ak737x);
    let mut c = stabilizer();
    let info = sim.run(c.start(&mut b, &sim, Entry::Booted)).unwrap();
    assert_eq!(
        (info.vendor, info.user, info.model, info.version),
        (11, 12, 13, 14)
    );
    assert_eq!(
        (info.calibration, info.revision, info.actuator, info.gyro),
        (21, 22, 23, 24)
    );
    assert_eq!(sim.run(c.gyro_gains(&mut b, &sim)), Ok([-128, 258]));
    let seq = [
        Command::Center(Axes::Both),
        Command::PanTilt(true),
        Command::Mode(Mode::StillPreview2),
        Command::Ssc(true),
        ENABLE,
    ];
    sim.run(c.apply(&mut b, &sim, &seq)).unwrap();
    assert_eq!(c.completed(), seq.len());
    assert_eq!(c.state(), State::Streaming);
    sim.run(c.apply(&mut b, &sim, &[Command::Pause])).unwrap();
    assert_eq!(c.state(), State::Ready);
    sim.run(c.stop(&mut b, &sim)).unwrap();
    sim.run(c.stop(&mut b, &sim)).unwrap();
    let target = dsp(&mut b);
    assert_eq!(
        target.commands(),
        &[
            (0xc000, 0x00e0_50d4),
            (0xf010, 3),
            (0xf011, 1),
            (0xf013, 5),
            (0xf01c, 1),
            (0xf012, 7),
            (0xf012, 8),
            (0xf012, 0),
            (0xf01c, 0),
            (0xf010, 0),
            (0xf019, 1)
        ]
    );
    assert_eq!(target.violations(), 0);
    let n = target.commands().len();
    assert_eq!(sim.run(c.start(&mut b, &sim, Entry::Wake)), Ok(info));
    let target = dsp(&mut b);
    assert_eq!(
        &target.commands()[n..],
        &[
            (0xc000, 0x00d0_1008),
            (0xd000, 0x90),
            (0xf019, 0),
            (0xc000, 0x00e0_50d4)
        ]
    );
    assert_eq!(target.violations(), 0);
}

#[test]
fn lc898128_bad_boot_does_not_issue_servo_commands() {
    let (sim, mut b) = world(Chip::Ak737x);
    let mut c = stabilizer();
    dsp(&mut b).inject(Inject::Rom(3));
    assert_eq!(
        sim.run(c.start(&mut b, &sim, Entry::Booted)),
        Err(Fault::Identity {
            expected: 10,
            observed: 3
        }
        .into())
    );
    assert_eq!(
        sim.run(c.apply(&mut b, &sim, &[ENABLE])),
        Err(Invalid::State.into())
    );
    sim.run(c.stop(&mut b, &sim)).unwrap();
    assert_eq!(dsp(&mut b).commands(), &[(0xc000, 0x00e0_50d4)]);
}

#[test]
fn lc898128_stuck_command_and_stop_recovery() {
    let (sim, mut b) = world(Chip::Ak737x);
    let mut c = stabilizer();
    sim.run(c.start(&mut b, &sim, Entry::Booted)).unwrap();
    dsp(&mut b).inject(Inject::Stuck);
    assert!(matches!(
        sim.run_within(ms(5), c.apply(&mut b, &sim, &[Command::Ssc(true), ENABLE])),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Value(0xf100),
            ..
        }))
    ));
    assert_eq!(c.completed(), 0);
    assert!(sim.run(c.stop(&mut b, &sim)).is_err());
    assert_eq!(dsp(&mut b).commands().len(), 2);
    dsp(&mut b).complete();
    sim.run(c.stop(&mut b, &sim)).unwrap();
    assert_eq!(dsp(&mut b).commands()[3], (0xf01c, 0));
    assert_eq!(dsp(&mut b).violations(), 0);
}

#[test]
fn lc898128_cancelled_standby_retries_only_acknowledgement() {
    let (sim, mut b) = world(Chip::Ak737x);
    let mut c = stabilizer();
    sim.run(c.start(&mut b, &sim, Entry::Booted)).unwrap();
    assert!(sim.run_within(us(2500), c.stop(&mut b, &sim)).is_none());
    assert_eq!(c.state(), State::Applying);
    assert_eq!(dsp(&mut b).commands().last(), Some(&(0xf019, 1)));
    let n = dsp(&mut b).commands().len();
    sim.run(c.stop(&mut b, &sim)).unwrap();
    assert_eq!(dsp(&mut b).commands().len(), n);
    assert_eq!(c.state(), State::Stopped);
}

proptest! {
    #[test]
    fn capture_and_metadata_are_unambiguous(a in any::<u32>(),b in any::<u32>(),n in 0u32..8){
        let mode=Mode::from_raw(n).unwrap();
        let op=Command::Mode(mode).encode();
        prop_assert_eq!((op.reg.offset,op.value),(0xf013,n));
        let i=Info::decode(a,b);
        prop_assert_eq!([i.vendor,i.user,i.model,i.version],a.to_be_bytes());
        prop_assert_eq!([i.calibration,i.revision,i.actuator,i.gyro],b.to_be_bytes());
    }
    #[test]
    fn split_latches_round_trip(position in 0u16..4096){
        let (sim,mut b)=world(Chip::Ak737x);
        let motion=Travel{minimum:0,maximum:4095,..MOTION};
        let mut a=Actuator::ak737x(AK,motion).unwrap();
        sim.run(a.start(&mut b,&sim,0)).unwrap();
        sim.run(a.set(&mut b,&sim,position)).unwrap();
        prop_assert_eq!(lens(&mut b).positions(),&[position]);
        let (sim,mut b)=world(Chip::Sem1215s);
        let position=position&1023;
        let mut a=Actuator::sem1215s(SEM,Travel{maximum:1023,..motion},fast()).unwrap();
        sim.run(a.start(&mut b,&sim,0)).unwrap();
        sim.run(a.set(&mut b,&sim,position)).unwrap();
        prop_assert_eq!(lens(&mut b).positions(),&[position]);
    }
}

#[test]
fn sem_application_delay_policy_is_used_per_payload() {
    use camera_ctrl::actuator::sem1215::Timeouts;
    let data = image(0x3a45_8cfe);
    let app = Application::parse(&data).unwrap();
    let (sim, mut bus) = world(Chip::Sem1215s);
    let mut a = drive();
    assert_eq!(a.sem1215_service().unwrap().timeouts(), Timeouts::LINUX);
    let timing = Timeouts {
        enable: us(13),
        payload: us(7),
        verify: us(41),
        reboot: us(97),
    };
    let mut svc = a.sem1215_with_timeouts(timing).unwrap();
    assert_eq!(svc.timeouts(), timing);
    let start = sim.now();
    sim.run(svc.install(&mut bus, &sim, app, Payload::Bytes256, &mut [0; 258]))
        .unwrap();
    assert_eq!(sim.now(), start + us(13 + 7 * 128 + 41 + 97));
}
