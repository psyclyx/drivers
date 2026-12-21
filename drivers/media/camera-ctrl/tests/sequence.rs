//! Timed frame submissions over the CCI hardware sequencer.
mod common;

use camera_ctrl::{
    Chip, Command, Config, Controller, Error, Fault, Frame, FrameQueue, Gate, Invalid, Register,
    Sensor, State, Unsupported, Width, frame::Storage, sensor::Controls,
};
use camera_ctrl_model::{
    CameraModel, Fault as Reject, ModelConfig,
    sensor::{Fault as Injection, ModelConfig as SensorConfig, SensorModel},
};
use common::{ADDRESS, CHIPS, cci_config, request, setup, table};
use core::time::Duration;
use hw::time::us;
use i2c::{Addr, ErrorKind};
use qcom_cci::{Controller as Cci, Master::M0, Queue, Status, SyncPoint};
use qcom_cci_model::{CciModel, ModelConfig as HostConfig};
use sim::{DMA_BASE, Sim, SimMmio};

type Host = Cci<SimMmio<CciModel>>;
type World = Sim<CciModel>;
const EVENT: SyncPoint = SyncPoint {
    csid: 2,
    cid: 1,
    line: 1204,
};

fn bus(model: CciModel) -> (World, Host) {
    let world = Sim::new(model, DMA_BASE);
    let mut host = Cci::new(world.mmio(), cci_config()).unwrap();
    world.run(host.start(&world)).unwrap();
    (world, host)
}

fn streaming(chip: Chip) -> (World, Host, Sensor) {
    let mut model = CciModel::new(HostConfig::default());
    model
        .bus_mut(M0)
        .attach(ADDRESS, SensorModel::new(SensorConfig::new(chip)));
    let (world, mut host) = bus(model);
    let mut sensor = Sensor::new(ADDRESS, chip).unwrap();
    world.run(async {
        let b = &mut host.port(M0);
        sensor.start(b, &world).await.unwrap();
        sensor
            .configure(b, &world, setup(chip, &table(chip)))
            .await
            .unwrap();
        sensor.stream_on(b, &world).await.unwrap();
    });
    (world, host, sensor)
}

fn target(m: &mut CciModel) -> &mut SensorModel {
    m.bus_mut(M0).target_mut(ADDRESS).unwrap()
}

fn next() -> Controls {
    Controls {
        frame: 1360,
        exposure: 832,
        ..request()
    }
}

#[test]
fn every_write_only_profile_arms_one_whole_frame() {
    for chip in CHIPS.into_iter().filter(|&c| c != Chip::Imx858) {
        let (s, mut host, mut sensor) = streaming(chip);
        let mark = s.with_device(|m, _| m.submissions().len());
        {
            let mut port = host.port(M0);
            let mut pending =
                core::pin::pin!(sensor.update_batch(&mut port, &s, 4, next(), Some(EVENT)));
            assert_eq!(s.run_within(us(50), pending.as_mut()), None);
            s.with_device(|m, _| {
                assert_eq!(m.submissions().len(), mark + 1);
                assert_eq!(m.submissions()[mark].queue, Queue::Sync);
                assert_eq!(
                    m.submissions()[mark].words[1],
                    (u32::from(EVENT.line) << 4) | 3
                );
                assert!(!target(m).held());
                assert_eq!(target(m).frame().unwrap().coarse, request().exposure);
                assert!(!m.line_for(M0, EVENT.csid, EVENT.cid + 1, EVENT.line));
                assert!(!m.line_for(M0, EVENT.csid, EVENT.cid, EVENT.line - 1));
                assert!(m.line_for(M0, EVENT.csid, EVENT.cid, EVENT.line));
            });
            s.run(pending).unwrap();
        }
        assert_eq!(sensor.last_frame(), Some(4));
        assert_eq!(sensor.controls(), Some(next()));
        let count = next()
            .program(chip, common::mode(chip), Some(request().frame))
            .unwrap()
            .commands()
            .len();
        assert_eq!(sensor.progress().completed, count);
        s.with_device(|m, _| {
            assert_eq!(m.submissions().len(), mark + 1);
            let dev = target(m);
            let frame = dev.frame().unwrap();
            assert_eq!((frame.lines, frame.coarse), (next().frame, next().exposure));
            assert!(!dev.held());
            assert_eq!(dev.violation(), None);
        });
        assert_eq!(
            s.run(sensor.update(&mut host.port(M0), &s, 4, request())),
            Err(Invalid::Frame(4).into())
        );
        s.run(sensor.update_batch(&mut host.port(M0), &s, 5, request(), None))
            .unwrap();
        s.run(sensor.stop(&mut host.port(M0), &s)).unwrap();
        s.run(host.stop(&s)).unwrap();
    }
}

#[test]
fn masked_software_update_and_bad_trigger_leave_the_frame_available() {
    for chip in [Chip::Imx858, Chip::Imx471] {
        let (s, mut host, mut sensor) = streaming(chip);
        let mark = s.records().len();
        let err = s
            .run(sensor.update_batch(
                &mut host.port(M0),
                &s,
                11,
                next(),
                Some(SyncPoint { csid: 4, ..EVENT }),
            ))
            .unwrap_err();
        if chip == Chip::Imx858 {
            assert!(matches!(err, Error::Unsupported(Unsupported::Sequence(_))));
        } else {
            assert!(matches!(err, Error::Device(Fault::I2c(_))));
        }
        assert_eq!(s.records().len(), mark);
        assert_eq!(sensor.state(), State::Streaming);
        assert_eq!(sensor.controls(), Some(request()));
        assert_eq!(sensor.last_frame(), None);
        s.run(sensor.update(&mut host.port(M0), &s, 11, next()))
            .unwrap();
        s.run(sensor.stop(&mut host.port(M0), &s)).unwrap();
    }
}

#[test]
fn missing_trigger_times_out_without_replaying_the_frame() {
    let (s, mut host, mut sensor) = streaming(Chip::Imx471);
    let mark = s.with_device(|m, _| m.submissions().len());
    let err = s
        .run(sensor.update_batch(&mut host.port(M0), &s, 1, next(), Some(EVENT)))
        .unwrap_err();
    assert_eq!(err, Fault::I2c(ErrorKind::Timeout).into());
    assert_eq!(host.status(M0), Status::Idle);
    assert_eq!(sensor.state(), State::Failed);
    assert_eq!(sensor.last_frame(), None);
    s.with_device(|m, _| {
        assert_eq!(m.submissions().len(), mark + 1);
        assert_eq!(m.line(EVENT.csid, EVENT.cid, EVENT.line), 0);
        assert_eq!(target(m).frame().unwrap().coarse, request().exposure);
    });
    s.run(sensor.stop(&mut host.port(M0), &s)).unwrap();
    s.with_device(|m, _| assert!(!target(m).streaming()));
}

#[test]
fn a_nack_at_any_payload_byte_preserves_the_unconfirmed_hold() {
    let mut rejected = 0;
    for n in 0..=24 {
        let (s, mut host, mut sensor) = streaming(Chip::Imx471);
        s.with_device(|m, _| target(m).inject(Injection::Bus(Reject::RejectAfter(n))));
        let result = s.run(sensor.update_batch(&mut host.port(M0), &s, 1, next(), None));
        if result.is_ok() {
            break;
        }
        rejected += 1;
        assert_eq!(result, Err(Fault::I2c(ErrorKind::NoAck).into()));
        assert_eq!(sensor.controls(), Some(request()));
        assert_eq!(sensor.progress().completed, 0);
        assert_eq!(sensor.state(), State::Failed);
        s.run(sensor.stop(&mut host.port(M0), &s)).unwrap();
        s.with_device(|m, _| {
            assert!(!target(m).held());
            assert!(!target(m).streaming());
        });
    }
    assert_eq!(rejected, 12);
}

const CFG: Config<Addr> = Config::new(ADDRESS, Width::U16, Width::U8);
const fn gate(offset: u32) -> Gate {
    let r = CFG.reg(offset);
    Gate {
        enable: r.set(1),
        release: r.set(0),
    }
}

fn raw() -> (World, Host, Controller<Addr>) {
    let mut model = CciModel::new(HostConfig::default());
    model.bus_mut(M0).attach(
        ADDRESS,
        CameraModel::new(ModelConfig {
            offset: CFG.offset,
            fifo: None,
            reset: 0,
        }),
    );
    let (s, mut host) = bus(model);
    let mut device = Controller::new(CFG).unwrap();
    s.run(device.start(&mut host.port(M0), &s)).unwrap();
    s.run(device.stream_on(&mut host.port(M0), &s, gate(0x100)))
        .unwrap();
    (s, host, device)
}
fn inspect(s: &World) -> [u8; 4] {
    s.with_device(|m, _| {
        let target = m.bus(M0).target::<CameraModel>(ADDRESS).unwrap();
        [0x100, 0x104, 0x209, 0x400].map(|r| target.byte(r))
    })
}
fn program(delay: Duration) -> [Command<'static>; 2] {
    let mut op = Register::new(0x208, Width::U24).set(0x0012_5634);
    op.delay = delay;
    [Command::Write(op), Command::Write(CFG.reg(0x400).set(3))]
}
fn frame<'a>(commands: &'a [Command<'a>]) -> Frame<'a> {
    Frame {
        id: 7,
        commands,
        hold: Some(gate(0x104)),
    }
}

#[test]
fn cancel_after_first_message_recovers_without_the_trailing_write() {
    let (s, mut host, mut device) = raw();
    let mut storage = Storage::<4>::new();
    let list = program(us(600));
    assert_eq!(
        s.run_within(
            us(40),
            device.apply_batch(&mut host.port(M0), &s, frame(&list), None, &mut storage)
        ),
        None
    );
    assert_eq!(host.status(M0), Status::Running);
    assert_eq!(device.state(), State::Applying);
    assert_eq!(device.last_frame(), None);
    assert_eq!(inspect(&s), [1, 1, 0x56, 0]);
    s.run(host.recover(&s, M0)).unwrap();
    s.run(device.stop(&mut host.port(M0), &s)).unwrap();
    s.advance(us(650));
    assert_eq!(inspect(&s), [0, 0, 0x56, 0]);
}

#[test]
fn frame_queue_delay_rounding_staging_and_hardware_capacity() {
    let (s, mut host, mut device) = raw();
    let mark = s.records().len();
    let list = program(Duration::from_nanos(1));
    let mut storage = Storage::<4>::new();
    let mut port = host.port(M0);
    assert_eq!(
        s.run(device.apply_batch(&mut port, &s, frame(&list), None, &mut Storage::<3>::new())),
        Err(Invalid::Length(4).into())
    );
    assert_eq!(
        s.run(device.apply_batch(&mut port, &s, frame(&[]), None, &mut storage)),
        Err(Invalid::Length(0).into())
    );
    assert_eq!(
        s.run(device.apply_batch(
            &mut port,
            &s,
            frame(&program(Duration::MAX)),
            None,
            &mut storage
        )),
        Err(Invalid::Interval.into())
    );
    let full = [list[0]; 12];
    assert!(matches!(
        s.run(device.apply_batch(
            &mut port,
            &s,
            frame(&full),
            Some(EVENT),
            &mut Storage::<14>::new()
        )),
        Err(Error::Device(Fault::I2c(_)))
    ));
    assert_eq!(s.records().len(), mark);
    let mut q = FrameQueue::<2>::new();
    q.enqueue(frame(&list)).unwrap();
    s.run(device.apply_batch(&mut port, &s, q.take(7).unwrap(), None, &mut storage))
        .unwrap();
    assert_eq!(device.last_frame(), Some(7));
    assert_eq!(inspect(&s), [1, 0, 0x56, 3]);
    s.with_device(|m, _| {
        let words = &m.submissions().last().unwrap().words;
        assert_eq!(words[5], 38 << 4 | 2);
    });
    assert_eq!(
        s.run(device.apply_batch(&mut port, &s, frame(&list), None, &mut storage)),
        Err(Invalid::Frame(7).into())
    );
    s.run(device.stop(&mut port, &s)).unwrap();
}
