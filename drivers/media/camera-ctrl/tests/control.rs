//! Big-endian camera scalar, batch, FIFO and frame controls.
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
const STREAM: Gate = gate(0x310);
const HOLD: Gate = gate(0x320);

use camera_ctrl::{Buffers, Command, Controller, Error, Fault, Invalid, Poll, State, Wait};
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

use camera_ctrl::{Addressing, Frame, FrameQueue, Identity, Need, Progress, Unsupported};
use hw::Instant;

#[test]
fn masked_identity_is_normalized_across_all_offsets() {
    for (offset, reg) in [
        (Width::U8, 0x84),
        (Width::U16, 0x4521),
        (Width::U24, 0x55_6677),
        (Width::U32, 0xaabb_ccdd),
    ] {
        let mut cfg = Config::new(ADDR, offset, Width::U24);
        cfg.identity = Some(Identity {
            reg: cfg.reg(reg),
            mask: 0x1f_ffe0,
            expected: 0xdab,
        });
        let (s, mut bus, mut c) = setup(cfg);
        target(&mut bus).load(reg, &[0xe0, 0x15, 0x6f]);
        assert_eq!(
            s.run(c.start(&mut bus, &s)),
            Err(Fault::Identity {
                expected: 0xdab,
                observed: 0xab
            }
            .into())
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.detected(), None);
        target(&mut bus).load(reg, &[0xe1, 0xb5, 0x6f]);
        s.run(c.start(&mut bus, &s)).unwrap();
        assert_eq!(c.detected(), Some(0xe1_b56f));
    }
}

#[test]
fn masked_changes_poll_and_timestamp_have_exact_wire_order() {
    let (s, mut bus, mut c) = setup(CFG);
    let status = CFG.reg(0x200);
    let reg = Register::new(0x210, Width::U24);
    target(&mut bus).load(0x210, &[0x12, 0x34, 0x56]);
    target(&mut bus).inject(Failure::Change {
        at: Instant::ZERO + ms(3),
        offset: 0x200,
        value: 0x86,
    });
    let list = [
        Command::Modify {
            reg,
            mask: 0x03_f00f,
            value: 0x01_ffff,
        },
        Command::Read(reg),
        Command::Poll(Poll::ignoring(status, 0x80, 6, Bound::new(ms(5), ms(1)))),
        Command::Timestamp(0x500),
        Command::ReadBatch {
            offset: 0x500,
            len: 8,
            addressing: Addressing::Single,
        },
    ];
    let mut output = [0; 11];
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(c.execute(
            &mut bus,
            &s,
            &list,
            Buffers {
                output: &mut output,
                scratch: &mut []
            }
        )),
        Ok(11)
    );
    assert_eq!(&output[..3], &[0x11, 0xf4, 0x5f]);
    assert_eq!(&output[3..], &3_000_000u64.to_le_bytes());
    assert_eq!(
        c.progress(),
        Progress {
            completed: 5,
            output: 11,
            batch: 0
        }
    );
}

#[test]
fn limits_split_linear_and_fixed_port_windows_differently() {
    let mut cfg = CFG;
    cfg.write_limit = 3;
    cfg.read_limit = 4;
    for (offset, addressing) in [(0x340, Addressing::Linear), (0x800, Addressing::Port)] {
        let (s, mut bus, mut c) = setup(cfg);
        let bytes = b"abcdefghijk";
        let list = [
            Command::WriteBatch {
                offset,
                bytes,
                addressing,
            },
            Command::ReadBatch {
                offset,
                len: bytes.len(),
                addressing,
            },
        ];
        assert_eq!(
            cfg.requirements(&list),
            Ok(Need {
                output: 11,
                scratch: 5
            })
        );
        s.run(c.start(&mut bus, &s)).unwrap();
        let mut out = [0; 11];
        for (output, scratch) in [(11, 4), (10, 5)] {
            assert_eq!(
                s.run(c.execute(
                    &mut bus,
                    &s,
                    &list,
                    Buffers {
                        output: &mut out[..output],
                        scratch: &mut [0; 5][..scratch]
                    }
                )),
                Err(Invalid::Buffers {
                    output: 11,
                    scratch: 5
                }
                .into())
            );
        }
        assert_eq!(bus.transfers, 0);
        assert_eq!(
            s.run(c.execute(
                &mut bus,
                &s,
                &list,
                Buffers {
                    output: &mut out,
                    scratch: &mut [0; 5]
                }
            )),
            Ok(11)
        );
        assert_eq!(&out, bytes);
        assert_eq!(target(&mut bus).queued(), 0);
        assert_eq!(bus.transfers, 7);
        let last = if addressing == Addressing::Linear {
            offset + 10
        } else {
            offset
        };
        assert_eq!(target(&mut bus).reads().last(), Some(&last));
    }
}

#[test]
fn all_commands_preflight_before_any_write() {
    let (s, mut bus, mut c) = setup(CFG);
    s.run(c.start(&mut bus, &s)).unwrap();
    for bad in [
        Command::Write(CFG.reg(0).set(256)),
        Command::Write(CFG.reg(65_536).set(0)),
        Command::Modify {
            reg: CFG.reg(0),
            mask: 0,
            value: 1,
        },
        Command::Poll(Poll {
            reg: CFG.reg(0),
            mask: 1,
            expected: 2,
            bound: Bound::new(ms(1), ms(1)),
        }),
        Command::ReadBatch {
            offset: 0xffff,
            len: 2,
            addressing: Addressing::Linear,
        },
        Command::ReadBatch {
            offset: 0,
            len: 65_536,
            addressing: Addressing::Single,
        },
    ] {
        let list = [Command::Write(CFG.reg(1).set(2)), bad];
        assert!(matches!(
            s.run(c.execute(&mut bus, &s, &list, Buffers::empty())),
            Err(Error::Invalid(_))
        ));
    }
    assert_eq!(bus.transfers, 0);
    let tight = Command::Poll(Poll {
        reg: CFG.reg(1),
        mask: 1,
        expected: 0,
        bound: Bound::new(ms(1), ms(0)),
    });
    assert_eq!(CFG.requirements(&[tight]), Err(Invalid::Interval.into()));
    let cmd = Command::ReadBatch {
        offset: 1,
        len: usize::MAX,
        addressing: Addressing::Port,
    };
    assert_eq!(
        CFG.requirements(&[cmd, Command::Read(CFG.reg(0))]),
        Err(Invalid::Length(1).into())
    );
    assert!(Controller::new(Config::new(Addr::new(0), Width::U8, Width::U8)).is_err());
    let cfg = Config {
        read_only: true,
        ..CFG
    };
    assert_eq!(
        cfg.requirements(&[Command::Timestamp(0)]),
        Err(Unsupported::ReadOnly.into())
    );
}

#[test]
fn polling_all_ones_is_real_data_not_adapter_loss() {
    let (s, mut bus, mut c) = setup(CFG);
    let reg = Register::new(0x610, Width::U32);
    target(&mut bus).load(reg.offset, &[0xff; 4]);
    let cmd = Command::Poll(Poll {
        reg,
        mask: 1,
        expected: 0,
        bound: Bound::new(ms(3), ms(1)),
    });
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(s.run(c.read(&mut bus, &s, reg)), Ok(u32::MAX));
    assert!(matches!(
        s.run_within(ms(5), c.execute(&mut bus, &s, &[cmd], Buffers::empty())),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Value(0x610),
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut bus, &s)).unwrap();
    bus.vanish();
    assert_eq!(s.run(c.read(&mut bus, &s, reg)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.stop(&mut bus, &s)), Err(Error::Gone));
}

#[test]
fn partial_batch_retains_confirmed_message_count() {
    let mut cfg = CFG;
    cfg.write_limit = 3;
    let (s, mut bus, mut c) = setup(cfg);
    target(&mut bus).inject(Failure::RejectAfter(4));
    s.run(c.start(&mut bus, &s)).unwrap();
    let list = [
        Command::Read(CFG.reg(0)),
        Command::WriteBatch {
            offset: 0x400,
            bytes: b"abcdefgh",
            addressing: Addressing::Linear,
        },
    ];
    assert_eq!(
        s.run(c.execute(
            &mut bus,
            &s,
            &list,
            Buffers {
                output: &mut [0],
                scratch: &mut [0; 5]
            }
        )),
        Err(Fault::I2c(i2c::ErrorKind::DataNak).into())
    );
    assert_eq!(
        c.progress(),
        Progress {
            completed: 1,
            batch: 3,
            output: 1
        }
    );
    assert_eq!(target(&mut bus).writes().len(), 4);
}

const FRAME: Frame<'static> = Frame {
    id: 5,
    hold: Some(HOLD),
    commands: &[Command::Write(CFG.reg(0x120).set(42))],
};

#[test]
fn frame_queue_refuses_collision_cancels_and_flushes() {
    assert!(FrameQueue::<0>::new().enqueue(FRAME).is_err());
    let mut q = FrameQueue::<3>::new();
    q.enqueue(FRAME).unwrap();
    assert_eq!(
        q.enqueue(Frame { id: 8, ..FRAME }),
        Err(Invalid::Occupied(5).into())
    );
    assert!(q.take(8).is_none());
    assert!(q.cancel(5));
    assert!(!q.cancel(5));
    q.enqueue(Frame { id: 8, ..FRAME }).unwrap();
    q.enqueue(Frame { id: 9, ..FRAME }).unwrap();
    q.flush_through(8);
    q.flush_through(4);
    assert!(q.take(8).is_none());
    assert_eq!(q.take(9).unwrap().id, 9);
    assert_eq!(q.enqueue(FRAME), Err(Invalid::Frame(5).into()));
}

#[test]
fn group_hold_wraps_updates_and_stream_stop_resets_id() {
    let (s, mut bus, mut c) = setup(CFG);
    s.run(c.start(&mut bus, &s)).unwrap();
    s.run(c.stream_on(&mut bus, &s, STREAM)).unwrap();
    assert_eq!(
        s.run(c.apply_frame(&mut bus, &s, FRAME, Buffers::empty())),
        Ok(0)
    );
    assert_eq!(c.last_frame(), Some(5));
    assert_eq!(
        s.run(c.apply_frame(&mut bus, &s, FRAME, Buffers::empty())),
        Err(Invalid::Frame(5).into())
    );
    s.run(c.stream_off(&mut bus, &s)).unwrap();
    assert_eq!(c.last_frame(), None);
    assert_eq!(
        target(&mut bus).writes(),
        &[(0x310, 1), (0x320, 1), (0x120, 42), (0x320, 0), (0x310, 0)]
    );
}

#[test]
fn nack_at_each_group_phase_stops_and_releases() {
    for n in 0..3 {
        let (s, mut bus, mut c) = setup(CFG);
        s.run(c.start(&mut bus, &s)).unwrap();
        s.run(c.stream_on(&mut bus, &s, STREAM)).unwrap();
        target(&mut bus).inject(Failure::RejectAfter(n));
        assert_eq!(
            s.run(c.apply_frame(&mut bus, &s, FRAME, Buffers::empty())),
            Err(Fault::I2c(i2c::ErrorKind::DataNak).into())
        );
        assert_eq!(c.held(), n == 2);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.last_frame(), None);
        s.run(c.stop(&mut bus, &s)).unwrap();
        assert_eq!(target(&mut bus).byte(0x320), 0);
        assert_eq!(target(&mut bus).byte(0x310), 0);
        assert!(!c.held());
    }
}

#[test]
fn interrupted_group_hold_recovered_before_another_stream() {
    let (s, mut bus, mut c) = setup(CFG);
    s.run(c.start(&mut bus, &s)).unwrap();
    s.run(c.stream_on(&mut bus, &s, STREAM)).unwrap();
    let update = Frame {
        commands: &[Command::Delay(ms(5))],
        ..FRAME
    };
    assert!(
        s.run_within(ms(1), c.apply_frame(&mut bus, &s, update, Buffers::empty()))
            .is_none()
    );
    assert!(c.held());
    assert_eq!(c.state(), State::Applying);
    s.run(c.start(&mut bus, &s)).unwrap();
    assert!(!c.held());
    assert_eq!(c.state(), State::Ready);
    assert_eq!(
        target(&mut bus).writes(),
        &[(0x310, 1), (0x320, 1), (0x320, 0), (0x310, 0)]
    );
}
