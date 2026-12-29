//! I²C adapter, hardware queues and synchronisation.
mod common;

use common::*;
use hw::time::us;
use i2c::{Adapter, Addr, BusError, Client, ErrorKind, Func, I2c, Msg, MsgFlags, batch::Sequencer};
use i2c_model::{BusEvent, Eeprom};
use qcom_cci::{
    Controller, Error, Fault, Invalid,
    Master::{M0, M1},
    Operation, Progress, Queue, Revision, Speed, State, Status, SyncPoint, Timing, Unsupported,
    Wait, Write, regs as r,
};
use qcom_cci_model::{Fault as Failure, ModelConfig};

#[test]
fn starts_configured_masters_and_changes_only_idle_timings() {
    let sim = world();
    let mut c = bring_up(&sim);
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.port(M1).functionality(), Func::I2C);
    sim.with_device(|m, _| {
        assert_eq!(m.word(r::IRQ_MASK_0), r::MASK_0);
        assert_eq!(m.word(r::IRQ_MASK_1), r::MASK_1);
        assert_eq!(m.word(r::I2C_M0_SCL_CTL), 0x0026_0038);
        assert_eq!(m.word(r::master(r::I2C_M0_SCL_CTL, M1)), 0x00c9_00ae);
    });
    let mut fast = Timing::linux(HZ, Speed::FastPlus).unwrap();
    fast.stretch = false;
    c.submit(M0, ADDR, Operation::Write(&[0, 4])).unwrap();
    assert_eq!(c.set_timing(M0, fast), Err(Invalid::Busy(0).into()));
    c.set_timing(M1, fast).unwrap();
    sim.with_device(|m, _| {
        assert_eq!(m.word(r::master(r::I2C_M0_MISC_CTL, M1)), 0x33);
        assert_eq!(m.word(r::master(r::I2C_M0_SCL_CTL, M1)), 0x0010_0016);
    });
    sim.run(c.wait(&sim, M0, &mut [])).unwrap();
    sim.run(c.stop(&sim)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    sim.with_device(|m, _| assert_eq!(m.word(r::IRQ_MASK_0), 0));
    sim.run(c.start(&sim)).unwrap();
    assert_eq!(c.config().masters[1], Some(fast));
}

#[test]
fn register_read_emits_a_repeated_start_and_drops_the_tag() {
    let s = world();
    let mut c = bring_up(&s);
    let mut data = [0; 3];
    s.run(Client::new(ADDR).write_read(&mut c.port(M0), &s, &[5], &mut data))
        .unwrap();
    assert_eq!(data, [5, 6, 7]);
    s.with_device(|m, _| {
        assert_eq!(
            m.bus(M0).events(),
            [
                BusEvent::Start {
                    addr: ADDR,
                    read: false,
                    ack: true
                },
                BusEvent::Write { byte: 5, ack: true },
                BusEvent::Start {
                    addr: ADDR,
                    read: true,
                    ack: true
                },
                BusEvent::Read(5),
                BusEvent::Read(6),
                BusEvent::Read(7),
                BusEvent::Stop,
            ]
        );
        let list = &m.submissions()[0];
        assert_eq!(list.queue, Queue::Sync);
        assert_eq!(list.words, [0x0003_0351, 6, 0x051b, 0x3a, 7]);
    });
}

#[test]
fn continuation_packets_make_one_write_and_explicit_stop_starts_a_new_one() {
    let s = world();
    let mut c = bring_up(&s);
    let bytes: Vec<u8> = (0..126u8).map(|v| v.wrapping_mul(5)).collect();
    let mut tx = [
        Msg::write(ADDR, &bytes).with_flags(MsgFlags::STOP),
        Msg::write(ADDR, &[128, 99]),
    ];
    s.run(c.port(M0).transfer(&s, &mut tx)).unwrap();
    let mut rx = [0; 129];
    s.run(Client::new(ADDR).write_read(&mut c.port(M0), &s, &[0], &mut rx))
        .unwrap();
    assert_eq!(rx[..125], bytes[1..]);
    assert_eq!(rx[128], 99);
    s.with_device(|m, _| {
        assert_eq!(m.submissions().len(), 3);
        assert_eq!(m.submissions()[0].words[2], 0x0a05_00f9);
        assert_eq!(
            m.bus(M0)
                .events()
                .iter()
                .filter(|e| **e == BusEvent::Stop)
                .count(),
            3
        );
    });
}

#[test]
fn concurrent_masters_route_combined_irq_and_fifo_refills() {
    let s = world();
    let mut c = bring_up(&s);
    let irq = c.irq_handle();
    let mut first = [0; 513];
    let mut second = [0; 270];
    c.submit(
        M0,
        ADDR,
        Operation::Read {
            prefix: &[9],
            len: first.len(),
        },
    )
    .unwrap();
    c.submit(
        M1,
        ADDR,
        Operation::Read {
            prefix: &[],
            len: second.len(),
        },
    )
    .unwrap();
    assert_eq!(
        c.submit(M0, ADDR, Operation::Write(&[4])),
        Err(Invalid::Busy(0).into())
    );
    s.tick();
    assert!(s.irq_asserted());
    let i = irq.take_irq().unwrap();
    assert_eq!(i.fifo, r::MASK_1);
    assert_eq!(c.on_irq(Ok(i)).unwrap(), 3);
    assert!(!s.irq_asserted());
    assert_eq!(c.service(M0, &mut first).unwrap(), Progress::Pending);
    assert_eq!(c.service(M1, &mut second).unwrap(), Progress::Pending);
    s.with_device(|m, _| assert_eq!(m.word(r::IRQ_MASK_1), r::MASK_1));
    s.tick();
    assert_eq!(c.poll(M0, &mut first).unwrap(), Progress::Pending);
    assert_eq!(c.service(M1, &mut second).unwrap(), Progress::Complete);
    s.tick();
    assert_eq!(c.poll(M0, &mut first).unwrap(), Progress::Complete);
    assert!(
        first
            .into_iter()
            .enumerate()
            .all(|(i, v)| v == (9 + i) as u8)
    );
    assert_eq!(second, [255; 270]);
    assert!(!s.irq_asserted());
}

#[test]
fn read_boundaries_and_maximum_burst() {
    let s = world();
    let mut c = bring_up(&s);
    for n in [
        1, 3, 4, 7, 11, 12, 14, 191, 192, 252, 255, 256, 257, 511, 512, 20480,
    ] {
        if cfg!(miri) && n > 512 {
            continue;
        }
        let mut out = vec![0; n];
        s.run(Client::new(ADDR).write_read(&mut c.port(M0), &s, &[0], &mut out))
            .unwrap();
        assert!(out.into_iter().enumerate().all(|(i, v)| v == i as u8));
    }
}

#[test]
fn scheduled_batch_waits_for_routed_frame_and_device_delay() {
    let s = world();
    let mut c = bring_up(&s);
    let batch = [
        Write {
            data: &[2, 0xca, 0xfe],
            delay_us: 40,
        },
        Write {
            data: &[5, 0xbe, 0xef],
            delay_us: 0,
        },
    ];
    let edge = SyncPoint {
        csid: 3,
        cid: 2,
        line: 125,
    };
    c.submit(
        M0,
        ADDR,
        Operation::Batch {
            writes: &batch,
            sync: Some(edge),
        },
    )
    .unwrap();
    s.tick();
    assert_eq!(c.poll(M0, &mut []).unwrap(), Progress::Pending);
    s.with_device(|m, _| {
        assert_eq!(m.bus(M0).events(), []);
        assert_eq!(m.line(2, 2, 125), 0);
        assert_eq!(m.line(3, 3, 125), 0);
        assert_eq!(m.line(3, 2, 124), 0);
        assert_eq!(m.line(3, 2, 125), 1);
    });
    s.tick();
    s.advance(us(39));
    s.with_device(|m, _| {
        let e = m.bus(M0).target::<Eeprom>(ADDR).unwrap();
        assert_eq!(e.data[2..4], [0xca, 0xfe]);
        assert_eq!(e.data[5], 5);
    });
    s.advance(us(1));
    assert_eq!(c.poll(M0, &mut []).unwrap(), Progress::Complete);
    s.with_device(|m, _| {
        let e = m.bus(M0).target::<Eeprom>(ADDR).unwrap();
        assert_eq!(e.data[5..7], [0xbe, 0xef]);
        assert_eq!(m.submissions()[0].queue, Queue::Sync);
    });
}

#[test]
fn invalid_tail_is_rejected_before_any_transaction() {
    let s = world();
    let mut c = bring_up(&s);
    let mut dest = [0];
    let mut list = [
        Msg::write(ADDR, &[1, 77]).with_flags(MsgFlags::STOP),
        Msg::write(ADDR, &[4, 5, 6, 7]),
        Msg::read(ADDR, &mut dest),
    ];
    assert_eq!(
        s.run(c.port(M0).transfer(&s, &mut list)),
        Err(Invalid::Prefix(4).into())
    );
    let mut bad = [Msg::write(ADDR, &[0]).with_flags(MsgFlags::NOSTART)];
    assert!(matches!(
        s.run(c.port(M0).transfer(&s, &mut bad)),
        Err(Error::Unsupported(Unsupported::Flags(_)))
    ));
    let ten = Addr::ten(0x223).unwrap();
    assert_eq!(
        c.submit(M0, ten, Operation::Write(&[1])),
        Err(Unsupported::Address(0x223).into())
    );
    assert!(matches!(
        c.submit(M0, ADDR, Operation::Write(&[1; 512])),
        Err(Error::Invalid(Invalid::Full { .. }))
    ));
    assert_eq!(
        c.submit(
            M0,
            ADDR,
            Operation::Read {
                prefix: &[],
                len: 20481
            }
        ),
        Err(Invalid::Length(20481).into())
    );
    assert_eq!(c.status(M0), Status::Idle);
    s.with_device(|m, _| assert_eq!(m.submissions(), []));
}

#[test]
fn small_fifo_revision_and_single_master() {
    let s = world_with(ModelConfig {
        version: Revision::V1_2_9,
        ..ModelConfig::default()
    });
    let mut cfg = cfg();
    cfg.masters[1] = None;
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(
        c.submit(M1, ADDR, Operation::Write(&[1])),
        Err(Invalid::Disabled(1).into())
    );
    assert_eq!(
        c.submit(
            M0,
            ADDR,
            Operation::Read {
                prefix: &[],
                len: 15
            }
        ),
        Err(Invalid::Length(15).into())
    );
    c.submit(
        M0,
        ADDR,
        Operation::Read {
            prefix: &[],
            len: 14,
        },
    )
    .unwrap();
    assert_eq!(
        c.service(M0, &mut []),
        Err(Invalid::Buffer { need: 14, have: 0 }.into())
    );
    let mut bytes = [0; 14];
    s.run(c.wait(&s, M0, &mut bytes)).unwrap();
    assert_eq!(bytes[13], 13);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::IRQ_MASK_1), 0);
        assert_eq!(m.word(r::master(r::I2C_M0_SCL_CTL, M1)), 0);
    });
}

#[test]
fn nak_uses_the_hardware_retry_count_and_resets_only_the_affected_master() {
    let s = world();
    let mut c = bring_up(&s);
    c.submit(M1, ADDR, Operation::Write(&[1, 12])).unwrap();
    let e = s
        .run(Client::new(Addr::new(0x36)).send(&mut c.port(M0), &s, &[5]))
        .unwrap_err();
    assert_eq!(e.bus_kind(), ErrorKind::NoAck);
    assert_eq!(
        e,
        Fault::Nack {
            master: 0,
            queue: 0
        }
        .into()
    );
    s.run(c.wait(&s, M1, &mut [])).unwrap();
    assert_eq!(c.status(M0), Status::Idle);
    s.with_device(|m, _| {
        let starts = m
            .bus(M0)
            .events()
            .iter()
            .filter(|e| matches!(e, BusEvent::Start { .. }))
            .count();
        assert_eq!(starts, 4);
        assert_eq!(m.bus(M1).target::<Eeprom>(ADDR).unwrap().data[1], 12);
    });
}

#[test]
fn faults_do_not_poison_following_transfers() {
    let s = world();
    let mut c = bring_up(&s);
    for (f, kind) in [
        (Failure::Level(M1), ErrorKind::Overflow),
        (Failure::Stall(M1), ErrorKind::Timeout),
        (Failure::Bus(M1), ErrorKind::Io),
        (Failure::Nack(M1), ErrorKind::NoAck),
    ] {
        s.with_device(|m, _| m.inject(f));
        let e = s
            .run(Client::new(ADDR).write_read(&mut c.port(M1), &s, &[3], &mut [0; 4]))
            .unwrap_err();
        assert_eq!(e.bus_kind(), kind);
        assert_eq!(c.status(M1), Status::Idle);
        s.with_device(|m, _| m.clear_faults());
        s.run(Client::new(ADDR).send(&mut c.port(M1), &s, &[2, 4]))
            .unwrap();
    }
}

#[test]
fn missed_halt_forces_reset_but_reset_timeout_requires_explicit_recovery() {
    let s = world();
    let mut c = bring_up(&s);
    s.with_device(|m, _| m.inject(Failure::DropWord(M0)));
    assert!(matches!(
        c.submit(M0, ADDR, Operation::Write(&[1])),
        Err(Error::Device(Fault::Queue { .. }))
    ));
    assert_eq!(c.status(M0), Status::Failed);
    s.with_device(|m, _| m.inject(Failure::Halt(M0)));
    s.run(c.recover(&s, M0)).unwrap();
    s.with_device(|m, _| m.inject(Failure::Reset));
    assert!(matches!(
        s.run(c.recover(&s, M0)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    assert_eq!(c.status(M0), Status::Failed);
    s.with_device(|m, _| m.clear_faults());
    s.run(c.recover(&s, M0)).unwrap();
    assert_eq!(c.status(M0), Status::Idle);
}

#[test]
fn start_times_out_or_rejects_unusable_timings() {
    for failure in [Failure::Timing(M1), Failure::Reset] {
        let s = world();
        let mut c = Controller::new(s.mmio(), cfg()).unwrap();
        s.with_device(|m, _| m.inject(failure));
        assert!(s.run(c.start(&s)).is_err());
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| {
            assert_eq!(m.word(r::IRQ_MASK_0), 0);
            m.clear_faults();
        });
        s.run(c.start(&s)).unwrap();
    }
}

#[test]
fn pending_sync_owns_the_cid_timer_until_completion() {
    let s = world();
    let mut c = bring_up(&s);
    let batch = [Write {
        data: &[1, 9],
        delay_us: 0,
    }];
    let op = |cid| Operation::Batch {
        writes: &batch,
        sync: Some(SyncPoint {
            csid: 1,
            cid,
            line: 17,
        }),
    };
    c.submit(M0, ADDR, op(2)).unwrap();
    assert_eq!(c.submit(M1, ADDR, op(3)), Err(Invalid::Busy(0).into()));
    s.tick();
    assert_eq!(s.with_device(|m, _| m.line(1, 2, 17)), 1);
    s.run(c.wait(&s, M0, &mut [])).unwrap();
    c.submit(M1, ADDR, op(3)).unwrap();
    assert!(matches!(
        s.run(c.wait(&s, M1, &mut [])),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.status(M1), Status::Idle);
}

#[test]
fn last_continuation_obeys_the_hardware_watermark() {
    let s = world();
    let mut c = bring_up(&s);
    c.submit(M0, ADDR, Operation::Write(&[0; 451])).unwrap();
    s.run(c.wait(&s, M0, &mut [])).unwrap();
    s.with_device(|m, _| assert_eq!(m.submissions()[0].words.len(), 127));
    assert!(matches!(
        c.submit(M0, ADDR, Operation::Write(&[0; 452])),
        Err(Error::Invalid(Invalid::Full { .. }))
    ));
}

#[test]
fn sequencer_rejects_an_invalid_tail_then_triggers_one_submission() {
    let s = world();
    let mut ctrl = bring_up(&s);
    let mut port = ctrl.port(M1);
    let writes = [
        Write {
            data: &[6, 80],
            delay_us: 7,
        },
        Write {
            data: &[9, 70],
            delay_us: 0,
        },
    ];
    let trigger = Some(SyncPoint {
        csid: 2,
        cid: 1,
        line: 6,
    });
    let mut invalid = writes;
    invalid[1].delay_us = u32::MAX;
    let mark = s.records().len();
    assert_eq!(
        Sequencer::check_batch(&port, ADDR, &invalid, trigger),
        Err(Invalid::Delay(u32::MAX).into())
    );
    assert_eq!(
        s.run(Sequencer::batch(&mut port, &s, ADDR, &invalid, trigger)),
        Err(Invalid::Delay(u32::MAX).into())
    );
    Sequencer::check_batch(&port, ADDR, &writes, trigger).unwrap();
    assert_eq!(s.records().len(), mark);
    let mut pending = core::pin::pin!(Sequencer::batch(&mut port, &s, ADDR, &writes, trigger));
    assert_eq!(s.run_within(us(20), pending.as_mut()), None);
    s.with_device(|m, _| {
        assert_eq!(m.bus(M1).events(), []);
        assert!(!m.line_for(M0, 2, 1, 6));
        assert!(!m.line_for(M1, 2, 1, 9));
        assert!(m.line_for(M1, 2, 1, 6));
    });
    s.run(pending).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.submissions().len(), 1);
        let mem = &m.bus(M1).target::<Eeprom>(ADDR).unwrap().data;
        assert_eq!([mem[6], mem[9]], [80, 70]);
    });
}

#[test]
fn sequencer_does_not_replay_after_failed_load_or_cancelled_wait() {
    let s = world();
    let mut ctrl = bring_up(&s);
    let writes = [Write {
        data: &[6, 80],
        delay_us: 0,
    }];
    s.with_device(|m, _| m.inject(Failure::DropWord(M0)));
    assert!(matches!(
        s.run(ctrl.port(M0).batch(&s, ADDR, &writes, None)),
        Err(Error::Device(Fault::Queue { .. }))
    ));
    assert_eq!(ctrl.status(M0), Status::Idle);
    s.with_device(|m, _| m.clear_faults());
    let trigger = Some(SyncPoint {
        csid: 1,
        cid: 2,
        line: 9,
    });
    assert_eq!(
        s.run_within(us(20), ctrl.port(M0).batch(&s, ADDR, &writes, trigger)),
        None
    );
    assert_eq!(ctrl.status(M0), Status::Running);
    assert_eq!(
        ctrl.port(M0).check_batch(ADDR, &writes, None),
        Err(Invalid::Busy(0).into())
    );
    s.run(ctrl.recover(&s, M0)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.line(1, 2, 9), 0);
        assert_eq!(m.bus(M0).target::<Eeprom>(ADDR).unwrap().data[6], 6);
    });
    s.run(ctrl.port(M0).batch(&s, ADDR, &writes, None)).unwrap();
    s.with_device(|m, _| assert_eq!(m.bus(M0).target::<Eeprom>(ADDR).unwrap().data[6], 80));
}

#[test]
fn long_queue_revision_loads_long_programs_and_deep_fifos() {
    let s = world_with(ModelConfig {
        version: Revision::V1_10_0,
        fifo_words: 300,
        ..ModelConfig::default()
    });
    let mut c = bring_up(&s);
    // 200 register writes, one word each, in one submission.
    let data: Vec<[u8; 2]> = (0..200).map(|i| [i, !i]).collect();
    let writes: Vec<Write<'_>> = data
        .iter()
        .map(|d| Write {
            data: d,
            delay_us: 0,
        })
        .collect();
    let list = Operation::Batch {
        writes: &writes,
        sync: None,
    };
    c.submit(M0, ADDR, list).unwrap();
    s.run(c.wait(&s, M0, &mut [])).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.submissions().len(), 1);
        assert_eq!(m.submissions()[0].words.len(), 204);
        let e = m.bus(M0).target::<Eeprom>(ADDR).unwrap();
        assert!((0..200).all(|i: u8| e.data[usize::from(i)] == !i));
    });
    // The timer queue has the same 32 words as before.
    let sync = Some(SyncPoint {
        csid: 0,
        cid: 0,
        line: 1,
    });
    assert!(matches!(
        c.submit(
            M0,
            ADDR,
            Operation::Batch {
                writes: &writes[..32],
                sync
            }
        ),
        Err(Error::Invalid(Invalid::Full { have: 32, .. }))
    ));
    // More than 64 words may be waiting at one threshold interrupt.
    let mut out = vec![0; if cfg!(miri) { 1500 } else { 35840 }];
    s.run(Client::new(ADDR).write_read(&mut c.port(M1), &s, &[0], &mut out))
        .unwrap();
    assert!(out.iter().all(|&b| b == 255));
    let read = Operation::Read {
        prefix: &[],
        len: 35841,
    };
    assert_eq!(c.submit(M0, ADDR, read), Err(Invalid::Length(35841).into()));
}
