//! Modem-only shutdown with the AP controllers still in use.
mod common;
use common::{deliver, pending, stop};
use hw::Mmio;
use ipa::{Ip, Table, rule::Pointer};
use qcom_gsi::{self as gsi, Remote, RemoteOp, Slot, regs::GENERIC_CMD};
use qcom_ipa::{
    Area, Buffer, Delay, Error, Fault, Invalid, State, Wait,
    modem::recovery::{Phase, Recovery, Restart},
    regs::{self, STRIDE},
    tables::Key,
};
use qcom_ipa_model::fixture::{self as f, DOWN, EE, REMOTE_RX, REMOTE_TX, UP};
const PLAN: Restart = Restart {
    managed: 1 << UP,
    close: 1 << DOWN,
    ..Restart::new(EE, 521)
};
fn issued(s: &f::System) -> Vec<u32> {
    s.with_device(|m, _| {
        m.gsi
            .commands
            .iter()
            .filter_map(|&(r, v)| (r == GENERIC_CMD).then_some(v))
            .collect()
    })
}
fn expected(retry: bool) -> Vec<u32> {
    let tx = |op| Remote::new(EE, 3, op).encode().unwrap();
    let mut words = vec![tx(RemoteOp::EnableFlow); 1 + usize::from(retry)];
    words.extend([
        tx(RemoteOp::Halt),
        Remote::new(EE, 1, RemoteOp::Halt).encode().unwrap(),
        tx(RemoteOp::DisableFlow),
    ]);
    words
}
#[test]
fn halt_drop_clear_flush_drain_release_and_zero_only_modem_allocations() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let pointer = Pointer::Local(0x80);
    for table in qcom_ipa::memory::TABLES {
        let ids = if matches!(table, Table::Filter(_)) {
            [UP, REMOTE_TX]
        } else {
            [1, 4]
        };
        for index in ids {
            for hashed in [true, false] {
                s.run(c.set_pointer(
                    &s,
                    &mut cmd,
                    Key {
                        table,
                        index,
                        hashed,
                    },
                    Some(pointer),
                ))
                .unwrap();
            }
        }
    }
    let areas = [
        Area::ModemHeader,
        Area::ModemContexts,
        Area::Modem,
        Area::ApHeader,
        Area::ApContexts,
        Area::Nat,
    ];
    for area in areas {
        s.run(c.write(&s, &mut cmd, area, 0, &[0x55; 32])).unwrap();
    }
    let status = |id: u8| regs::ENDP_STATUS.at(id as usize, STRIDE);
    let timer = regs::ENDP_INIT_HOL_BLOCK_TIMER.at(REMOTE_RX as usize, STRIDE);
    s.with_device(|m, _| {
        m.set(timer, 0x101);
        m.set(status(REMOTE_TX), 1 | (2 * u32::from(REMOTE_RX)));
        m.set(regs::STATE_AGGR_ACTIVE, 1 << DOWN);
    });
    let before = s.mmio().read(status(UP));
    assert_ne!(before, 0);
    {
        let mut recovery = Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, PLAN).unwrap();
        assert_eq!(recovery.phase(), Phase::Hold);
        s.run(recovery.finish(&s, |_| panic!("unexpected record")))
            .unwrap();
        assert_eq!(recovery.phase(), Phase::Done);
        s.run(recovery.finish(&s, |_| {})).unwrap();
    }
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.draining(), None);
    assert_eq!(s.mmio().read(status(UP)), 0);
    assert_eq!(s.mmio().read(status(REMOTE_TX)), 0);
    assert_eq!(c.active(), Ok(0));
    let hold = regs::ENDP_INIT_HOL_BLOCK_EN.at(REMOTE_RX as usize, STRIDE);
    assert_eq!(s.mmio().read(hold), 1);
    assert_eq!(issued(&s), expected(false));
    assert_eq!(s.mmio().read(timer), 0x101);
    s.with_device(|m, _| {
        let writes: Vec<_> = m
            .writes
            .iter()
            .filter_map(|&(r, v)| (r == hold.offset).then_some(v))
            .collect();
        assert_eq!(writes, [1, 1]);
        assert!(!m.writes.iter().any(|&(r, _)| r == timer.offset));
        for table in qcom_ipa::memory::TABLES {
            for hashed in [true, false] {
                match table {
                    Table::Filter(_) => {
                        assert_eq!(m.pointer(table, hashed, REMOTE_TX), Some(cmd.empty()));
                        assert_eq!(m.pointer(table, hashed, UP), Some(cmd.empty()));
                    }
                    Table::Route(_) => {
                        assert_eq!(m.pointer(table, hashed, 1), Some(cmd.empty()));
                        assert_eq!(m.pointer(table, hashed, 4), Some(pointer));
                    }
                }
            }
        }
        for (index, area) in areas.iter().enumerate() {
            let local = usize::from(c.local(*area, 0, 32).unwrap());
            let value = if index < 3 { 0 } else { 0x55 };
            assert_eq!(m.sram[local..local + 32], [value; 32]);
        }
    });
    c.check_guards().unwrap();
    assert_eq!(
        c.restore_status(1 << REMOTE_TX),
        Err(Invalid::Direction.into())
    );
    c.restore_status(PLAN.managed).unwrap();
    assert_eq!(s.mmio().read(status(UP)), before);
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn cancelled_remote_command_and_all_immediate_batches_resume_without_replay() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    s.with_device(|m, _| {
        m.gsi.stalled = true;
        m.gsi.defer = true;
        m.commands.clear();
    });
    {
        let mut recovery = Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, PLAN).unwrap();
        pending(recovery.finish(&s, |_| {}));
        assert_eq!(recovery.phase(), Phase::Hold);
        assert_eq!(recovery.remaining(), 1 << REMOTE_TX);
        s.with_device(|m, _| m.gsi.stalled = false);
        for phase in [
            Phase::Filters,
            Phase::Filters,
            Phase::Routes,
            Phase::Flush,
            Phase::Exceptions,
            Phase::Exceptions,
            Phase::Drain,
        ] {
            assert!(matches!(
                s.run(recovery.finish(&s, |_| {})),
                Err(Error::Timeout {
                    waiting_for: Wait::Transfer,
                    ..
                })
            ));
            assert_eq!(recovery.phase(), phase);
            deliver(&s, 0);
        }
        assert!(matches!(
            s.run(recovery.finish(&s, |_| {})),
            Err(Error::Timeout {
                waiting_for: Wait::Pipeline,
                ..
            })
        ));
        assert_eq!(recovery.phase(), Phase::Drain);
        deliver(&s, 0);
        assert!(matches!(
            s.run(recovery.finish(&s, |_| {})),
            Err(Error::Timeout {
                waiting_for: Wait::Transfer,
                ..
            })
        ));
        assert_eq!(recovery.phase(), Phase::Zero);
        deliver(&s, 0);
        s.run(recovery.finish(&s, |_| {})).unwrap();
    }
    s.with_device(|m, _| {
        m.gsi.defer = false;
        assert_eq!(m.commands.len(), 21);
    });
    assert_eq!(issued(&s), expected(false));
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn refuse_invalid_environment_selectors_and_resume_firmware_retry() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    for bad in [
        Restart::new(0, 7),
        Restart::new(3, 7),
        Restart::new(EE, 1 << 48),
        Restart {
            managed: 1 << DOWN,
            ..PLAN
        },
        Restart {
            managed: 1 << REMOTE_TX,
            ..PLAN
        },
        Restart {
            close: 1 << f::LAN,
            ..PLAN
        },
        Restart {
            close: 1 << REMOTE_RX,
            ..PLAN
        },
    ] {
        assert!(Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, bad).is_err());
    }
    assert_eq!(issued(&s), Vec::<u32>::new());
    s.with_device(|m, _| m.gsi.replies.extend([(6, 0), (1, 0), (2, 0), (1, 0)]));
    let mut recovery = Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, PLAN).unwrap();
    assert_eq!(
        s.run(recovery.finish(&s, |_| {})),
        Err(Fault::Gsi(gsi::Fault::Remote(6)).into())
    );
    assert_eq!(recovery.phase(), Phase::Hold);
    s.run(recovery.finish(&s, |_| {})).unwrap();
    assert_eq!(issued(&s), expected(true));
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn alternate_hold_modes_preserve_unmanaged_ap_filter() {
    for delay in [Delay::Endpoint, Delay::External] {
        let pipes = f::pipes();
        let s = f::system(&pipes);
        let mut cfg = f::config(&pipes);
        cfg.delay = delay;
        let (mut c, mut g) = f::boot_with(&s, cfg);
        let mut slots = [Slot::new(); 16];
        let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
        let mut slots = [Slot::new(); 8];
        let mut pool = [Buffer::new(s.alloc(512, 64))];
        let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
        let pointer = Pointer::Local(0x180);
        let key = Key {
            table: Table::Filter(Ip::V4),
            index: UP,
            hashed: false,
        };
        s.run(c.set_pointer(&s, &mut cmd, key, Some(pointer)))
            .unwrap();
        let plan = Restart {
            halt: false,
            ..Restart::new(EE, 32)
        };
        let mut recovery = Recovery::new(&mut c, &mut g, &mut cmd, &mut lan, plan).unwrap();
        s.run(recovery.finish(&s, |_| {})).unwrap();
        assert_eq!(issued(&s), Vec::<u32>::new());
        s.with_device(|m, _| {
            assert_eq!(m.pointer(key.table, key.hashed, key.index), Some(pointer));
            let r = regs::ENDP_INIT_CTRL.at(REMOTE_TX as usize, STRIDE);
            let values: Vec<_> = m
                .writes
                .iter()
                .filter_map(|&(at, v)| (at == r.offset).then_some(v))
                .collect();
            if delay == Delay::External {
                assert_eq!(values, Vec::<u32>::new());
            } else {
                assert_eq!(values, [2, 0]);
            }
        });
        stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    }
}
