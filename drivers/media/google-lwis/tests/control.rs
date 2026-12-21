//! Transaction validation, widths, cadence and lifecycle.
use google_lwis::{Block, Config, Guard, Register, Width};
use google_lwis_model::{BANKS, ID, LwisModel, ModelConfig, SIZE};
use sim::DMA_BASE;
const OWNER: u16 = 0x15;
fn world() -> Sim<LwisModel> {
    Sim::new(LwisModel::new(ModelConfig::default()), DMA_BASE)
}
fn block<M>(m: M) -> Block<M> {
    Block::new(
        m,
        SIZE,
        Width::W32,
        Guard::Probe {
            offset: 0,
            mask: u32::MAX.into(),
            expected: ID.into(),
        },
    )
}
fn cfg() -> Config<'static> {
    Config::new(OWNER, &BANKS)
}
const fn reg(offset: usize) -> Register {
    Register::dword(0, offset)
}

use google_lwis::{
    Check, Controller, Entry, Error, Fault, Invalid, Need, Progress, Read, Response, State,
    Unsupported, Wait,
};
use google_lwis_model::{DATA, FIFO, Fault as Injection};
use hw::{
    Instant,
    time::{ms, us},
};
use probe::query;
use sim::Sim;

#[test]
fn full_program_with_subwords_batches_fixed_port_and_metadata() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    assert_eq!(s.records().len(), 0);
    assert_eq!(c.state(), State::Attached);
    assert_eq!(
        c.execute_now(&s, &[], &mut Response::empty()),
        Err(Invalid::State.into())
    );
    c.start(&s).unwrap();
    assert_eq!(c.start(&s), Err(Invalid::State.into()));
    let byte = Register::new(0, DATA + 2, Width::W8);
    let pair = Register::new(0, DATA + 1, Width::W16);
    let batch = [1, 2, 3, 4, 5, 6, 7, 8];
    let entries = [
        Entry::Ignore,
        Entry::Write(reg(DATA), 0x1122_3344),
        Entry::Write(byte, 0x99),
        Entry::Modify(Check::new(pair, 0x0ff0, 0x05a0)),
        Entry::Assert(Check::new(reg(DATA), 0xffff_ffff, 0x1195_a344)),
        Entry::Read(byte),
        Entry::Wait(us(15)),
        Entry::Read(pair),
        Entry::WriteBatch {
            start: reg(DATA + 4),
            data: &batch,
            fixed: false,
        },
        Entry::WriteBatch {
            start: reg(FIFO),
            data: &batch,
            fixed: true,
        },
        Entry::ReadBatch {
            start: reg(DATA + 4),
            bytes: 8,
        },
    ];
    let need = Need::for_entries(&entries).unwrap();
    assert_eq!(
        need,
        Need {
            reads: 3,
            bytes: 11
        }
    );
    let mut out = Response {
        records: &mut [Read::EMPTY; 3],
        bytes: &mut [0; 11],
    };
    let done = s.run(c.execute(&s, &entries, &mut out)).unwrap();
    assert_eq!(
        done,
        Progress {
            completed: 11,
            used: need
        }
    );
    assert_eq!(done.last(), Some(10));
    assert_eq!(out.records[0].scalar(out.bytes), Some(0x95));
    assert_eq!(out.records[0].at, Instant::ZERO);
    assert_eq!(out.records[1].scalar(out.bytes), Some(0x95a3));
    assert_eq!(out.records[2].scalar(out.bytes), None);
    assert_eq!(out.records[2].get(out.bytes), Some(&batch[..]));
    assert_eq!(out.records[2].get(&out.bytes[..10]), None);
    assert_eq!(out.records[2].at, Instant::ZERO + us(15));
    s.with_device(|m, _| assert_eq!(m.fifo(), [0x0403_0201, 0x0807_0605]));
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.config().owner, OWNER);
}

#[test]
fn every_native_width_including_valid_all_ones() {
    for width in [Width::W8, Width::W16, Width::W32, Width::W64] {
        let s = world();
        let mut c = Controller::new(
            [Block::new(s.mmio(), SIZE, width, Guard::present(0))],
            &mut [],
            Config::new(OWNER, &[]),
        )
        .unwrap();
        c.start(&s).unwrap();
        let r = Register::new(0, DATA, width);
        let script = [Entry::Write(r, r.mask()), Entry::Read(r)];
        let mut out = Response {
            records: &mut [Read::EMPTY],
            bytes: &mut [0; 8],
        };
        let p = c.execute_now(&s, &script, &mut out).unwrap();
        assert_eq!(p.used.bytes, width.bytes());
        assert_eq!(out.records[0].scalar(out.bytes), Some(r.mask()));
        let trace = s.records();
        assert_eq!(query::count_reads(&trace, DATA), 1);
        assert_eq!(query::count_reads(&trace, 0), 5);
        assert_eq!(query::count_writes(&trace, DATA), 1);
        c.stop(&s).unwrap();
    }
}

#[test]
fn full_preflight_rejects_invalid_program_tail_without_effects() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new(
        [block(s.mmio()), block(s.mmio()).read_only()],
        &mut bits,
        cfg(),
    )
    .unwrap();
    c.start(&s).unwrap();
    let bad = Register::new(0, DATA + 3, Width::W16);
    let narrow = Register::new(0, DATA, Width::W8);
    let wide = Register::new(0, DATA, Width::W64);
    let unaligned = Register::new(0, DATA + 1, Width::W32);
    s.clear_trace();
    for (entry, why) in [
        (Entry::Read(Register::dword(2, 0)), Invalid::Block(2)),
        (Entry::Read(reg(SIZE)), Invalid::Offset(SIZE)),
        (
            Entry::Read(reg(usize::MAX - 3)),
            Invalid::Offset(usize::MAX - 3),
        ),
        (Entry::Read(bad), Invalid::Width),
        (Entry::Read(unaligned), Invalid::Width),
        (Entry::Read(wide), Invalid::Width),
        (Entry::Read(narrow), Invalid::Results),
        (Entry::Write(narrow, 256), Invalid::Width),
        (Entry::Modify(Check::new(narrow, 0x100, 0)), Invalid::Width),
        (
            Entry::Write(Register::dword(1, DATA), 1),
            Invalid::ReadOnly(1),
        ),
        (Entry::Write(reg(0), 1), Invalid::Reserved(0)),
        (
            Entry::Modify(Check::new(reg(0x24), 1, 1)),
            Invalid::Reserved(0x24),
        ),
        (Entry::Read(reg(0x80)), Invalid::Reserved(0x80)),
        (
            Entry::WriteBatch {
                start: reg(0x18),
                data: &[0; 12],
                fixed: false,
            },
            Invalid::Reserved(0x18),
        ),
        (
            Entry::ReadBatch {
                start: reg(0x78),
                bytes: 16,
            },
            Invalid::Reserved(0x78),
        ),
        (
            Entry::ReadBatch {
                start: narrow,
                bytes: 8,
            },
            Invalid::Batch,
        ),
        (
            Entry::ReadBatch {
                start: reg(DATA),
                bytes: 0,
            },
            Invalid::Batch,
        ),
        (
            Entry::ReadBatch {
                start: reg(DATA),
                bytes: usize::MAX - 3,
            },
            Invalid::Batch,
        ),
        (
            Entry::ReadBatch {
                start: reg(SIZE - 4),
                bytes: 8,
            },
            Invalid::Batch,
        ),
        (
            Entry::WriteBatch {
                start: reg(FIFO),
                data: &[1; 7],
                fixed: true,
            },
            Invalid::Batch,
        ),
        (Entry::Wait(ms(1001)), Invalid::Interval),
        (
            Entry::WriteBuffer {
                index: 3,
                offset: 0,
                data: &[1],
            },
            Invalid::Buffer(3),
        ),
    ] {
        let entries = [Entry::Write(reg(DATA), 42), entry];
        assert_eq!(
            s.run(c.execute(&s, &entries, &mut Response::empty())),
            Err(why.into())
        );
        assert_eq!(c.progress().last(), None);
    }
    assert_eq!(s.records().len(), 0);
}

#[test]
fn synchronous_budget_counts_native_words_and_disallows_worker_entries() {
    let s = world();
    let mut options = cfg();
    options.event_budget = 5;
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, options).unwrap();
    c.start(&s).unwrap();
    let base = reg(DATA);
    let mut out = Response::empty();
    s.clear_trace();
    for entry in [
        Entry::Wait(us(1)),
        Entry::Poll {
            check: Check::new(base, 0, 0),
            timeout: us(1),
            short: true,
        },
        Entry::WriteBuffer {
            index: 0,
            offset: 0,
            data: &[2],
        },
        Entry::WriteBatch {
            start: base,
            data: &[0; 20],
            fixed: true,
        },
    ] {
        assert_eq!(
            c.execute_now(&s, &[entry], &mut out),
            Err(Invalid::Context.into())
        );
    }
    assert_eq!(
        c.execute_now(&s, &[Entry::Ignore; 6], &mut out),
        Err(Invalid::Context.into())
    );
    assert_eq!(
        c.execute_now(&s, &[Entry::Modify(Check::new(base, 1, 1)); 2], &mut out),
        Err(Invalid::Context.into())
    );
    assert_eq!(s.records().len(), 0);
    c.execute_now(
        &s,
        &[Entry::WriteBatch {
            start: base,
            data: &[2; 16],
            fixed: false,
        }],
        &mut out,
    )
    .unwrap();
    assert_eq!(s.with_device(|m, _| m.word(DATA + 12)), 0x0202_0202);
}

#[test]
fn assertion_preserves_prior_results_and_reports_exact_entry() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    let mut out = Response {
        records: &mut [Read::EMPTY],
        bytes: &mut [0; 4],
    };
    let list = [
        Entry::Read(reg(0)),
        Entry::Assert(Check::new(reg(0), 0xff, 1)),
        Entry::Write(reg(DATA), 42),
    ];
    assert_eq!(
        s.run(c.execute(&s, &list, &mut out)),
        Err(Fault::Assertion {
            entry: 1,
            value: ID.into()
        }
        .into())
    );
    assert_eq!(out.records[0].scalar(out.bytes), Some(ID.into()));
    assert_eq!(c.progress().used, Need { reads: 1, bytes: 4 });
    assert_eq!(c.progress().last(), Some(0));
    assert_eq!(c.state(), State::Running);
    assert_eq!(query::count_writes(&s.records(), DATA), 0);
}

#[test]
fn timeout_cadences_are_paced_and_reusable() {
    for (short, tick) in [(false, ms(1)), (true, us(10))] {
        let s = world();
        let mut bits = [0; 5];
        let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
        c.start(&s).unwrap();
        let list = [
            Entry::Ignore,
            Entry::Poll {
                check: Check::new(reg(DATA), 1, 1),
                timeout: tick * 3,
                short,
            },
        ];
        let err = s
            .run_within(ms(20), c.execute(&s, &list, &mut Response::empty()))
            .unwrap()
            .unwrap_err();
        assert!(matches!(
            err,
            Error::Timeout {
                waiting_for: Wait::Poll(1),
                ..
            }
        ));
        assert_eq!(s.now(), Instant::ZERO + tick * 3);
        assert_eq!(query::count_reads(&s.records(), DATA), 4);
        assert_eq!(c.state(), State::Running);
        c.execute_now(&s, &[Entry::Write(reg(DATA), 1)], &mut Response::empty())
            .unwrap();
        s.run(c.execute(&s, &list, &mut Response::empty())).unwrap();
        assert_eq!(s.now(), Instant::ZERO + tick * 3);
    }
}

#[test]
fn canceled_worker_requires_explicit_abort() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    let list = [
        Entry::Write(reg(DATA), 33),
        Entry::Wait(ms(10)),
        Entry::Write(reg(DATA), 66),
    ];
    assert!(
        s.run_within(ms(1), c.execute(&s, &list, &mut Response::empty()))
            .is_none()
    );
    assert_eq!(c.state(), State::Executing);
    assert_eq!(c.stop(&s), Err(Invalid::State.into()));
    assert_eq!(c.abort(&s).unwrap().last(), Some(0));
    assert_eq!(c.abort(&s), Err(Invalid::State.into()));
    assert_eq!(s.with_device(|m, _| m.word(DATA)), 33);
    c.stop(&s).unwrap();
}

#[test]
fn probe_failure_before_handoff_and_terminal_removal() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    s.with_device(|m, _| m.inject(Injection::Identity(42)));
    assert_eq!(
        c.start(&s),
        Err(Unsupported::Identity {
            block: 0,
            value: 42
        }
        .into())
    );
    assert_eq!(c.state(), State::Failed);
    assert!(query::only_reads(&s.records()));
    s.with_device(|m, _| m.inject(Injection::Recover));
    c.recover(&s).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(
        c.execute_now(&s, &[], &mut Response::empty()),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Gone);
    s.clear_trace();
    assert_eq!(c.start(&s), Err(Error::Gone));
    assert_eq!(c.stop(&s), Err(Error::Gone));
    assert_eq!(c.abort(&s), Err(Error::Gone));
    assert_eq!(c.recover(&s), Err(Error::Gone));
    assert_eq!(s.records().len(), 0);
}

#[test]
fn sentinel_free_block_detects_absent_native_reads() {
    let s = world();
    let mut c = Controller::new(
        [Block::new(s.mmio(), SIZE, Width::W16, Guard::RejectAllOnes)],
        &mut [],
        Config::new(0, &[]),
    )
    .unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.vanish());
    let check = Check::new(Register::new(0, DATA, Width::W8), 1, 1);
    assert_eq!(
        c.execute_now(&s, &[Entry::Assert(check)], &mut Response::empty()),
        Err(Error::Gone)
    );
}
