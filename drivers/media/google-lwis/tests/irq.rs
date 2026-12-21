//! Hardware mask ownership, cascaded status and one-shot delivery.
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
    Bank, Controller, Error, Fault, Invalid, Kind, Mapping, Registers, Route, Snapshot, State,
};
use google_lwis_model::Fault as Injection;
use lwis::{Broker, Control, EventId, Subscription, Tracker};
use probe::query;
use sim::Sim;

const fn event(code: u32) -> EventId {
    EventId::irq(OWNER, code)
}

#[test]
fn regular_bank_drains_only_owned_status_and_retains_other_masks() {
    let s = world();
    s.with_device(|m, _| m.inject(Injection::Regular(0x1000_00ff)));
    let mut bits = [!0; 6];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(0x20), 0x1000_0000);
        assert_eq!(m.word(0x24), 0x4000_0000);
    });
    c.set_enabled(&s, event(1), true).unwrap();
    c.set_enabled(&s, event(1), true).unwrap();
    assert_eq!(query::count_writes(&s.records(), 0x24), 1);
    s.with_device(|m, _| {
        assert_eq!(m.word(0x24), 0x4000_0002);
        m.inject(Injection::Regular(7));
        m.inject(Injection::Regular(6));
    });
    assert!(s.irq_asserted());
    let mut slots = [Snapshot::EMPTY; 1];
    let irq = c.irq_handle();
    let raw = irq.take_irq(0, &mut slots).unwrap();
    assert_eq!(raw[0].bits(), 7);
    assert_eq!(raw[0].overflow(), 6);
    let mut events = c.on_irq(&s, Ok(raw)).unwrap();
    let notice = events.next().unwrap();
    assert_eq!(notice.id, event(1));
    assert!(notice.critical && notice.overflow);
    assert_eq!(events.next(), None);
    assert!(!s.irq_asserted());
    assert_eq!(c.stop(&s), Err(Invalid::Busy.into()));
    c.set_enabled(&s, event(1), false).unwrap();
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(0x20), 0x1000_0000);
        assert_eq!(m.word(0x24), 0x4000_0000);
        assert_eq!(m.word(0x28), 0);
    });
    assert_eq!(bits, [0, 0, 0, 0, 0, !0]);
}

#[test]
fn shared_parent_votes_ordered_in_both_directions() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(0x84)), 0xf);
    s.clear_trace();
    for code in [70, 95, 98, 35] {
        c.set_enabled(&s, event(code), true).unwrap();
    }
    let t = s.records();
    assert!(query::find_write(&t, 0x68, |v| v == 0x200) < query::find_write(&t, 0x44, |v| v == 8));
    assert_eq!(query::count_writes(&t, 0x44), 1);
    assert_eq!(c.enabled(1), Ok(8));
    assert_eq!(c.enabled(2), Ok(0x220));
    assert_eq!(c.enabled(3), Ok(4));
    s.with_device(|m, _| {
        assert_eq!(m.word(0x44), 8);
        assert_eq!(m.word(0x68), 0x220);
        assert_eq!(m.word(0x84), 11);
    });
    for code in [35, 70, 95] {
        c.set_enabled(&s, event(code), false).unwrap();
    }
    assert_eq!(c.enabled(1), Ok(0));
    assert_eq!(s.with_device(|m, _| m.word(0x44)), 8);
    c.set_enabled(&s, event(98), false).unwrap();
    let t = s.records();
    let parent = query::find_write(&t, 0x44, |v| v == 0).unwrap();
    let child = query::find_write(&t, 0x84, |v| v == 15).unwrap();
    assert!(parent < child);
    c.stop(&s).unwrap();
}

#[test]
fn aggregate_emits_active_leaves_before_parent_without_silent_truncation() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    for code in [70, 95, 98, 35, 36] {
        c.set_enabled(&s, event(code), true).unwrap();
    }
    s.with_device(|m, _| {
        m.inject(Injection::Leaves(0x220, 0xf));
        m.inject(Injection::Leaves(0x20, 0));
        m.inject(Injection::Parent(16));
    });
    assert!(s.irq_asserted());
    s.clear_trace();
    let irq = c.irq_handle();
    let mut out = [Snapshot::EMPTY; 3];
    assert_eq!(irq.take_irq(1, &mut out[..2]), Err(Invalid::Storage.into()));
    assert_eq!(irq.take_irq(2, &mut out), Err(Invalid::Bank(2).into()));
    assert_eq!(irq.take_irq(5, &mut out), Err(Invalid::Bank(5).into()));
    assert_eq!(s.records().len(), 0);
    let raw = irq.take_irq(1, &mut out).unwrap();
    assert_eq!(raw.iter().map(|r| r.bank()).collect::<Vec<_>>(), [2, 3, 1]);
    assert!(!s.irq_asserted());
    let events = c.on_irq(&s, Ok(raw)).unwrap().collect::<Vec<_>>();
    assert_eq!(
        events.iter().map(|n| n.id.code()).collect::<Vec<_>>(),
        [95, 70, 98, 35, 36]
    );
    assert!(events[0].critical && events[0].overflow);
    assert!(events[1..].iter().all(|n| !n.critical && !n.overflow));
    let t = s.records();
    assert_eq!(query::count_reads(&t, 0x80), 1);
    assert_eq!(query::count_writes(&t, 0x80), 0);
    assert_eq!(query::count_writes(&t, 0x64), 1);
    s.with_device(|m, _| {
        for off in [0x40, 0x60, 0x80, 0x6c] {
            assert_eq!(m.word(off), 0);
        }
    });
    assert_eq!(c.poll(&s, 1, &mut out).unwrap().count(), 0);
}

#[test]
fn disabled_leaf_is_skipped_and_gpio_uses_no_mmio() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    c.set_enabled(&s, event(70), true).unwrap();
    s.with_device(|m, _| m.inject(Injection::Leaves(0x200, 2)));
    s.clear_trace();
    let mut out = [Snapshot::EMPTY; 3];
    assert_eq!(
        c.poll(&s, 1, &mut out).unwrap().next().unwrap().id,
        event(70)
    );
    assert_eq!(query::count_reads(&s.records(), 0x80), 0);
    s.clear_trace();
    assert_eq!(c.poll(&s, 4, &mut out).unwrap().count(), 0);
    c.set_enabled(&s, event(128), true).unwrap();
    assert_eq!(
        c.poll(&s, 4, &mut out).unwrap().next().unwrap().id,
        event(128)
    );
    c.set_enabled(&s, event(128), false).unwrap();
    assert_eq!(s.records().len(), 0);
}

#[test]
fn retry_failed_one_shot_disarm_after_mask_recovery() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    let id = event(95);
    let mut rows = [Tracker::new(id)];
    let mut broker = Broker::new(OWNER, &mut rows).unwrap();
    broker
        .set(&mut c.source(&s), id, 7, Control::ONCE | Control::QUEUE)
        .unwrap();
    s.with_device(|m, _| {
        m.inject(Injection::Leaves(32, 0));
        m.inject(Injection::Leaves(32, 0));
        m.inject(Injection::Stuck(0x68));
    });
    let mut out = [Snapshot::EMPTY; 3];
    let n = c.poll(&s, 1, &mut out).unwrap().next().unwrap();
    let at = s.now();
    assert_eq!(
        broker.emit(&mut c.source(&s), n.id, at, n.overflow),
        Err(Subscription::Source(Error::Device(Fault::Mask {
            bank: 2,
            value: 32
        })))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(broker.counter(id), Ok(0));
    assert_eq!(broker.enabled(id), Ok(true));
    assert_eq!(c.enabled(2), Ok(32));
    assert_eq!(
        c.recover(&s),
        Err(Fault::Mask { bank: 2, value: 32 }.into())
    );
    s.with_device(|m, _| m.inject(Injection::Recover));
    c.recover(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(0x44)), 8);
    let d = broker
        .emit(&mut c.source(&s), n.id, at, n.overflow)
        .unwrap();
    assert!(d.queued(7));
    assert_eq!(d.event.counter, 1);
    assert_eq!(d.overflow.unwrap().id, id.overflow());
    assert_eq!(broker.counter(id), Ok(2));
    assert_eq!(broker.enabled(id), Ok(false));
    assert_eq!(c.enabled(2), Ok(0));
    c.stop(&s).unwrap();
}

#[test]
fn failed_parent_enable_rolls_back_logical_vote() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    c.set_enabled(&s, event(2), true).unwrap();
    s.with_device(|m, _| m.inject(Injection::Stuck(0x44)));
    assert_eq!(
        c.set_enabled(&s, event(70), true),
        Err(Fault::Mask { bank: 1, value: 0 }.into())
    );
    assert_eq!(c.enabled(2), Ok(0));
    assert_eq!(c.enabled(0), Ok(4));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        c.set_enabled(&s, event(2), false),
        Err(Invalid::State.into())
    );
    s.with_device(|m, _| m.inject(Injection::Recover));
    c.recover(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(0x68), 0);
        assert_eq!(m.word(0x24), 0x4000_0004);
    });
}

#[test]
fn corrupt_descriptors_are_rejected_on_attach() {
    let s = world();
    let fail = |banks: &[Bank<'_>]| {
        let mut bits = [0; 8];
        Controller::new([block(s.mmio())], &mut bits, Config::new(OWNER, banks))
            .err()
            .unwrap()
    };
    let bank =
        |base, bits| Bank::regular(Registers::w1c(reg(0x20), 0x24), Mapping::linear(base, bits));
    let a = bank(0, 1);
    assert_eq!(fail(&[a, a]), Invalid::Event(0).into());
    assert_eq!(fail(&[a, bank(32, 1)]), Invalid::Bank(1).into());
    assert_eq!(fail(&[bank(0, 1 << 32)]), Invalid::Bank(0).into());
    assert_eq!(fail(&[bank(u32::MAX, 2)]), Invalid::Bank(0).into());
    assert_eq!(fail(&[bank(0, 0)]), Invalid::Bank(0).into());
    assert_eq!(
        fail(&[Bank {
            kind: Kind::Gpio,
            ..a
        }]),
        Invalid::Bank(0).into()
    );
    assert_eq!(
        fail(&[Bank {
            kind: Kind::Leaf { parent: 1, bit: 0 },
            ..a
        }]),
        Invalid::Bank(0).into()
    );
    assert_eq!(
        fail(&[Bank::regular(
            Registers::w1c(reg(0x20), 0x20),
            Mapping::linear(0, 1)
        )]),
        Invalid::Bank(0).into()
    );
    let conflicting = Bank::regular(Registers::w1c(reg(0x30), 0x20), Mapping::linear(16, 8));
    assert_eq!(fail(&[a, conflicting]), Invalid::Bank(1).into());
    let duplicate = Route {
        bit: 1,
        code: 0,
        critical: false,
    };
    assert_eq!(
        fail(&[Bank::gpio(Mapping::Sparse(&[duplicate; 2]))]),
        Invalid::Event(0).into()
    );
    assert_eq!(
        Controller::new([block(s.mmio())], &mut [0; 4], cfg()).err(),
        Some(Invalid::Storage.into())
    );
    let mut config = cfg();
    config.timeouts.short = core::time::Duration::ZERO;
    assert_eq!(
        Controller::new([block(s.mmio())], &mut [0; 5], config).err(),
        Some(Invalid::Interval.into())
    );
    assert_eq!(s.records().len(), 0);
}

#[test]
fn split_native_status_and_mask_fields_preserve_siblings() {
    let s = world();
    let bank = |byte: usize, base| {
        Bank::regular(
            Registers::w1c(Register::new(0, 0x20 + byte, Width::W8), 0x24 + byte),
            Mapping::linear(base, 0xff),
        )
    };
    let banks = [bank(0, 0), bank(1, 8)];
    let mut bits = [0; 2];
    let mut c = Controller::new([block(s.mmio())], &mut bits, Config::new(OWNER, &banks)).unwrap();
    c.start(&s).unwrap();
    for n in [1, 12] {
        c.set_enabled(&s, event(n), true).unwrap();
    }
    s.with_device(|m, _| {
        assert_eq!(m.word(0x24), 0x4000_1002);
        m.inject(Injection::Regular(0x1002));
    });
    let mut out = [Snapshot::EMPTY];
    assert_eq!(
        c.poll(&s, 0, &mut out).unwrap().next().unwrap().id,
        event(1)
    );
    assert_eq!(s.with_device(|m, _| m.word(0x20)), 0x1000);
    assert_eq!(
        c.poll(&s, 1, &mut out).unwrap().next().unwrap().id,
        event(12)
    );
    assert!(!s.irq_asserted());
    for invalid in [EventId::irq(0, 1), event(1).overflow(), event(16)] {
        assert_eq!(
            c.set_enabled(&s, invalid, true),
            Err(Invalid::Event(invalid.code()).into())
        );
    }
    s.with_device(|m, _| m.vanish());
    assert!(matches!(c.poll(&s, 0, &mut out), Err(Error::Gone)));
    assert_eq!(c.state(), State::Gone);
}
