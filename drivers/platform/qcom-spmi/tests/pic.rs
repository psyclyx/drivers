//! Chained interrupt service, shared latches and interrupted registration.
mod common;
use common::{PON, SOURCE, config, world};
use gpio::Trigger;
use hw::time::us;
use probe::{Faulty, fault::DropWrites, query};
use qcom_spmi::{Config, Controller, Error, Fault, Invalid, Source, regs, wire};
use qcom_spmi_model::{ArbModel, Fault as Injection, INTR, Qpnp, RW, windows};
use sim::{DMA_BASE, Sim};
use spmi::Peripheral;
use spmi_model::Ram;

fn signal(s: &Sim<ArbModel>, page: Peripheral, levels: u8) {
    s.with_device(|m, _| m.bus.target::<Qpnp<Ram>>(page).unwrap().input(levels));
}
fn error() -> Error {
    Error::Invalid(Invalid::State)
}

#[test]
fn shared_pages_summary_and_direct_scan() {
    let sources = [
        Source { page: PON, bit: 0 },
        Source { page: PON, bit: 6 },
        Source {
            page: Peripheral::new(1, 0x44).unwrap(),
            bit: 5,
        },
        Source {
            page: Peripheral::new(7, 0xfc).unwrap(),
            bit: 7,
        },
    ];
    let mut model = world();
    for (apid, i) in [(31, 2), (511, 3)] {
        let page = sources[i].page;
        model.assign(apid, page, 0, true);
        model.bus.attach(page, Qpnp::new(Ram::default()));
    }
    let s = Sim::new(model, DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(windows(&m), Config::HOLI);
    assert!(c.pic::<0>().is_err());
    c.start(&s).unwrap();
    assert_eq!(c.pic::<0>().unwrap().take_irq().unwrap().count(), 0);
    for src in sources.into_iter().rev() {
        s.run(c.enable(&s, src, Trigger::Rising)).unwrap();
    }
    assert!(matches!(
        c.pic::<2>(),
        Err(Error::Invalid(Invalid::Capacity))
    ));
    let pic = c.pic::<3>().unwrap();
    assert_eq!(pic.pages(), 3);
    for summaries in [true, false] {
        s.with_device(|d, _| d.show_summary(summaries));
        signal(&s, PON, 0x41);
        signal(&s, sources[2].page, 0x20);
        signal(&s, sources[3].page, 0x80);
        assert!(s.irq_asserted());
        s.clear_trace();
        let batch = pic.take_irq().unwrap();
        let trace = s.records();
        for group in [0, 15] {
            assert_eq!(query::reads(&trace, INTR + 4 * group).count(), 1);
        }
        for (apid, bits) in [(7, 0x41), (31, 0x20), (511, 0x80)] {
            let base = RW + wire::offset(apid, 0, false);
            assert_eq!(
                query::reads(&trace, base + regs::IRQ_STATUS.offset).count(),
                1
            );
            let mut clears = query::writes(&trace, base + regs::IRQ_CLEAR.offset);
            assert_eq!(clears.next().map(|(_, v)| v), Some(bits));
            assert_eq!(clears.next(), None);
        }
        assert!(!s.irq_asserted());
        // Writes to the same page, including clearing a sibling, must
        // not let the PIC acknowledge a latched line a second time.
        s.run(PON.write(&mut c, &s, 0x40, &[1])).unwrap();
        let mut n = 0;
        for event in batch {
            assert_eq!(event.source(), sources[n]);
            s.run(c.on_irq(&s, event)).unwrap();
            assert!(!s.irq_asserted());
            assert!(pic.take_irq().unwrap().next().is_none());
            n += 1;
        }
        assert_eq!(n, sources.len());
        for src in sources {
            signal(&s, src.page, 0);
        }
    }
    for src in sources {
        s.run(c.disable(&s, src)).unwrap();
    }
    c.stop(&s).unwrap();
}

#[test]
fn old_event_cannot_clear_a_new_edge() {
    let s = Sim::new(world(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(windows(&m), config());
    c.start(&s).unwrap();
    s.run(c.enable(&s, SOURCE, Trigger::Rising)).unwrap();
    signal(&s, PON, 2);
    let stale = c.irq_handle(SOURCE).unwrap().take_irq().unwrap().unwrap();
    s.run(c.disable(&s, SOURCE)).unwrap();
    s.run(c.enable(&s, SOURCE, Trigger::Falling)).unwrap();
    signal(&s, PON, 0);
    assert_eq!(s.run(c.on_irq(&s, stale)), Err(error()));
    assert!(s.irq_asserted());
    let event = c.irq_handle(SOURCE).unwrap().take_irq().unwrap().unwrap();
    s.run(c.on_irq(&s, event)).unwrap();
    assert!(!s.irq_asserted());
}

#[test]
fn recover_issued_clear_without_destroying_later_edge() {
    let s = Sim::new(world(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(windows(&m), config());
    c.start(&s).unwrap();
    s.run(c.enable(&s, SOURCE, Trigger::Both)).unwrap();
    let irq = c.irq_handle(SOURCE).unwrap();
    signal(&s, PON, 2);
    let first = irq.take_irq().unwrap().unwrap();
    s.with_device(|d, _| d.inject(Injection::Stall));
    assert_eq!(s.run_within(us(0), c.on_irq(&s, first)), None);
    assert!(!s.irq_asserted());
    signal(&s, PON, 0);
    s.with_device(|d, _| d.release());
    s.run(c.recover(&s)).unwrap();
    assert!(s.irq_asserted());
    let second = c.irq_handle(SOURCE).unwrap().take_irq().unwrap().unwrap();
    s.with_device(|d, _| d.inject(Injection::Failure));
    assert_eq!(
        s.run(c.on_irq(&s, second)),
        Err(Error::Device(Fault::Failure))
    );
    assert!(c.irq_handle(SOURCE).is_err());
    assert!(c.pic::<1>().is_err());
    assert_eq!(c.stop(&s), Err(error()));
    s.run(c.disable(&s, SOURCE)).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn cancelled_or_failed_programming_never_publishes_a_handle() {
    for enable in [true, false] {
        for i in 0..if enable { 7 } else { 3 } {
            for fault in [Injection::Stall, Injection::Denied] {
                let s = Sim::new(world(), DMA_BASE);
                let m = s.mmio();
                let mut c = Controller::new(windows(&m), config());
                c.start(&s).unwrap();
                if !enable {
                    s.run(c.enable(&s, SOURCE, Trigger::High)).unwrap();
                }
                s.with_device(|d, _| d.inject_after(i, fault));
                let r = if enable {
                    s.run_within(us(0), c.enable(&s, SOURCE, Trigger::Rising))
                } else {
                    s.run_within(us(0), c.disable(&s, SOURCE))
                };
                if fault == Injection::Stall {
                    assert_eq!(r, None);
                    assert!(c.pic::<1>().is_err());
                    s.with_device(|d, _| d.release());
                    s.run(c.recover(&s)).unwrap();
                } else {
                    assert_eq!(r, Some(Err(Error::Device(Fault::Denied))));
                }
                assert!(c.irq_handle(SOURCE).is_err());
                assert!(c.pic::<1>().is_err());
                assert_eq!(c.stop(&s), Err(error()));
                s.run(c.disable(&s, SOURCE)).unwrap();
                assert_eq!(
                    s.with_device(|d, _| d.bus.target::<Qpnp<Ram>>(PON).unwrap().enabled()),
                    0
                );
                c.stop(&s).unwrap();
            }
        }
    }
}

#[test]
fn ignored_mask_trigger_or_enable_is_visible() {
    let expected = Err(Error::Device(Fault::IrqConfig));
    for i in [0, 3, 5] {
        let s = Sim::new(world(), DMA_BASE);
        let m = s.mmio();
        let mut c = Controller::new(windows(&m), config());
        c.start(&s).unwrap();
        s.run(c.enable(&s, SOURCE, Trigger::High)).unwrap();
        s.with_device(|d, _| d.inject_after(i, Injection::Ignore));
        assert_eq!(s.run(c.enable(&s, SOURCE, Trigger::Both)), expected);
        assert!(c.irq_handle(SOURCE).is_err());
        s.run(c.disable(&s, SOURCE)).unwrap();
    }
    let s = Sim::new(world(), DMA_BASE);
    let m = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: RW + wire::offset(7, 0, false) + regs::ACC_ENABLE.offset,
        },
    );
    let mut c = Controller::new(windows(&m), config());
    c.start(&s).unwrap();
    assert_eq!(s.run(c.enable(&s, SOURCE, Trigger::Both)), expected);
    assert!(c.irq_handle(SOURCE).is_err());
    s.run(c.disable(&s, SOURCE)).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn status_read_failure_does_not_consume_other_pages() {
    let other = Source {
        page: Peripheral::new(6, 0xe0).unwrap(),
        bit: 5,
    };
    let mut model = world();
    model.assign(9, other.page, 0, true);
    model.bus.attach(other.page, Qpnp::new(Ram::default()));
    let s = Sim::new(model, DMA_BASE);
    let stuck = probe::fault::Stuck {
        offset: RW + wire::offset(9, 0, false) + regs::IRQ_STATUS.offset,
        mask: u32::MAX.into(),
        value: u32::MAX.into(),
    };
    let m = Faulty::new(s.mmio(), stuck);
    let mut c = Controller::new(
        windows(&m),
        Config {
            channels: 10,
            ..config()
        },
    );
    c.start(&s).unwrap();
    for src in [SOURCE, other] {
        s.run(c.enable(&s, src, Trigger::Rising)).unwrap();
        signal(&s, src.page, 1 << src.bit);
    }
    let pic = c.pic::<2>().unwrap();
    s.clear_trace();
    assert!(matches!(pic.take_irq(), Err(Error::Gone)));
    let trace = s.records();
    for id in [7, 9] {
        assert_eq!(
            query::writes(
                &trace,
                RW + wire::offset(id, 0, false) + regs::IRQ_CLEAR.offset
            )
            .count(),
            0
        );
    }
    assert!(s.irq_asserted());
}

#[test]
fn summary_all_ones_is_a_valid_full_group() {
    let mut model = ArbModel::new(qcom_spmi_model::ModelConfig::default());
    for id in 0..32 {
        let page = Peripheral::new(2, id).unwrap();
        model.assign(u16::from(id), page, 0, true);
        model.bus.attach(page, Qpnp::new(Ram::default()));
    }
    let s = Sim::new(model, DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::new(
        windows(&m),
        Config {
            channels: 32,
            ..config()
        },
    );
    c.start(&s).unwrap();
    for id in 0..32 {
        let page = Peripheral::new(2, id).unwrap();
        s.run(c.enable(&s, Source { page, bit: 1 }, Trigger::Rising))
            .unwrap();
        signal(&s, page, 2);
    }
    let pic = c.pic::<32>().unwrap();
    s.clear_trace();
    let batch = pic.take_irq().unwrap();
    assert_eq!(
        query::reads(&s.records(), INTR).next().map(|(_, v)| v),
        Some(u32::MAX.into())
    );
    let mut next = 0;
    for event in batch {
        assert_eq!(event.source().page.page(), next);
        s.run(c.on_irq(&s, event)).unwrap();
        next += 1;
    }
    assert_eq!(next, 32);
    assert!(!s.irq_asserted());
}
