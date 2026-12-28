//! Programmable counters.
use arm_smmu_pmu::{
    Controller, Error, Fault, Invalid, Layout, State, Unsupported, event, regs::MAP,
};
use arm_smmu_pmu_model::Model;
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimMmio};

fn world(counters: u32, groups: u32, bits: u32) -> Sim<Model> {
    Sim::new(Model::new(counters, groups, bits), DMA_BASE)
}
fn started(s: &Sim<Model>) -> Controller<SimMmio<Model>> {
    let mut c = Controller::new(s.mmio(), 0x2000, false).unwrap();
    c.start(s).unwrap();
    c
}
fn count(s: &Sim<Model>, group: usize, event: u16, stream: u32, n: u64) {
    s.with_device(|m, _| m.count(group, event, stream, n));
}
#[test]
fn layouts() {
    let l = Layout::parse(0x0300_1f0f).unwrap();
    assert_eq!((l.counters, l.groups, l.per_group()), (16, 4, 4));
    assert!(l.narrow());
    assert_eq!((l.present(), l.mask()), (0xffff, 0xffff_ffff));
    let l = Layout::parse(0x0000_3f1f).unwrap();
    assert!(!l.narrow());
    assert_eq!((l.present(), l.mask()), (u32::MAX, u64::MAX));
    // Too many counters, more groups than counters, short counters.
    for raw in [0x0000_1f20, 0x0400_1f03, 0x0000_1e03] {
        assert_eq!(
            Layout::parse(raw),
            Err(Error::Unsupported(Unsupported::Layout(raw)))
        );
    }
}
#[test]
fn start_takes_over() {
    let s = world(16, 4, 32);
    assert_eq!(
        Controller::new(s.mmio(), 0x1fff, false).err(),
        Some(Invalid::Window.into())
    );
    let mut c = Controller::new(s.mmio(), 0x2000, false).unwrap();
    assert_eq!(s.trace().len(), 0);
    assert_eq!(c.open(0, 0, None), Err(Invalid::State.into()));
    c.start(&s).unwrap();
    assert_eq!(c.start(&s), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        assert_eq!((m.enabled, m.interrupts), (0xffff_0000, 0xffff_0000));
        assert_eq!((m.overflow, m.on), (0, true));
        assert_eq!(m.groups[3].0, 0);
    });
    assert!(c.supports(event::WRITE_ACCESS));
    assert!(!c.supports(2) && !c.supports(32));
    assert_eq!(c.open(2, 0, None), Err(Unsupported::Event(2).into()));
    assert_eq!(c.open(0x88, 0, None), Err(Unsupported::Event(0x88).into()));
    assert_eq!(c.open(0, 4, None), Err(Invalid::Group(4).into()));
}
#[test]
fn groups_and_filters() {
    let s = world(8, 4, 32);
    let mut c = started(&s);
    let a = c.open(event::ACCESS, 1, Some(0x800)).unwrap();
    assert_eq!(a.index(), 2);
    // The group has one filter.
    assert_eq!(c.open(event::ACCESS, 1, None), Err(Invalid::Filter.into()));
    let b = c.open(event::READ_ACCESS, 1, Some(0x800)).unwrap();
    assert_eq!(
        c.open(event::CYCLES, 1, Some(0x800)),
        Err(Invalid::Full.into())
    );
    let other = c.open(event::ACCESS, 2, None).unwrap();
    count(&s, 1, event::ACCESS, 0x800, 5);
    count(&s, 1, event::ACCESS, 0x801, 7);
    count(&s, 1, event::READ_ACCESS, 0x800, 3);
    count(&s, 2, event::ACCESS, 0x801, 11);
    assert_eq!(c.read(a), Ok(5));
    assert_eq!(c.read(other), Ok(11));
    // Closing one leaves its neighbour counting.
    assert_eq!(c.close(a), Ok(5));
    count(&s, 1, event::READ_ACCESS, 0x800, 4);
    assert_eq!(c.close(b), Ok(7));
    assert_eq!(s.with_device(|m, _| m.groups[1].0), 0);
    assert_eq!(c.read(a), Err(Invalid::Id.into()));
    // The counter is free, and the old handle stays dead.
    let again = c.open(event::ACCESS, 1, None).unwrap();
    assert_eq!(again.index(), a.index());
    assert_eq!(c.close(a), Err(Invalid::Id.into()));
    count(&s, 1, event::ACCESS, 0x801, 1);
    assert_eq!(c.read(again), Ok(1));
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Off);
    assert_eq!(c.read(again), Err(Invalid::Id.into()));
    s.with_device(|m, _| assert_eq!((m.on, m.enabled), (false, 0xffff_ff00)));
}
#[test]
fn wraps_with_polling() {
    for bits in [32, 48, 64] {
        let s = world(4, 1, bits);
        let mut c = started(&s);
        let id = c.open(event::CYCLES, 0, None).unwrap();
        // Up to just before the next reading would be ambiguous.
        let step = u64::MAX >> (64 - bits);
        let mut total = 0u64;
        for _ in 0..3 {
            count(&s, 0, event::CYCLES, 0, step);
            c.poll().unwrap();
            total = total.wrapping_add(step);
            assert_eq!(c.read(id), Ok(total), "{bits} bits");
        }
        assert!(!s.with_device(|m, _| sim::Device::irq_asserted(m)));
    }
}
#[test]
fn overflow_interrupt() {
    let s = world(32, 2, 32);
    let mut c = Controller::new(s.mmio(), 0x2000, true).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.service(), Ok(false));
    let ids: Vec<_> = (0..32)
        .map(|i| c.open(event::CYCLES, i / 16, None).unwrap())
        .collect();
    for group in 0..2 {
        count(&s, group, event::CYCLES, 0, 1 << 31);
    }
    assert!(s.with_device(|m, _| sim::Device::irq_asserted(m)));
    // Every bit is set, which looks like a lost device but is none.
    assert_eq!(c.service(), Ok(true));
    assert!(!s.with_device(|m, _| sim::Device::irq_asserted(m)));
    s.with_device(|m, _| assert_eq!(m.counters[31].value, 1 << 31));
    count(&s, 1, event::CYCLES, 0, 9);
    assert_eq!(c.read(ids[0]), Ok(1 << 31));
    assert_eq!(c.read(ids[31]), Ok((1 << 31) + 9));
}
#[test]
fn counter_at_all_ones() {
    let s = world(4, 1, 32);
    let mut c = started(&s);
    let id = c.open(event::CYCLES, 0, None).unwrap();
    count(&s, 0, event::CYCLES, 0, (1 << 31) - 1);
    assert_eq!(c.read(id), Ok((1 << 31) - 1));
    s.with_device(|m, _| m.config = 0x1f07);
    assert_eq!(c.read(id), Err(Fault::Changed(0x1f07).into()));
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.read(id), Err(Error::Gone));
    assert_eq!(c.close(id), Err(Error::Gone));
}
#[test]
fn power_loss() {
    let s = world(8, 2, 32);
    let mut c = started(&s);
    let id = c.open(event::ACCESS, 1, Some(7)).unwrap();
    let gone = c.open(event::CYCLES, 1, Some(7)).unwrap();
    count(&s, 1, event::ACCESS, 7, 100);
    c.pause(&s).unwrap();
    assert_eq!(c.poll(), Err(Invalid::State.into()));
    s.with_device(|m, _| m.power_loss());
    assert_eq!(c.read(id), Ok(100));
    assert_eq!(c.close(gone), Ok(0));
    c.resume(&s).unwrap();
    count(&s, 1, event::ACCESS, 7, 1);
    count(&s, 1, event::ACCESS, 8, 1);
    assert_eq!(c.read(id), Ok(101));
    // Without warning the counts since the last reading are lost.
    count(&s, 1, event::ACCESS, 7, 50);
    s.with_device(|m, _| m.power_loss());
    c.lost(&s);
    c.resume(&s).unwrap();
    count(&s, 1, event::ACCESS, 7, 2);
    assert_eq!(c.close(id), Ok(103));
}
fn cycle(plan: &Removal) -> (Sim<Model>, Result<u64, Error>) {
    let s = world(8, 2, 64);
    let mut c = Controller::new(Faulty::new(s.mmio(), plan), 0x2000, true).unwrap();
    let r = (|| {
        c.start(&s)?;
        let id = c.open(event::CYCLES, 1, Some(1))?;
        count(&s, 1, event::CYCLES, 1, u64::MAX);
        c.service()?;
        c.pause(&s)?;
        c.resume(&s)?;
        count(&s, 1, event::CYCLES, 1, 2);
        let n = c.close(id)?;
        c.stop(&s)?;
        Ok(n)
    })();
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = cycle(&plan);
    assert_eq!(r, Ok(1));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(cycle(&Removal::after(k)).1, Err(Error::Gone), "k={k}");
    }
}
proptest! {
    /// Totals match a plain sum whatever is open.
    #[test]
    fn totals(steps in proptest::collection::vec((0..4usize, 0..3usize, 0..1u64 << 32), 1..40)) {
        const EVENTS: [u16; 3] = [event::CYCLES, event::ACCESS, event::TLB_READ];
        let s = world(16, 4, 32);
        let mut c = started(&s);
        let mut ids = Vec::new();
        for group in 0..4 {
            for e in EVENTS {
                ids.push((c.open(e, group, None).unwrap(), 0u64));
            }
        }
        for (group, e, n) in steps {
            count(&s, group, EVENTS[e], 0, n);
            let (id, total) = &mut ids[group * 3 + e];
            *total += n;
            prop_assert_eq!(c.read(*id), Ok(*total));
        }
        for (id, total) in ids {
            prop_assert_eq!(c.close(id), Ok(total));
        }
    }
}
