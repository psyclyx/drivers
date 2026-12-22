//! The hazards of the study notes, section 9, that this driver can get
//! wrong. Each test has been seen to fail with its remedy taken out; the
//! README has the list.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno::regs::{self, SwResetCmd};
use adreno::{Action, Outcome, StallsTerminated, Wait};
use adreno_model::{Injection, ModelConfig, Resume, Stream, Violation, microcode};
use common::*;
use hw::Mmio;
use hw::time::us;

/// 4 and 5: the platform could not cut the power, so only a soft reset
/// separates two lives. It leaves the bus halted and the shader core off.
#[test]
fn a_halt_that_outlives_the_reset() {
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    s.run(r.gpu.stop(&s, &mut r.q)).unwrap();
    let retain = s.run(r.gpu.halt(&s, StallsTerminated)).unwrap();
    s.run(r.gpu.power_off(&s, retain)).unwrap();
    let m = s.mmio();
    m.write(regs::RBBM_SW_RESET_CMD, SwResetCmd(1));
    s.advance(us(200));
    m.write(regs::RBBM_SW_RESET_CMD, SwResetCmd(0));
    s.advance(us(200));
    r.gpu.power_lost(&s, &mut r.q);
    r.start().unwrap();
    r.submit(r.kernel.table(), &[]);
    r.settle().unwrap();
    r.clean();
}

/// 6: with stalling on, a fault holds the bus. Terminated first, the way
/// down is clean.
#[test]
fn a_held_transaction_is_terminated_before_the_halt() {
    let s = world();
    let mut r = bring_up(&s);
    s.with_device(|m, _| m.mmu.stall = true);
    let mut a = space(&s, &r.q, 0x10, 7);
    let b = space(&s, &r.q, 0x11, 8);
    let bad = r.code(&mut a, CODE, &Stream::new().shade(DATA, 4, 1));
    let guilty = r.submit(a.table(), &[bad]);
    let next = r.submit(b.table(), &[]);
    r.settle().unwrap_err();
    let fault = *r.faults.last().unwrap();
    assert!(fault.is_stalled());
    r.recover(fault.fault(), Some(fault.ttbr0), |_, _| true);
    r.settle().unwrap();
    assert_eq!(
        r.outcomes(),
        [
            (guilty, Outcome::Failed(fault.fault())),
            (next, Outcome::Done)
        ]
    );
    r.clean();
}

/// 6 again: the promise is the caller's, and a false one is what the type
/// is there to prevent.
#[test]
fn a_false_promise_about_stalls_shows() {
    let s = world();
    let mut r = bring_up(&s);
    s.with_device(|m, _| m.mmu.stall = true);
    let mut a = space(&s, &r.q, 0x10, 7);
    let bad = r.code(&mut a, CODE, &Stream::new().shade(DATA, 4, 1));
    r.submit(a.table(), &[bad]);
    r.settle().unwrap_err();
    r.gpu.abort(&s, &mut r.q).unwrap();
    let _ = s.run(r.gpu.halt(&s, StallsTerminated)).unwrap();
    let seen = s.with_device(|m, _| m.take_violations());
    assert!(seen.contains(&Violation::HaltWhileStalled), "{seen:?}");
}

/// 7: an SMMU that nobody restarted.
#[test]
fn a_forgotten_smmu_stops_the_boot() {
    let s = world();
    let mut r = cold(&s);
    s.with_device(|m, cx| {
        m.power_down(cx);
        m.power_up(cx);
    });
    let e = r.start().unwrap_err();
    assert!(
        matches!(
            e,
            adreno::Error::Timeout {
                waiting_for: Wait::Boot,
                ..
            }
        ),
        "{e}"
    );
}

/// 8, 9, 10, 13, 14, 15 and 21, and the order of flush, fence and cache
/// invalidation: whatever the driver writes on its own shows as a violation
/// in a run that does a bit of everything.
#[test]
fn an_ordinary_day() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let mut b = space(&s, &r.q, 0x11, 8);
    let left = r.map(&mut a, DATA, &[]);
    // The same address in the other space.
    let right = r.map(&mut b, DATA, &[]);
    for n in 0..200u32 {
        let (t, mark) = if n % 3 == 0 {
            (&mut b, 0x0b00)
        } else {
            (&mut a, 0x0a00)
        };
        let va = CODE + u64::from(n) * 0x1000;
        // A stream flushes the colour cache itself. The next submission
        // throws away what is in there. The shader cache is the driver's.
        let job = Stream::new()
            .shade(DATA, 4, mark + n)
            .fill(DATA + 0x800, 4, mark + n)
            .flush_color(DATA + 0xc00, n)
            .copy(DATA + 0x40, DATA + 0x44);
        let job = r.code(t, va, &job);
        r.submit(t.table(), &[job, job]);
        if n % 5 == 4 {
            r.settle().unwrap();
        }
    }
    r.settle().unwrap();
    let ends = |m: &Dma| [words(m, 4)[3], words(m, 0x204)[0x203]];
    assert_eq!(ends(&left), [0x0a00 + 199; 2]);
    assert_eq!(ends(&right), [0x0b00 + 198; 2]);
    assert_eq!(r.outcomes().len(), 200);
    assert_eq!(r.faults, []);
    r.clean();
}

/// 9: an image that cannot report its read pointer never reaches the GPU.
#[test]
fn old_microcode_is_refused() {
    let words = microcode(0x18f);
    let file: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    assert!(adreno::Microcode::parse(&file).is_err());
}

/// 11: a table without the globals would fault on the next ring word. None
/// of their entries may be global in the TLB's sense either, or a missing
/// one would go unnoticed until another table's entry is evicted.
#[test]
fn every_table_has_the_globals_as_its_own() {
    let s = world();
    let r = bring_up(&s);
    let a = space(&s, &r.q, 0x10, 7);
    for off in [0, 0x7000, 0x8000, 0x9000, 0x1_0000, 0x1_2000] {
        let entry = |t: &User| t.tree().translate(BASE + off);
        let (pa, pte, _) = entry(&a).unwrap_or_else(|| panic!("{off:#x}"));
        assert_eq!(pa, entry(&r.kernel).unwrap().0);
        assert_ne!(pte.0 & iommu::arm::pte::ARM_LPAE_PTE_NG, 0, "{off:#x}");
    }
}

/// 12: memory that was unmapped and released is not written again, though
/// the GPU had its translation cached. The same for a whole space whose
/// ASID goes to another one.
#[test]
fn released_memory_is_out_of_reach() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let old = r.map(&mut a, DATA, &[]);
    let one = r.code(&mut a, CODE, &Stream::new().shade(DATA, 4, 1));
    r.submit(a.table(), &[one]);
    r.settle().unwrap();
    s.run(a.release(&s, &mut Tlb(&s), DATA, 0x1000))
        .unwrap()
        .unwrap();
    let new = r.map(&mut a, DATA, &[]);
    let two = r.code(&mut a, CODE + 0x1000, &Stream::new().shade(DATA, 4, 2));
    r.submit(a.table(), &[two]);
    r.settle().unwrap();
    assert_eq!((words(&old, 1), words(&new, 1)), (vec![1], vec![2]));

    // The GPU sits in `a` although it is idle.
    let a = r.retire(a).unwrap_err();
    r.submit(r.kernel.table(), &[]);
    r.settle().unwrap();
    r.retire(a).map_err(|_| "still held").unwrap();
    let mut heir = space(&s, &r.q, 0x10, 9);
    let its = r.map(&mut heir, DATA, &[]);
    let three = r.code(&mut heir, CODE, &Stream::new().shade(DATA, 4, 3));
    r.submit(heir.table(), &[three]);
    r.settle().unwrap();
    assert_eq!((words(&new, 1), words(&its, 1)), (vec![2], vec![3]));
    r.clean();
}

/// 16: an event that arrives during the handling of another raises the line
/// again.
#[test]
fn an_event_during_the_handler_is_not_lost() {
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    let k = r.kernel.table();
    let (p, q) = (r.submit(k, &[]), r.submit(k, &[]));
    while !s.irq_asserted() {
        s.advance(us(1));
    }
    r.inject(Injection::RaceClear);
    r.interrupt();
    for _ in 0..200 {
        s.advance(us(1));
        r.interrupt();
    }
    assert_eq!(r.outcomes(), [(p, Outcome::Done), (q, Outcome::Done)]);
    r.clean();
}

/// Finished work whose interrupt was lost has not hung. The watchdog's look
/// is a look at memory.
#[test]
fn a_lost_interrupt_is_not_a_hang() {
    let s = world();
    let mut r = bring_up(&s);
    r.settle().unwrap();
    let a = space(&s, &r.q, 0x10, 7);
    r.inject(Injection::DropInterrupts(1));
    let p = r.submit(a.table(), &[]);
    assert_eq!(r.settle(), Ok(()));
    assert_eq!(r.q.running(&s), None);
    assert_eq!(r.outcomes(), [], "no interrupt came");
    r.collect();
    assert_eq!(r.outcomes(), [(p, Outcome::Done)]);
    r.clean();
}

/// 18: the hang detector fires while a fault holds a transaction. The fault
/// comes first.
#[test]
fn a_hang_during_a_stall_waits_for_the_fault() {
    use regs::RbbmInt0;
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    s.with_device(|m, _| m.mmu.stall = true);
    let mut a = space(&s, &r.q, 0x10, 7);
    let bad = r.code(&mut a, CODE, &Stream::new().shade(DATA, 4, 1));
    r.submit(a.table(), &[bad]);
    let hang = RbbmInt0(0).with(RbbmInt0::RBBM_HANG_DETECT, 1).0;
    s.advance(us(200));
    r.inject(Injection::Raise(hang));
    let irq = r.irq.take_irq().unwrap().unwrap();
    assert_eq!(irq.action(), Action::AwaitFault);
    s.with_device(|m, _| m.mmu.resume(Resume::Terminate));
    s.advance(us(200));
    r.inject(Injection::Raise(hang));
    let irq = r.irq.take_irq().unwrap().unwrap();
    assert!(matches!(irq.action(), Action::Recover(_)));
}

/// More work than the ring has room for never overruns it, however slow the
/// GPU, and the numbers wrap on the way.
#[test]
fn a_full_ring_and_a_wrapping_number() {
    let s = world_with(ModelConfig {
        packet: core::time::Duration::from_nanos(200),
        ..ModelConfig::holi()
    });
    let mut r = bring_up(&s);
    let spaces = [space(&s, &r.q, 0x10, 7), space(&s, &r.q, 0x11, 8)];
    let mut last = None;
    for n in 0..6000 {
        let t = spaces[n % 2].table();
        let mut waits = 0;
        let p = loop {
            waits += 1;
            assert!(waits < 10_000, "submission {n} never finds room");
            match r.q.submit(&s, &r.bell, t, &[]) {
                Ok(p) => break p,
                Err(e) => assert_eq!(e, adreno::Invalid::Full.into()),
            }
            s.advance(us(3));
            r.interrupt();
        };
        last = Some(p);
    }
    r.settle().unwrap();
    assert!(last.unwrap().seqno > u64::from(u32::MAX));
    let all = r.outcomes();
    assert_eq!(all.len(), 6000);
    assert!(all.windows(2).all(|w| w[1].0.seqno == w[0].0.seqno + 1));
    assert!(all.iter().all(|o| o.1 == Outcome::Done));
    r.clean();
}

/// Registers that change behind the handler's back: `event` happens just
/// before the first access to `offset`.
#[derive(Clone)]
struct Late<'a> {
    s: &'a World,
    offset: usize,
    event: &'a core::cell::Cell<Option<Injection>>,
}
impl Late<'_> {
    fn hit(&self, offset: usize) {
        if offset == self.offset
            && let Some(event) = self.event.take()
        {
            self.s.with_device(|m, _| m.inject(event));
        }
    }
}
impl Mmio for Late<'_> {
    fn read32(&self, offset: usize) -> u32 {
        self.hit(offset);
        self.s.mmio().read32(offset)
    }
    fn write32(&self, offset: usize, value: u32) {
        self.hit(offset);
        self.s.mmio().write32(offset, value);
    }
    fn read16(&self, _: usize) -> u16 {
        unreachable!()
    }
    fn write16(&self, _: usize, _: u16) {
        unreachable!()
    }
    fn read8(&self, _: usize) -> u8 {
        unreachable!()
    }
    fn write8(&self, _: usize, _: u8) {
        unreachable!()
    }
}

/// 16 inside `take_irq`: a cause it did not report stays latched, also a
/// second one of the kind it is explaining.
#[test]
fn a_late_cause_is_reported_next() {
    use regs::RbbmInt0;
    let hang = RbbmInt0(0).with(RbbmInt0::RBBM_HANG_DETECT, 1);
    let late = [
        (regs::RBBM_INT_CLEAR_CMD.offset, Injection::Raise(hang.0)),
        (regs::CP_INTERRUPT_STATUS.offset, Injection::RaiseCp(2)),
    ];
    for (offset, event) in late {
        let s = world();
        let mut r = bring_up(&s);
        r.interrupt();
        let event = core::cell::Cell::new(Some(event));
        let irq = windows(Late {
            s: &s,
            offset,
            event: &event,
        })
        .irq_handle();
        r.inject(Injection::RaiseCp(1));
        let first = irq.take_irq().unwrap().unwrap();
        assert!(first.causes.is_set(RbbmInt0::CP_HW_ERROR));
        assert!(!first.causes.is_set(RbbmInt0::RBBM_HANG_DETECT));
        assert!(s.irq_asserted(), "{offset:#x}");
        assert!(irq.take_irq().unwrap().is_some());
        assert!(!s.irq_asserted());
    }
}

/// Reads of what a submission wrote are not taken ahead of the look at its
/// fence.
#[test]
fn a_completion_is_fenced() {
    use hw::Fence;
    let s = world();
    let mut r = bring_up(&s);
    r.submit(r.kernel.table(), &[]);
    s.advance(us(100));
    s.clear_trace();
    assert!(r.q.poll(&s).is_some());
    let trace = s.records();
    let read = |t: &probe::Stamped| matches!(t.record, probe::Record::Dma(d) if d.op == probe::DmaOp::Read);
    let last = trace.iter().rposition(read).unwrap();
    let fence = |t: &probe::Stamped| matches!(t.record, probe::Record::Fence(Fence::DmaRead));
    assert!(trace[last..].iter().any(fence));
}
