//! Hazards of this generation, each with the symptom it would have.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno_gen8::{Error, Outcome, Taken, Wait, regs};
use adreno_gen8_model::{Injection, Stream};
use common::*;
use hw::time::us;

/// BV is late and its results sit in a cache of its own. Both have to be
/// waited for before the fence that counts.
#[test]
fn the_fence_covers_both_threads() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    let slow = Stream::new().binning(50_000).bin(DATA, 1).draw(DATA + 4, 2);
    let slow = r.code(a, CODE, &slow);
    let p = r.submit(a, &[slow]);
    // Look at memory all the time, as a waiter would.
    while r.q.poll(&s).is_none() {
        s.advance(us(1));
    }
    assert_eq!(r.q.is_done(p), Some(true));
    assert_eq!(words(&out, 2), [1, 2]);
    r.clean();
}

/// The binning thread is ahead when the table changes, in both directions.
#[test]
fn a_switch_waits_for_both_threads() {
    let s = world();
    let mut r = bring_up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let (outa, outb) = (r.map(a, DATA), r.map(b, DATA));
    let slow_br = Stream::new().bin(DATA, 1).work(30_000).draw(DATA + 4, 2);
    let slow_bv = Stream::new().binning(30_000).bin(DATA + 8, 3);
    let jobs = |t| {
        [
            r.code(t, CODE, &slow_br),
            r.code(t, CODE + 0x1000, &slow_bv),
        ]
    };
    let (ja, jb) = (jobs(a), jobs(b));
    for (t, j) in [(a, ja), (b, jb), (a, ja), (b, jb)] {
        for one in j {
            r.submit(t, &[one]);
        }
    }
    r.settle().unwrap();
    assert_eq!(
        (words(&outa, 3), words(&outb, 3)),
        (vec![1, 2, 3], vec![1, 2, 3])
    );
    assert_eq!(r.faults, []);
    r.clean();
}

/// Work is submitted at every moment around the collapse of the core. Each
/// piece runs, delivered at once or not.
#[test]
fn around_the_collapse() {
    let (mut through, mut dropped) = (0, 0);
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    for t in 0..60u32 {
        let work = r.code(a, CODE, &Stream::new().draw(DATA, t));
        s.advance(us(270 + u64::from(t)));
        let sent = r.q.submit(&s, &r.bell, a, &[work]).unwrap();
        if sent.delivered {
            through += 1;
        } else {
            dropped += 1;
            r.flush().unwrap();
        }
        r.settle().unwrap();
        assert_eq!(words(&out, 1), [t]);
        assert_eq!(r.outcomes(), [(sent.point, Outcome::Done)]);
    }
    assert!(through > 5 && dropped > 5, "{through} {dropped}");
    r.clean();
}

/// The core cannot collapse while a handler reads its registers.
#[test]
fn an_interrupt_near_a_collapse() {
    let s = world();
    let mut r = bring_up(&s);
    // Idle, but not yet off.
    let a = r.space(0x10, 7);
    r.submit(a, &[]);
    r.settle().unwrap();
    assert!(r.core_on());
    r.gpu.progress().unwrap();
    assert_eq!(r.irq.take_irq(), Ok(Taken::Nothing));
    s.advance(us(1000));
    assert!(!r.core_on());
    // Nobody may touch the core now, and nobody does.
    assert_eq!(r.irq.take_irq(), Ok(Taken::Fenced));
    assert_eq!(
        r.gpu.progress(),
        Ok(adreno_gen8::fault::Progress::default())
    );
    let nothing = r.gpu.abort(&s, &mut r.q).unwrap();
    assert_eq!(nothing, None);
    r.suspend();
    r.again(|_, _| true);
    r.clean();
}

/// The firmware does not wake the core: the write is given up, and the
/// submission survives the recovery.
#[test]
fn a_core_that_stays_off() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    s.advance(us(1000));
    r.inject(Injection::CoreStuck);
    let sent = r.q.submit(&s, &r.bell, a, &[]).unwrap();
    assert!(!sent.delivered);
    let waiting_for = Wait::Doorbell;
    assert!(matches!(r.flush(), Err(Error::Timeout { waiting_for: w, .. }) if w == waiting_for));
    s.with_device(|m, _| m.repair());
    r.recover(HANG, None, |_, _| true);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(sent.point, Outcome::Done)]);
    r.clean();
}

/// The queue holds as many as it says, also after the ring has wrapped many
/// times.
#[test]
fn a_full_queue() {
    let s = world();
    let mut r = bring_up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let work = Stream::new().work(100);
    let (wa, wb) = (r.code(a, CODE, &work), r.code(b, CODE, &work));
    for _ in 0..40 {
        for n in 0..8 {
            if n % 2 == 0 {
                r.submit(a, &[wa; 4]);
            } else {
                r.submit(b, &[wb; 4]);
            }
        }
        let full = r.q.submit(&s, &r.bell, a, &[]).map(|_| ());
        assert_eq!(full, Err(adreno_gen8::Invalid::Full.into()));
        r.settle().unwrap();
        assert_eq!(r.outcomes().len(), 8);
    }
    r.clean();
}

/// Only what was read is cleared: a cause that comes in between stays.
#[test]
fn an_interrupt_is_cleared_narrowly() {
    let s = world();
    let r = bring_up(&s);
    let causes = regs::RbbmInt0(0).with(regs::RbbmInt0::HANG_DETECT, 1);
    r.inject(Injection::Raise(causes.0));
    let before = s.trace().len();
    let taken = r.irq.take_irq().unwrap();
    assert!(matches!(taken, Taken::Irq(i) if i.causes == causes));
    let clear = regs::RBBM_INT_CLEAR_CMD.offset;
    let written = sim::trace::writes(&s.trace()[before..], clear);
    assert_eq!(written, [(sim::Width::W32, u64::from(causes.0))]);
}
