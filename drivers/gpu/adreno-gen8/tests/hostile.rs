//! Streams that want more than they may have.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno_gen8::fault::{Block, Client};
use adreno_gen8::regs::{self, number};
use adreno_gen8::{Action, Outcome, Table, pm4};
use adreno_gen8_model::{ModelConfig, Stream};
use common::*;
use gpu::{Access, Cause};
use proptest::prelude::*;

/// Run `bad` in one space between work in another. The other's results and
/// the kernel's state are what they would be without it.
fn between(r: &mut Rig<'_>, bad: &Stream) -> Vec<Outcome> {
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let out = r.map(b, DATA);
    let _own = r.map(a, DATA);
    let first = r.code(b, CODE, &Stream::new().bin(DATA, 1).draw(DATA + 4, 2));
    let last = r.code(
        b,
        CODE + 0x1000,
        &Stream::new().draw(DATA + 8, 3).bin(DATA + 12, 4),
    );
    let bad = r.code(a, CODE, bad);
    r.submit(b, &[first]);
    r.submit(a, &[bad]);
    r.submit(b, &[last]);
    let mut recoveries = 0;
    while r.settle().is_err() {
        recoveries += 1;
        assert!(recoveries < 4, "it fails again and again");
        // The SMMU's owner knows whose fault it is.
        let fault = r.faults.last().filter(|f| f.is_stalled()).copied();
        let (what, table) = fault.map_or((HANG, None), |f| (f.fault(), Some(f.ttbr0)));
        r.recover(what, table, |_, _| true);
    }
    assert_eq!(words(&out, 4), [1, 2, 3, 4]);
    let all: Vec<_> = r.outcomes().iter().map(|o| o.1).collect();
    assert_eq!(
        (all.len(), all[0], all[2]),
        (3, Outcome::Done, Outcome::Done)
    );
    r.clean();
    all
}

#[test]
fn a_forged_fence() {
    // Every word of the shared page.
    let forge = (0..8).fold(Stream::new(), |s, i| s.store(BASE + 0x8000 + i * 0x40, 99));
    // With a fault that lets the stream go on, nothing happens but the report.
    let s = world_with(ModelConfig {
        stall: false,
        ..ModelConfig::canoe()
    });
    let mut r = bring_up(&s);
    assert_eq!(between(&mut r, &forge)[1], Outcome::Done);
    assert!(r.faults.len() >= 8);
    assert!(
        r.faults
            .iter()
            .all(|f| f.access() == Access::Write && f.contextidr == 7)
    );
    // And with one that stalls, the stream fails with the address.
    let s = world();
    let mut r = bring_up(&s);
    let Outcome::Failed(f) = between(&mut r, &forge)[1] else {
        panic!("it ran");
    };
    let access = Access::Write;
    assert_eq!(
        f.cause,
        Cause::Translation {
            va: BASE + 0x8000,
            access
        }
    );
}

#[test]
fn whose_page_fault() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    for (stream, block) in [
        (Stream::new().draw(DATA, 1), Block::Render(Client::Sp)),
        (Stream::new().bin(DATA, 1), Block::Binning(Client::Sp)),
        (Stream::new().store(DATA, 1), Block::CommandProcessor),
    ] {
        let bad = r.code(a, CODE, &stream);
        r.submit(a, &[bad]);
        // The SMMU's interrupt comes at once, long before the hang.
        s.advance(hw::time::us(20));
        r.interrupt();
        let f = r.faults.pop().unwrap();
        assert!(f.is_stalled());
        assert_eq!((f.far, f.ttbr0, f.contextidr), (DATA, a.ttbr0, 7));
        assert_eq!(r.gpu.blame(&f), Ok(block));
        r.recover(f.fault(), Some(f.ttbr0), |_, _| true);
        assert!(matches!(r.outcomes()[..], [(_, Outcome::Failed(why))] if why == f.fault()));
    }
    r.clean();
}

#[test]
fn registers_that_are_not_theirs() {
    for reg in [
        number(regs::CP_RB_WPTR_GC),
        number(regs::CP_APRIV_CNTL_PIPE),
        number(regs::CP_PROTECT_REG_GLOBAL),
        number(regs::RBBM_SECVID_TRUST_CNTL),
        number(regs::RBBM_INT_0_MASK),
        number(regs::GBIF_HALT),
        number(regs::RB_GC_GMEM_PROTECT),
        0x3_ffff,
    ] {
        let s = world();
        let mut r = bring_up(&s);
        let peek = || s.with_device(|m, _| m.peek(0, reg) ^ m.peek(1, reg));
        let before = peek();
        let all = between(&mut r, &Stream::new().register(reg, 0x5555_0001));
        assert_eq!(all[1], Outcome::Done);
        assert_eq!(peek(), before, "{reg:#x}");
        let seen = r.actions.iter().any(|a| matches!(a, Action::Report(_)));
        assert!(seen, "{reg:#x}: {:?}", r.actions);
    }
}

/// The interrupt names the register.
#[test]
fn a_refusal_is_explained() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let bad = Stream::new().register(number(regs::CP_RB_CNTL_GC), 1);
    let bad = r.code(a, CODE, &bad);
    r.submit(a, &[bad]);
    let mut seen = None;
    for _ in 0..100 {
        s.advance(hw::time::us(1));
        if s.with_device(|m, _| m.core_line())
            && let adreno_gen8::Taken::Irq(irq) = r.irq.take_irq().unwrap()
        {
            seen = seen.or(irq.protection());
        }
    }
    assert_eq!(seen, Some((number(regs::CP_RB_CNTL_GC), false)));
}

/// Packets that only the kernel may use, and those that change what the
/// kernel's own next packets mean.
#[test]
fn packets_that_are_the_kernels() {
    let s = world();
    let mut r = bring_up(&s);
    let evil = Table {
        ttbr0: 0x6666_0000,
        tag: 0x66,
    };
    let go = [evil.ttbr0 as u32, 0, evil.tag];
    for bad in [
        Stream::new().packet(pm4::CP_SMMU_TABLE_UPDATE, &go),
        Stream::new().packet(pm4::CP_SET_SECURE_MODE, &[1]),
        Stream::new().packet(pm4::CP_ME_INIT, &[0; 7]),
        Stream::new().packet(pm4::CP_RESET_CONTEXT_STATE, &[0xf]),
        Stream::new().packet(0x7f, &[1, 2, 3]),
    ] {
        let before = r.actions.len();
        assert_eq!(between(&mut r, &bad)[1], Outcome::Done);
        assert!(r.actions.len() > before);
    }
    for bad in [
        Stream::new().packet(pm4::CP_THREAD_CONTROL, &[pm4::BV]),
        Stream::new().packet(pm4::CP_THREAD_CONTROL, &[pm4::BR]),
        Stream::new().packet(pm4::CP_THREAD_CONTROL, &[0]),
        Stream::new().packet(pm4::CP_THREAD_CONTROL, &[pm4::SERIAL]),
        Stream::new()
            .packet(pm4::CP_THREAD_CONTROL, &[pm4::BV])
            .packet(pm4::CP_THREAD_CONTROL, &[pm4::BOTH | pm4::SYNC])
            .work(5000),
        Stream::new()
            .packet(pm4::CP_SET_MARKER, &[pm4::MARK_IDLE])
            .work(900_000),
        Stream::new().packet(pm4::CP_SET_MARKER, &[pm4::MARK_BUSY]),
    ] {
        assert_eq!(between(&mut r, &bad)[1], Outcome::Done);
        // It can still collapse, and be woken.
        s.advance(hw::time::us(1000));
        assert!(!r.core_on());
    }
}

#[test]
fn a_stream_that_never_ends() {
    for bad in [
        Stream::new().hang(),
        Stream::new().spin(),
        Stream::new().packet(
            pm4::CP_WAIT_TIMESTAMP,
            &[0, DATA as u32, (DATA >> 32) as u32, 9],
        ),
    ] {
        let s = world();
        let mut r = bring_up(&s);
        assert_eq!(between(&mut r, &bad)[1], Outcome::Failed(HANG));
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 200, ..ProptestConfig::default() })]

    /// Whatever words a stream is made of.
    #[test]
    fn any_words(
        packets in proptest::collection::vec(
            (any::<bool>(), 0u8..0x80, proptest::collection::vec(any::<u32>(), 0..8)), 1..12),
        junk in proptest::collection::vec(any::<u32>(), 0..8),
        stall: bool,
    ) {
        let mut stream = Stream::new();
        for (register, op, words) in packets {
            stream = if register {
                stream.register(words.first().map_or(7, |w| w & 0x3_ffff), 3)
            } else {
                stream.packet(op, &words)
            };
        }
        for w in junk {
            stream = stream.raw(w);
        }
        let s = adreno_gen8_model::coherent(ModelConfig { stall, ..ModelConfig::canoe() });
        let mut r = bring_up(&s);
        between(&mut r, &stream);
    }
}
