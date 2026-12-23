//! One client over every GPU driver in the tree.
//!
//! The routines below know addresses, work, points and faults, and nothing
//! about the GPU. [`Gpu`] is what they need, no more. It is a test's trait
//! and not an interface: a third driver that fits it unchanged would be the
//! argument for publishing one (`docs/gpu-design.md`, section 2).
//!
//! Each driver runs over its own model with the embedder its own tests use.
#![allow(clippy::many_single_char_names, reason = "a and b are clients")]

mod adreno;
mod mali;

use gpu::{Cause, Fault, Point};
use hw::DmaBuffer;

const PAGE: usize = 4096;
/// Where clients map things: the same addresses in every space.
const OUT: u64 = 0x2000_0000;
const MORE: u64 = 0x2010_0000;
/// Never mapped.
const NOWHERE: u64 = 0x2020_0000;

/// What a client asks the GPU to do.
#[derive(Debug, Clone, Copy)]
enum Work {
    /// Write a word from a shader, through the GPU's caches.
    Write { va: u64, value: u32 },
    /// Copy a word, from the command stream.
    Copy { from: u64, to: u64 },
    /// Never end.
    Hang,
}

/// A GPU that is up, and the embedder around it.
trait Gpu {
    /// An address space and a queue that runs in it.
    type Client;
    type Memory: DmaBuffer;

    fn up() -> Self;
    fn client(&mut self) -> Self::Client;
    /// A page of zeros at `va`.
    fn map(&mut self, c: &mut Self::Client, va: u64) -> Self::Memory;
    /// The page at `va` goes. On return the GPU cannot reach it.
    fn unmap(&mut self, c: &mut Self::Client, va: u64);
    fn submit(&mut self, c: &mut Self::Client, work: Work) -> Point;
    /// Let this much time pass and serve nothing.
    fn doze(&mut self, micros: u64);
    /// Serve the GPU until no work is left, whatever recovery that takes.
    fn run(&mut self);
    /// What ended since the last call, in order for each client.
    fn ended(&mut self) -> Vec<(Point, Option<Fault>)>;
    /// Power off and on again.
    fn rest(&mut self);
    /// The client goes. On return the GPU cannot reach any of its memory.
    fn retire(&mut self, c: Self::Client);
    /// Neither the driver nor the embedder did what the model objects to.
    fn clean(&mut self);
}

fn word(m: &impl DmaBuffer, n: usize) -> u32 {
    m.sync_for_cpu(n * 4, 4);
    m.read_u32_le(n * 4)
}
fn put(m: &mut impl DmaBuffer, n: usize, value: u32) {
    m.write_u32_le(n * 4, value);
    m.sync_for_device(n * 4, 4);
}
/// Everything ended well: these, each once and in this order.
fn all_well(g: &mut impl Gpu, want: &[Point]) {
    g.run();
    let want: Vec<_> = want.iter().map(|&p| (p, None)).collect();
    assert_eq!(g.ended(), want);
}

/// Two clients use the same addresses for their own memory, and each sees
/// its own work in order.
fn spaces_are_separate<G: Gpu>() {
    let mut g = G::up();
    let (mut a, mut b) = (g.client(), g.client());
    let (at_a, at_b) = (g.map(&mut a, OUT), g.map(&mut b, OUT));
    let (mut of_a, mut of_b) = (Vec::new(), Vec::new());
    for n in 1..=6 {
        let write = |value| Work::Write { va: OUT, value };
        let copy = Work::Copy {
            from: OUT,
            to: OUT + u64::from(n) * 4,
        };
        of_a.push(g.submit(&mut a, write(n)));
        of_b.push(g.submit(&mut b, write(100 + n)));
        of_a.push(g.submit(&mut a, copy));
        of_b.push(g.submit(&mut b, copy));
    }
    g.run();
    let ended = g.ended();
    assert_eq!(ended.len(), 24);
    for of in [&of_a, &of_b] {
        let mine: Vec<_> = ended.iter().filter(|e| of.contains(&e.0)).collect();
        assert!(mine.iter().map(|e| &e.0).eq(of), "{mine:?}");
        assert!(mine.iter().all(|e| e.1.is_none()));
    }
    for n in 1..=6 {
        assert_eq!(word(&at_a, n), n as u32);
        assert_eq!(word(&at_b, n), 100 + n as u32);
    }
    g.retire(a);
    g.retire(b);
    g.clean();
}

/// A page that was unmapped is the CPU's: the GPU neither writes it late
/// nor finds it through an old translation when the address is used again.
fn memory_comes_back<G: Gpu>() {
    let mut g = G::up();
    let mut a = g.client();
    let mut old = Vec::new();
    for n in 1..=5 {
        let m = g.map(&mut a, MORE);
        let p = g.submit(&mut a, Work::Write { va: MORE, value: n });
        all_well(&mut g, &[p]);
        assert_eq!(word(&m, 0), n);
        g.unmap(&mut a, MORE);
        old.push(m);
        for m in &mut old {
            put(m, 0, 0xcafe);
        }
    }
    let m = g.map(&mut a, OUT);
    let p = g.submit(&mut a, Work::Write { va: OUT, value: 7 });
    all_well(&mut g, &[p]);
    assert_eq!(word(&m, 0), 7);
    assert!(old.iter().all(|m| word(m, 0) == 0xcafe));
    g.retire(a);
    g.clean();
}

/// The CPU and the GPU take turns with a page.
fn the_gpu_reads_what_the_cpu_wrote<G: Gpu>() {
    let mut g = G::up();
    let mut a = g.client();
    let mut m = g.map(&mut a, OUT);
    for n in 1..=5 {
        put(&mut m, 0, n);
        let to = OUT + 128;
        let p = g.submit(&mut a, Work::Copy { from: OUT, to });
        all_well(&mut g, &[p]);
        assert_eq!(word(&m, 32), n);
    }
    g.retire(a);
    g.clean();
}

/// One client's work goes wrong between two others'. It is told why. The
/// bystander loses nothing, the culprit's other work ends one way or the
/// other, and its place can be taken.
fn a_bystander_survives<G: Gpu>(evil: Work, expected: impl Fn(Cause) -> bool, doze: u64) {
    let mut g = G::up();
    let (mut a, mut b) = (g.client(), g.client());
    let (at_a, at_b) = (g.map(&mut a, OUT), g.map(&mut b, OUT));
    let write = |n: u32| Work::Write {
        va: OUT + u64::from(n) * 4,
        value: n + 1,
    };
    let mut good = vec![g.submit(&mut b, write(0))];
    let first = g.submit(&mut a, write(0));
    let bad = g.submit(&mut a, evil);
    good.push(g.submit(&mut b, write(1)));
    let last = g.submit(&mut a, write(1));
    good.push(g.submit(&mut b, write(2)));
    g.doze(doze);
    g.run();

    let ended = g.ended();
    let fault = |p| {
        let mut of = ended.iter().filter(|e| e.0 == p);
        let fault = of.next().expect("every point ends").1;
        assert_eq!(of.count(), 0, "{p:?} ended twice");
        fault
    };
    for (n, &p) in good.iter().enumerate() {
        assert_eq!(fault(p), None, "the bystander noticed");
        assert_eq!(word(&at_b, n), n as u32 + 1);
    }
    assert_eq!((fault(first), word(&at_a, 0)), (None, 1));
    let cause = fault(bad).expect("it cannot have worked").cause;
    assert!(expected(cause), "{cause:?}");
    if fault(last).is_none() {
        assert_eq!(word(&at_a, 1), 2);
    }
    assert_eq!(ended.len(), good.len() + 3);

    // Somebody else, in its place.
    g.retire(a);
    let mut c = g.client();
    let at_c = g.map(&mut c, OUT);
    let points = [g.submit(&mut c, write(0))];
    all_well(&mut g, &points);
    let points = [g.submit(&mut b, write(3))];
    all_well(&mut g, &points);
    assert_eq!((word(&at_c, 0), word(&at_b, 3)), (1, 4));
    g.retire(b);
    g.retire(c);
    g.clean();
}

/// How long to look away after submitting, so that trouble meets the driver
/// in different states.
const DOZES: [u64; 6] = [0, 3, 10, 40, 200, 1000];

fn a_stray_write<G: Gpu>() {
    let evil = Work::Write {
        va: NOWHERE,
        value: 1,
    };
    let at =
        |c| matches!(c, Cause::Translation { va, .. } if va / PAGE as u64 == NOWHERE / PAGE as u64);
    for doze in DOZES {
        a_bystander_survives::<G>(evil, at, doze);
    }
}
fn a_hang<G: Gpu>() {
    for doze in DOZES {
        a_bystander_survives::<G>(Work::Hang, |c| c == Cause::Hang, doze);
    }
}

/// Clients, their memory and their numbering outlast the power.
fn a_rest<G: Gpu>() {
    let mut g = G::up();
    let mut a = g.client();
    let m = g.map(&mut a, OUT);
    let mut last = 0;
    for n in 1..=4 {
        let p = g.submit(&mut a, Work::Write { va: OUT, value: n });
        all_well(&mut g, &[p]);
        assert!(p.seqno > last);
        last = p.seqno;
        g.rest();
        assert_eq!(word(&m, 0), n);
    }
    g.retire(a);
    g.clean();
}

macro_rules! clients_of {
    ($($driver:ident: $gpu:ty;)*) => {$(
        mod $driver {
            use super::*;
            clients_of!(@ $gpu:
                spaces_are_separate
                memory_comes_back
                the_gpu_reads_what_the_cpu_wrote
                a_stray_write
                a_hang
                a_rest
            );
        }
    )*};
    (@ $gpu:ty: $($routine:ident)*) => {$(
        #[test]
        fn $routine() {
            super::$routine::<$gpu>();
        }
    )*};
}
clients_of! {
    on_adreno: adreno::Phone;
    on_mali: mali::Phone;
}
