//! The GPU with the drivers it depends on, none of them replaced: clock
//! controllers, power switches, SMMU and the secure call.
//!
//! The other tests use the GPU model's own simple translation and switch
//! its rails by hand. Here the order of the README's lists is what is
//! tested, and that the drivers fit together: page tables of one in the
//! registers of another, fault records, ASIDs, votes.
mod board;
mod phone;

use adreno::Outcome;
use adreno_model::Stream;
use board::world;
use gpu::{Access, Cause, Fault, Scope};
use iommu::Invalidate;
use phone::{Phone, User, levels, words};
use smmu_v2::Faults;

const CODE: u64 = 0x40_0000_0000;
const DATA: u64 = 0x40_1000_0000;
/// Nothing is ever mapped here.
const HOLE: u64 = 0x40_2000_0000;

/// One process with one page it fills.
struct Process {
    space: User,
    page: phone::Dma,
    jobs: u64,
}
impl Process {
    fn new(p: &Phone<'_>, asid: u16) -> Self {
        let mut space = p.space(asid, asid.into());
        let page = p.map(&mut space, DATA, &[]);
        Self {
            space,
            page,
            jobs: 0,
        }
    }
    fn submit(&mut self, p: &mut Phone<'_>, commands: &Stream) -> gpu::Point {
        self.jobs += 1;
        let job = p.code(&mut self.space, CODE + self.jobs * 0x1000, commands);
        p.submit(self.space.table(), &[job])
    }
    /// Fill four words with `value` through the shader cache.
    fn paint(&mut self, p: &mut Phone<'_>, value: u32) -> gpu::Point {
        self.submit(p, &Stream::new().shade(DATA, 4, value))
    }
    fn holds(&self, value: u32) {
        assert_eq!(words(&self.page, 4), [value; 4]);
    }
}

#[test]
fn two_processes_and_two_power_cycles() {
    let s = world();
    let mut p = Phone::new(&s);
    let (mut a, mut b) = (Process::new(&p, 9), Process::new(&p, 10));
    for round in 1..=2 {
        p.up();
        let jobs = [
            a.paint(&mut p, round),
            b.paint(&mut p, round + 10),
            a.paint(&mut p, round + 20),
        ];
        assert!(p.settle());
        assert_eq!(p.outcomes(), jobs.map(|j| (j, Outcome::Done)));
        a.holds(round + 20);
        b.holds(round + 10);
        // The SMMU has the table of whoever ran last.
        let (ttbr0, tag) = s.with_device(|board, _| board.gpu.mmu.unit.table(0));
        assert_eq!((ttbr0, tag), (a.space.table().ttbr0, 9));
        p.down();
        p.clean();
    }
}

/// The clock moves while a stream runs, through every level.
#[test]
fn every_speed_under_load() {
    let s = world();
    let mut p = Phone::new(&s);
    let mut a = Process::new(&p, 9);
    p.up();
    for (n, level) in levels().iter().rev().chain(levels()).enumerate() {
        let value = n as u32 + 1;
        let long = Stream::new().nop(300).shade(DATA, 4, value);
        let job = a.submit(&mut p, &long);
        p.speed(*level);
        assert!(p.settle());
        assert_eq!(p.outcomes(), [(job, Outcome::Done)]);
        a.holds(value);
    }
    p.down();
    p.clean();
}

/// Memory taken back through the SMMU driver is out of the GPU's reach,
/// and other memory mapped there is what the GPU sees next.
#[test]
fn unmapped_memory_is_out_of_reach() {
    let s = world();
    let mut p = Phone::new(&s);
    let mut a = Process::new(&p, 9);
    p.up();
    a.paint(&mut p, 1);
    assert!(p.settle());
    let flush = a.space.unmap(&s, DATA, 4096).unwrap().expect("was mapped");
    s.run(p.smmu.bank(0).unwrap().invalidate(&s, &flush.request))
        .unwrap();
    a.space.flushed(flush);
    let old = core::mem::replace(&mut a.page, p.map(&mut a.space, DATA, &[]));
    a.paint(&mut p, 2);
    assert!(p.settle());
    a.holds(2);
    assert_eq!(words(&old, 4), [1; 4]);
    p.down();
    p.clean();
}

/// Without stalling the GPU goes on. Both jobs end, and the fault is
/// reported for what it is. The SMMU's table registers may have moved on by
/// then, so nothing is made of them.
#[test]
fn a_fault_stops_nobody() {
    let s = world();
    let mut p = Phone::new(&s);
    let (mut a, mut b) = (Process::new(&p, 9), Process::new(&p, 10));
    p.up();
    let bad = a.submit(&mut p, &Stream::new().shade(HOLE, 4, 1));
    let good = b.paint(&mut p, 5);
    assert!(p.settle());
    assert_eq!(p.outcomes(), [(bad, Outcome::Done), (good, Outcome::Done)]);
    let fault = p.seen[0];
    assert!(!fault.is_stalled());
    assert_eq!(fault.far, HOLE);
    assert_eq!(fault.fault().scope, Scope::Work);
    let cause = Cause::Translation {
        va: HOLE,
        access: Access::Write,
    };
    assert_eq!(fault.fault().cause, cause);
    b.holds(5);
    p.down();
    p.clean();
}

/// With stalling the transaction is held, and only the SMMU's driver can
/// let the bus drain. The other process's job is run again.
#[test]
fn a_stalled_fault_and_a_recovery() {
    let s = world();
    let mut p = Phone::new(&s);
    p.faults = Faults::STALL;
    let (mut a, mut b) = (Process::new(&p, 9), Process::new(&p, 10));
    p.up();
    let bad = a.submit(&mut p, &Stream::new().shade(HOLE, 4, 1));
    let good = b.paint(&mut p, 5);
    assert!(!p.settle());
    let fault = p.seen[0];
    assert!(fault.is_stalled());
    assert_eq!((fault.far, fault.ttbr0), (HOLE, a.space.table().ttbr0));
    p.recover(fault.fault(), Some(fault.ttbr0));
    assert!(p.settle());
    assert_eq!(
        p.outcomes(),
        [(bad, Outcome::Failed(fault.fault())), (good, Outcome::Done)]
    );
    b.holds(5);
    p.down();
    p.clean();
}

#[test]
fn a_hang_and_a_recovery() {
    let s = world();
    let mut p = Phone::new(&s);
    let (mut a, mut b) = (Process::new(&p, 9), Process::new(&p, 10));
    p.up();
    let before = a.paint(&mut p, 3);
    let bad = a.submit(&mut p, &Stream::new().wait_mem(DATA + 64, 1));
    let good = b.paint(&mut p, 5);
    assert!(!p.settle());
    let hang = Fault {
        cause: Cause::Hang,
        scope: Scope::Device,
        code: 0,
    };
    p.recover(hang, None);
    assert!(p.settle());
    assert_eq!(
        p.outcomes(),
        [
            (before, Outcome::Done),
            (bad, Outcome::Failed(hang)),
            (good, Outcome::Done)
        ]
    );
    a.holds(3);
    b.holds(5);
    p.down();
    p.clean();
}

/// The microcode enables the upper half of the address space with every
/// table switch. A stream that goes there finds nothing.
#[test]
fn the_upper_half_of_the_address_space_is_empty() {
    let s = world();
    let mut p = Phone::new(&s);
    let mut a = Process::new(&p, 9);
    p.up();
    let far = 0xffff_ff80_0000_1000;
    a.submit(&mut p, &Stream::new().copy(DATA, far).write(far, &[1]));
    a.paint(&mut p, 2);
    assert!(p.settle());
    assert_eq!(p.seen[0].far, far);
    a.holds(2);
    p.down();
    p.clean();
}
