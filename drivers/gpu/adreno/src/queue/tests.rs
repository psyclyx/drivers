//! The queue against a reader of the ring that knows only packets.
use super::*;
use crate::pm4::*;
use crate::{Chip, ChipId, Error, Space, Variant};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, NopHal};
use iommu::arm::tree::Extent;
use proptest::prelude::*;
extern crate std;
use std::{collections::VecDeque, vec, vec::Vec};

type Buf = HostDma<Vec<u8>>;
type Q = Queue<Buf, 5, 3>;
const N: usize = 5;
const BASE: u64 = Globals::VENDOR_BASE;
const KERNEL: Table = Table {
    ttbr0: 1 << 48 | 0x8000_0000,
    tag: 0,
};

const fn table(n: u64) -> Table {
    Table {
        ttbr0: (0x10 + n) << 48 | (0x9000_0000 + n * 0x1000),
        tag: n as u32 + 100,
    }
}
fn chip() -> &'static Chip {
    Chip::find(ChipId(0x0601_0900), Variant::Wrapper).unwrap()
}
fn buf(pa: u64, len: usize) -> Buf {
    HostDma::new(vec![0xa5; len], BusAddr(pa))
}
fn pages() -> Pages<Buf> {
    Pages {
        ring: buf(0x10_0000, RING_BYTES),
        shadow: buf(0x20_0000, PAGE),
        fence: buf(0x20_1000, PAGE),
        microcode: buf(0x30_0000, 2 * PAGE),
    }
}
fn image() -> Vec<u8> {
    let mut f = vec![0; 5000];
    f[4..8].copy_from_slice(&0x1b0u32.to_le_bytes());
    f[4999] = 7;
    f
}
fn queue() -> Q {
    let f = image();
    let code = Microcode::parse(&f).unwrap();
    let mut q = Queue::new(chip(), pages(), &code, BASE, 9).unwrap();
    q.restart(KERNEL).unwrap();
    q.live = true;
    q
}
const HANG: Fault = Fault {
    cause: Cause::Hang,
    scope: Scope::Device,
    code: 0,
};

/// Executes packets one at a time.
struct Cp {
    at: u32,
    ttbr0: u64,
    /// Every stream run, with the space it ran in.
    ran: Vec<(u64, u64)>,
    irqs: u32,
}

impl Cp {
    const fn new() -> Self {
        Self {
            at: 0,
            ttbr0: KERNEL.ttbr0,
            ran: Vec::new(),
            irqs: 0,
        }
    }
    /// `false` once the ring is empty.
    fn step(&mut self, q: &mut Q, wptr: u32) -> bool {
        if self.at == wptr {
            return false;
        }
        let word = |i: u32| {
            q.ring
                .buffer()
                .read_u32_le(((self.at + i) % RING_WORDS) as usize * 4)
        };
        let header = word(0);
        let count = if header >> 28 == 7 {
            header & 0x3fff
        } else {
            header & 0x7f
        };
        let p: Vec<u32> = (1..=count).map(word).collect();
        self.at = (self.at + 1 + count) % RING_WORDS;
        if header >> 28 == 4 {
            return true;
        }
        let va = |i: usize| u64::from(p[i + 1]) << 32 | u64::from(p[i]);
        match (header >> 16 & 0x7f) as u8 {
            CP_SMMU_TABLE_UPDATE => {
                self.ttbr0 = va(0);
            }
            CP_INDIRECT_BUFFER => self.ran.push((self.ttbr0, va(0))),
            CP_WHERE_AM_I => {
                assert_eq!(va(0), BASE + SHADOW);
                q.shadow.write_u32_le(0, self.at);
            }
            CP_EVENT_WRITE if count == 4 => {
                assert_eq!(va(1), BASE + FENCE);
                q.fence.write_u32_le(0, p[3]);
                self.irqs += p[0] >> 31;
            }
            CP_EVENT_WRITE
            | CP_SET_PROTECTED_MODE
            | CP_WAIT_REG_MEM
            | CP_WAIT_FOR_IDLE
            | CP_WAIT_MEM_WRITES => {}
            other => panic!("opcode {other:#x}"),
        }
        true
    }
}

struct Rig {
    q: Q,
    cp: Cp,
    bell: Doorbell<ArrayMmio<0x808>>,
    hal: NopHal,
}

impl Rig {
    fn new() -> Self {
        Self {
            q: queue(),
            cp: Cp::new(),
            bell: Doorbell(ArrayMmio::new()),
            hal: NopHal::new(),
        }
    }
    fn submit(&mut self, t: Table, vas: &[u64]) -> Result<Point> {
        let streams: Vec<_> = vas.iter().map(|&va| Stream { va, dwords: 1 }).collect();
        self.q.submit(&self.hal, &self.bell, t, &streams)
    }
    fn step(&mut self) -> bool {
        let wptr = self.bell.0.read32(CP_RB_WPTR.offset);
        self.cp.step(&mut self.q, wptr)
    }
    fn poll(&mut self) -> Option<Completion> {
        self.q.poll(&self.hal)
    }
    fn crash(&mut self) {
        self.q.live = false;
        self.q.settle(&self.hal, HANG, None).unwrap();
        self.q.unplug();
        self.q.restart(KERNEL).unwrap();
        self.bell.0.write32(CP_RB_WPTR.offset, 0);
        self.cp.at = 0;
        self.cp.ttbr0 = KERNEL.ttbr0;
        self.q.live = true;
    }
}

#[test]
fn memory_users_can_read_holds_nothing_old() {
    let q = queue();
    assert!(q.ring.buffer().bytes().iter().all(|&b| b == 0));
    let code = q.microcode.bytes();
    assert_eq!((code[0], code[4995]), (0xb0, 7));
    assert!(code[4996..].iter().all(|&b| b == 0));
    assert_eq!(q.globals().parts[3].len, 8192);
}

#[test]
fn unsuitable_pages_come_back() {
    let f = image();
    let code = Microcode::parse(&f).unwrap();
    let new = |p, base| Q::new(chip(), p, &code, base, 0).map_err(|(e, _)| e);
    let buffer = |need, have| Error::Invalid(Invalid::Buffer { need, have });
    let mut p = pages();
    p.microcode = buf(0, PAGE);
    assert_eq!(new(p, BASE).unwrap_err(), buffer(8192, 4096));
    let mut p = pages();
    p.shadow = buf(0x80, PAGE);
    assert_eq!(new(p, BASE).unwrap_err(), buffer(4096, 4096));
    for base in [0, 0x10_0000, BASE + 1, (1 << 39) - 0x1000, !0xfff] {
        assert_eq!(
            new(pages(), base).unwrap_err(),
            Invalid::Globals { base }.into()
        );
    }
}

#[test]
fn requests_that_cannot_run_are_refused() {
    let mut r = Rig::new();
    let bad = |va, dwords| (Stream { va, dwords }, Invalid::Stream { va });
    for (s, e) in [
        bad(0x1000, 0),
        bad(0x1002, 1),
        bad(0x1000, 1 << 20),
        bad((1 << 39) - 4, 2),
        bad(u64::MAX - 3, 1),
    ] {
        let got = r.q.submit(&r.hal, &r.bell, table(0), &[s]);
        assert_eq!(got, Err(e.into()));
    }
    let four = Invalid::Streams { have: 4, max: 3 };
    assert_eq!(r.submit(table(0), &[4; 4]), Err(four.into()));
    r.submit(table(0), &[4]).unwrap();
    // The same ASID over another root.
    let mut twin = table(0);
    twin.ttbr0 += 0x1000;
    assert_eq!(r.submit(twin, &[4]), Err(Invalid::Asid(0x10).into()));
    for _ in 1..N {
        r.submit(table(1), &[4]).unwrap();
    }
    assert_eq!(r.submit(table(1), &[4]), Err(Invalid::Full.into()));
    r.q.live = false;
    assert_eq!(r.submit(table(1), &[4]), Err(Invalid::Asleep.into()));
}

#[test]
fn an_interrupt_finds_the_submission_done() {
    let mut r = Rig::new();
    for n in 0..3 {
        r.submit(table(n), &[4]).unwrap();
        while r.cp.irqs == 0 {
            assert!(r.step());
        }
        r.cp.irqs = 0;
        // Nothing else will wake the host.
        assert!(r.poll().is_some());
    }
}

#[test]
fn a_forged_fence_completes_nothing() {
    let mut r = Rig::new();
    let p = r.submit(table(0), &[4]).unwrap();
    for raw in [p.seqno as u32, 0, u32::MAX, p.seqno as u32 + 1] {
        r.q.fence.write_u32_le(0, raw);
        assert!(r.poll().is_none());
    }
    while r.step() {}
    assert_eq!(r.poll().unwrap().point, p);
}

/// A fence spoiled by a stream that never ends delays the submission before
/// it. The reset that follows finds it done all the same.
#[test]
fn a_spoiled_fence_does_not_fail_a_finished_submission() {
    let mut r = Rig::new();
    let good = r.submit(table(0), &[4]).unwrap();
    while r.step() {}
    let evil = r.submit(table(1), &[8]).unwrap();
    while r.cp.ran.len() < 2 {
        r.step();
    }
    r.q.fence.write_u32_le(0, 0xdead_beef);
    assert_eq!(r.poll(), None);
    assert_eq!(r.q.running(&r.hal), Some(evil.seqno));
    r.crash();
    let outcomes = [r.poll().unwrap(), r.poll().unwrap()];
    assert_eq!(outcomes[0].point, good);
    assert_eq!(outcomes[0].outcome, Outcome::Done);
    assert_eq!(outcomes[1].point, evil);
    assert_eq!(outcomes[1].outcome, Outcome::Failed(HANG));
}

/// The fence page was spoiled after everything ended. The submission cannot
/// be collected and nothing else will come, so it still counts as running:
/// the watchdog then brings about the reset that settles it.
#[test]
fn a_spoiled_fence_is_not_forgotten() {
    let mut r = Rig::new();
    let p = r.submit(table(0), &[4]).unwrap();
    while r.step() {}
    let right = r.q.fence.read_u32_le(0);
    r.q.fence.write_u32_le(0, 0xdead_beef);
    assert_eq!(r.q.running(&r.hal), Some(p.seqno));
    r.q.fence.write_u32_le(0, right);
    assert_eq!(r.q.running(&r.hal), None);
    assert_eq!(r.poll().unwrap().point, p);
}

#[test]
fn a_space_is_held_until_the_next_one_has_run() {
    let mut r = Rig::new();
    let chunk = |pa| buf(pa, 8 * PAGE);
    let g = r.q.globals();
    let mut spaces: Vec<Space<Buf, 1>> = (0..2u16)
        .map(|n| {
            Space::new(
                &r.hal,
                chunk(0x100_0000 * u64::from(n + 1)),
                &g,
                0x20 + n,
                1,
            )
            .unwrap()
        })
        .collect();
    let (b, a) = (spaces.pop().unwrap(), spaces.pop().unwrap());
    r.submit(a.table(), &[4]).unwrap();
    while r.step() {}
    assert!(r.poll().is_some());
    let a = a.retire(&r.q).unwrap_err();
    r.submit(b.table(), &[4]).unwrap();
    // The switch is in the ring but the GPU has not got to it.
    let a = a.retire(&r.q).unwrap_err();
    while r.step() {}
    assert!(r.poll().is_some());
    let gone = a.retire(&r.q).unwrap();
    assert_eq!((gone.request().asid, gone.request().size), (0x20, 1 << 39));
    assert!(gone.flushed()[0].is_some());
    b.retire(&r.q).unwrap_err();
}

#[test]
fn a_fault_from_elsewhere_is_collateral() {
    let mut r = Rig::new();
    r.submit(table(0), &[4]).unwrap();
    let noted = Fault { code: 77, ..HANG };
    r.submit(table(1), &[4]).unwrap();
    r.q.live = false;
    r.q.settle(&r.hal, HANG, Some(table(1).ttbr0)).unwrap();
    // Settling again, as after a cancelled recovery, changes nothing.
    r.q.settle(&r.hal, noted, None).unwrap();
    let Outcome::Failed(f) = r.poll().unwrap().outcome else {
        panic!()
    };
    assert!(f.is_innocent());
    assert_eq!(r.poll(), None);
    r.q.unplug();
    r.q.restart(KERNEL).unwrap();
    r.q.live = true;
    assert_eq!(r.submit(table(3), &[4]), Err(Invalid::Replay.into()));
    r.q.replay(&r.hal, &r.bell, |_, _| true).unwrap();
}

#[test]
fn spaces_keep_out_of_the_reserved_ranges() {
    use iommu::arm::pte::{ARM_LPAE_PTE_AP_RDONLY, ARM_LPAE_PTE_AP_UNPRIV, ARM_LPAE_PTE_XN, Pte};
    let r = Rig::new();
    let g = r.q.globals();
    let new = |asid| Space::<_, 1>::new(&r.hal, buf(0x100_0000, 16 * PAGE), &g, asid, 0);
    for asid in [2, 8, 256] {
        assert_eq!(new(asid).unwrap_err().0, Invalid::Asid(asid).into());
    }
    let small = Space::<_, 1>::new(&r.hal, buf(0x100_0000, 2 * PAGE), &g, 9, 0);
    assert!(matches!(
        small.unwrap_err().0,
        Error::Invalid(Invalid::Table(_))
    ));
    let mut s = new(9).unwrap();
    assert_eq!(s.table().ttbr0, 9 << 48 | 0x100_0000);
    let rights = |s: &Space<Buf, 1>, off| -> Pte { s.tree().translate(BASE + off).unwrap().1 };
    for (off, user, write, exec) in [
        (0, true, false, false),
        (SHADOW, false, true, false),
        (FENCE, true, true, false),
        (UCODE, true, false, true),
    ] {
        let p = rights(&s, off).0;
        assert_eq!(p & ARM_LPAE_PTE_AP_UNPRIV != 0, user, "{off:#x}");
        assert_eq!(p & ARM_LPAE_PTE_AP_RDONLY == 0, write, "{off:#x}");
        assert_eq!(p & ARM_LPAE_PTE_XN == 0, exec, "{off:#x}");
    }
    let mut map = |va, len, prot| {
        let backing = core::iter::once(Extent {
            pa: 0x4000_0000,
            len,
        });
        s.map(&r.hal, va, backing, prot)
    };
    for (va, len) in [
        (BASE - 0x1000, 0x2000),
        (BASE + Globals::SPAN - 0x1000, 0x1000),
        (0x17_f000, 0x1000),
        (0, 0x20_0000),
        (0, 1 << 39),
    ] {
        assert_eq!(map(va, len, Prot::RW), Err(Invalid::Reserved { va }.into()));
    }
    for prot in [
        Prot::WRITE,
        Prot::RW.with(Prot::PRIV),
        Prot::RW.with(Prot::MMIO),
    ] {
        assert_eq!(map(0x1000, 0x1000, prot), Err(Invalid::Protection.into()));
    }
    assert!(matches!(
        map(0x1000, 0x1000, Prot::RW.with(Prot::CACHE)),
        Err(Error::Unsupported(_))
    ));
    map(BASE - 0x1000, 0x1000, Prot::RW).unwrap();
    map(BASE + Globals::SPAN, 0x1000, Prot::RW).unwrap();
    assert_eq!(
        s.unmap(&r.hal, BASE - 0x1000, 0x2000),
        Err(Invalid::Reserved { va: BASE - 0x1000 }.into())
    );
    assert!(s.unmap(&r.hal, BASE - 0x1000, 0x1000).unwrap().is_some());
}

#[derive(Debug, Clone)]
enum Op {
    Submit { table: u64, streams: usize },
    Run(usize),
    Poll,
    Scribble(u32),
    Crash { keep: u8 },
}

fn ops() -> impl Strategy<Value = Vec<Op>> {
    let op = prop_oneof![
        4 => (0u64..3, 0usize..4).prop_map(|(table, streams)| Op::Submit { table, streams }),
        4 => (1usize..30).prop_map(Op::Run),
        3 => Just(Op::Poll),
        1 => any::<u32>().prop_map(Op::Scribble),
        1 => any::<u8>().prop_map(|keep| Op::Crash { keep }),
    ];
    prop::collection::vec(op, 1..250)
}

proptest! {
    /// Everything submitted comes back once, in order, and with the outcome
    /// that a plain list of what ran predicts.
    #[test]
    fn agrees_with_a_list(ops in ops()) {
        let mut r = Rig::new();
        // Point, table, streams; and what the outcome must be, if known.
        let mut waiting: VecDeque<(Point, u64, Vec<u64>, Option<bool>)> = VecDeque::new();
        let mut next = 0x1000u64;
        let mut expected_runs = Vec::new();
        for op in ops.into_iter().chain([Op::Run(100_000), Op::Poll]) {
            match op {
                Op::Submit { table: t, streams } => {
                    let vas: Vec<u64> = (0..streams as u64).map(|i| next + 4 * i).collect();
                    next += 0x1000;
                    match r.submit(table(t), &vas) {
                        Ok(p) => waiting.push_back((p, table(t).ttbr0, vas, None)),
                        Err(e) => {
                            prop_assert_eq!(e, Invalid::Full.into());
                            prop_assert_eq!(waiting.len(), N);
                        }
                    }
                }
                Op::Run(n) => { for _ in 0..n { if !r.step() { break; } } }
                Op::Poll => while let Some(c) = r.poll() {
                    let (p, t, vas, dropped) = waiting.pop_front().unwrap();
                    prop_assert_eq!(c.point, p);
                    prop_assert_eq!(r.q.is_done(p), Some(true));
                    match c.outcome {
                        Outcome::Done => {
                            prop_assert_eq!(dropped, None);
                            expected_runs.extend(vas.iter().map(|&v| (t, v)));
                        }
                        Outcome::Dropped => prop_assert_eq!(dropped, Some(true)),
                        // Ran in part: that part is found below.
                        Outcome::Failed(_) => {
                            let part = vas.iter().map(|&v| (t, v));
                            expected_runs.extend(part.filter(|x| r.cp.ran.contains(x)));
                        }
                    }
                },
                // Only a stream that is running can.
                Op::Scribble(v) => {
                    let before = r.cp.ran.len();
                    while r.cp.ran.len() == before && r.step() {}
                    if r.cp.ran.len() > before { r.q.fence.write_u32_le(0, v); }
                }
                Op::Crash { keep } => {
                    r.crash();
                    let mut i = 0;
                    let mut dropped = Vec::new();
                    r.q.replay(&r.hal, &r.bell, |p, _| {
                        i += 1;
                        let yes = keep >> (i % 8) & 1 == 1;
                        if !yes { dropped.push(p); }
                        yes
                    }).unwrap();
                    for w in &mut waiting {
                        if dropped.contains(&w.0) { w.3 = Some(true); }
                    }
                }
            }
        }
        prop_assert!(waiting.is_empty(), "{:?}", waiting);
        prop_assert_eq!(&r.cp.ran, &expected_runs);
    }
}

/// The packets of one submission, spelled out. The order carries the
/// guarantees: the stream, its flush and fence, idle, and only then the
/// shadow, and the interrupt last.
#[test]
fn a_submission_word_for_word() {
    let mut r = Rig::new();
    let stream = Stream {
        va: 0x40_1234_5000,
        dwords: 0x21,
    };
    let to = table(1);
    r.q.submit(&r.hal, &r.bell, to, &[stream]).unwrap();
    let wptr = r.bell.0.read32(CP_RB_WPTR.offset) as usize;
    let have: Vec<u32> = (0..wptr)
        .map(|i| r.q.ring.buffer().read_u32_le(i * 4))
        .collect();
    let want = [
        // Unprotected: clear the counters and change the table.
        &[0x70df_0001, 0][..],
        &[0x4005_0e01, 1],
        &[0x70d3_0004, 0x9000_1000, 0x0011_0000, 101, 0],
        &[0x7046_0001, 0x31],
        &[0x70bc_8006, 3, 0x50f, 0, 1, 1, 0],
        &[0x70df_0001, 1],
        // Forget the depth and the colour cache.
        &[0x7046_0001, 0x18],
        &[0x7046_0001, 0x19],
        &[0x70bf_8003, 0x1234_5000, 0x40, 0x21],
        &[0x4008_8501 | 0x0800_0000, 0xffff_f001],
        &[0x7092_8000],
        &[0x7046_0004, 4, 0xfc00_9000, 0, 0xffff_f001],
        &[0x7026_8000],
        &[0x7062_0002, 0xfc00_8000, 0],
        &[0x7092_8000],
        &[0x7046_0004, 0x8000_0004, 0xfc00_9000, 0, 0xffff_f001],
    ]
    .concat();
    assert_eq!(have, want);
}
