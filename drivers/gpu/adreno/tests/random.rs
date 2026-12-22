//! Random work in several address spaces, with memory and spaces coming
//! and going and submissions that hang, against an oracle that knows only
//! what a submission does and that they happen in order.
mod common;
use adreno::{Outcome, Table};
use adreno_model::{ModelConfig, Stream};
use common::*;
use gpu::{Cause, Point};
use hw::time::us;
use std::collections::{BTreeMap, VecDeque};

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 32
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn chance(&mut self, percent: usize) -> bool {
        self.below(100) < percent
    }
}

const SPACES: usize = 3;
const SLOTS: usize = 4;
/// Cells per slot, each in a cache line of its own.
const CELLS: usize = 8;

/// `None` where a submission that failed half-way may have written.
type Page = [Option<u32>; CELLS];
/// A cell: slot and index.
type Cell = (usize, usize);

#[derive(Clone, Copy, Debug)]
enum Op {
    Set(Cell, u32),
    Copy(Cell, Cell),
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    Well,
    Fault,
    Hang,
}
struct Job {
    point: Point,
    space: usize,
    ops: Vec<Op>,
    end: End,
}
struct Home {
    space: User,
    slots: BTreeMap<usize, (Dma, Page)>,
    code: u64,
}

fn va((slot, cell): Cell) -> u64 {
    DATA + slot as u64 * 0x1000 + cell as u64 * 64
}
fn look(mem: &Dma, want: &Page, what: &str) {
    let now = words(mem, CELLS * 16);
    for (i, w) in want.iter().enumerate() {
        if let Some(w) = w {
            assert_eq!(now[i * 16], *w, "{what} cell {i}");
        }
    }
}

struct Run<'a> {
    rig: Rig<'a>,
    s: &'a World,
    rng: Rng,
    homes: Vec<Home>,
    jobs: VecDeque<Job>,
    /// Memory given back, and what it held then.
    freed: Vec<(Dma, Page)>,
    counts: [usize; 4],
    /// Spaces of which some outstanding submission was called faulty.
    blamed: [bool; SPACES],
}

impl Run<'_> {
    fn home(&mut self, asid: u16) -> Home {
        let tag = self.rng.next() as u32;
        Home {
            space: space(self.s, &self.rig.q, asid, tag),
            slots: BTreeMap::new(),
            code: CODE,
        }
    }
    fn cell(&mut self, slots: &[usize]) -> Cell {
        (slots[self.rng.below(slots.len())], self.rng.below(CELLS))
    }

    fn submit(&mut self) {
        let at = self.rng.below(SPACES);
        let slots: Vec<usize> = self.homes[at].slots.keys().copied().collect();
        if slots.is_empty() {
            return;
        }
        let end = match self.rng.below(100) {
            0..4 => End::Hang,
            4..8 => End::Fault,
            _ => End::Well,
        };
        let mut ops = Vec::new();
        // Drop what an earlier stream left in the shader cache.
        let mut commands = Stream::new().event(0x31);
        // The command processor and the colour cache first, then shaders.
        for _ in 0..self.rng.below(4) {
            let (to, from, v) = (self.cell(&slots), self.cell(&slots), self.rng.next() as u32);
            commands = match self.rng.below(3) {
                0 => {
                    ops.push(Op::Copy(to, from));
                    commands.copy(va(to), va(from))
                }
                1 => {
                    ops.push(Op::Set(to, v));
                    commands.write(va(to), &[v])
                }
                _ => {
                    ops.push(Op::Set(to, v));
                    commands
                        .fill(va(to), 1, v)
                        .flush_color(va((slots[0], 0)) + 0xf00, 1)
                }
            }
            .wait_idle();
        }
        for _ in 0..self.rng.below(4) {
            let (to, from, v) = (self.cell(&slots), self.cell(&slots), self.rng.next() as u32);
            commands = if self.rng.chance(50) {
                ops.push(Op::Copy(to, from));
                commands.shade_copy(va(to), va(from), 1)
            } else {
                ops.push(Op::Set(to, v));
                commands.shade(va(to), 1, v)
            };
        }
        commands = match end {
            End::Well => commands,
            End::Fault => commands.shade(DATA + 0x100_0000, 1, 0),
            End::Hang => commands.stall(),
        };
        let home = &mut self.homes[at];
        let job = self.rig.code(&mut home.space, home.code, &commands);
        home.code += 0x1000;
        let table = home.space.table();
        let point = loop {
            match self.rig.q.submit(self.s, &self.rig.bell, table, &[job]) {
                Ok(p) => break p,
                Err(e) => assert_eq!(e, adreno::Invalid::Full.into()),
            }
            self.settle();
        };
        self.jobs.push_back(Job {
            point,
            space: at,
            ops,
            end,
        });
    }

    /// Take completions. They come in order, one for each submission.
    fn collect(&mut self) {
        for (point, outcome) in self.rig.outcomes() {
            let job = self.jobs.pop_front().expect("one completion per job");
            assert_eq!(point, job.point);
            match outcome {
                Outcome::Done => {
                    assert_ne!(job.end, End::Hang);
                    // Then an earlier one of the space took the blame.
                    assert!(job.end == End::Well || self.blamed[job.space]);
                    self.counts[0] += 1;
                }
                Outcome::Failed(f) if f.cause == Cause::Hang => {
                    assert_eq!(job.end, End::Hang);
                    self.counts[2] += 1;
                }
                Outcome::Failed(f) => {
                    assert!(matches!(f.cause, Cause::Translation { .. }), "{f:?}");
                    // Which submission it was is a guess, the space is not.
                    let culprit = |j: &Job| j.space == job.space && j.end == End::Fault;
                    assert!(culprit(&job) || self.jobs.iter().any(culprit));
                    self.blamed[job.space] = true;
                    self.counts[1] += 1;
                }
                Outcome::Dropped => {
                    self.counts[3] += 1;
                    continue;
                }
            }
            let slots = &mut self.homes[job.space].slots;
            let known = job.end != End::Hang;
            for op in job.ops {
                let ((slot, cell), v) = match op {
                    Op::Set(to, v) => (to, Some(v)),
                    Op::Copy(to, (slot, cell)) => (to, slots[&slot].1[cell]),
                };
                slots.get_mut(&slot).unwrap().1[cell] = v.filter(|_| known);
            }
        }
    }

    /// Finish everything, through recoveries if need be.
    fn settle(&mut self) {
        while self.rig.settle().is_err() {
            // Sometimes a process has died in the meantime.
            let gone: Option<Table> = self
                .rng
                .chance(30)
                .then(|| self.homes[self.rng.below(SPACES)].space.table());
            self.rig.recover(HANG, None, |_, t| Some(t) != gone);
            self.collect();
        }
        self.collect();
        assert!(self.jobs.is_empty());
        self.blamed = [false; SPACES];
        for (at, h) in self.homes.iter().enumerate() {
            for (slot, (mem, want)) in &h.slots {
                look(mem, want, &format!("space {at} slot {slot}"));
            }
        }
    }

    fn step(&mut self) {
        let at = self.rng.below(SPACES);
        let slot = self.rng.below(SLOTS);
        match self.rng.below(100) {
            0..60 => self.submit(),
            60..75 => {
                let pause = us(self.rng.below(40) as u64);
                self.s.advance(pause);
                self.rig.interrupt();
                self.collect();
            }
            75..96 if !self.homes[at].slots.contains_key(&slot) => {
                // New memory appears while the GPU runs.
                let home = &mut self.homes[at].space;
                let mem = self.rig.map(home, va((slot, 0)), &[]);
                self.homes[at].slots.insert(slot, (mem, [Some(0); CELLS]));
            }
            75..96 => {
                // Memory goes once its last user is done.
                while self.jobs.iter().any(|j| j.space == at) {
                    self.settle();
                }
                let (home, s) = (&mut self.homes[at], self.s);
                let gone = home.slots.remove(&slot).unwrap();
                s.run(home.space.release(s, &mut Tlb(s), va((slot, 0)), 0x1000))
                    .unwrap()
                    .unwrap();
                self.freed.push(gone);
            }
            _ => {
                // A whole space goes, and its ASID to the next one.
                self.settle();
                self.rig.submit(self.rig.kernel.table(), &[]);
                self.rig.settle().unwrap();
                self.rig.outcomes();
                let asid = self.homes[at].space.table().asid();
                let old = self.homes.remove(at);
                self.rig.retire(old.space).map_err(|_| "held").unwrap();
                self.freed.extend(old.slots.into_values());
                let new = self.home(asid);
                self.homes.insert(at, new);
            }
        }
    }
}

fn run(seed: u64) -> [usize; 4] {
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let s = world_with(ModelConfig {
        packet: core::time::Duration::from_nanos([20, 200, 2000][rng.below(3)]),
        ..ModelConfig::holi()
    });
    s.set_tracing(false);
    let mut r = Run {
        rig: bring_up(&s),
        s: &s,
        rng,
        homes: Vec::new(),
        jobs: VecDeque::new(),
        freed: Vec::new(),
        counts: [0; 4],
        blamed: [false; SPACES],
    };
    for n in 0..SPACES {
        let home = r.home(0x10 + n as u16);
        r.homes.push(home);
    }
    for _ in 0..150 {
        r.step();
    }
    r.settle();
    for (mem, want) in &r.freed {
        look(mem, want, "freed");
    }
    r.rig.clean();
    r.counts
}

#[test]
fn random_work_matches_the_oracle() {
    let mut total = [0; 4];
    for seed in 1..=24 {
        let one = std::panic::catch_unwind(|| run(seed));
        let one = one.unwrap_or_else(|e| {
            eprintln!("seed {seed}");
            std::panic::resume_unwind(e)
        });
        for (t, n) in total.iter_mut().zip(one) {
            *t += n;
        }
    }
    eprintln!("done, faulted, hung, dropped: {total:?}");
    assert!(total.iter().all(|n| *n > 5), "{total:?}");
}
