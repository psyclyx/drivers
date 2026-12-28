//! Random days, against an oracle of what each job leaves in memory.
#![allow(clippy::many_single_char_names, reason = "as in the other test files")]
mod common;
use adreno_gen8::{Outcome, Table};
use adreno_gen8_model::{Injection, Stream};
use common::*;
use core::time::Duration;
use gpu::Point;
use hw::time::us;

/// xorshift64
struct Dice(u64);
impl Dice {
    fn roll(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 % n
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Good,
    Fault,
    Hang,
}
struct Job {
    point: Point,
    space: usize,
    slot: u32,
    value: u32,
    kind: Kind,
}

fn day(seed: u64) -> [usize; 3] {
    let s = quick();
    let mut r = bring_up(&s);
    let mut d = Dice(seed * 0x9e37_79b9 + 1);
    let spaces: Vec<Table> = (0..3).map(|n| r.space(0x10 + n, n.into())).collect();
    let out: Vec<Dma> = spaces.iter().map(|t| r.map(*t, DATA)).collect();
    let mut jobs: Vec<Job> = Vec::new();
    let mut ended = 0;
    let mut expect = [[0u32; 64]; 3];
    let mut count = [0; 3];
    for n in 0..120u32 {
        match d.roll(10) {
            0..=4 if r.q.outstanding() < 8 => {
                let space = d.roll(3) as usize;
                let kind = match d.roll(20) {
                    0 => Kind::Fault,
                    1 => Kind::Hang,
                    _ => Kind::Good,
                };
                let (slot, value) = (d.roll(32) as u32, n + 1);
                let at = DATA + u64::from(slot) * 4;
                let mut job = Stream::new()
                    .binning(d.roll(4000) as u32)
                    .bin(at + 128, value)
                    .work(d.roll(4000) as u32)
                    .draw(at, value);
                job = match kind {
                    Kind::Good => job,
                    Kind::Fault => job.store(0x7000_0000 + u64::from(n) * 0x1000, 1),
                    Kind::Hang => job.hang(),
                };
                let job = r.code(spaces[space], CODE + u64::from(n) * 0x1000, &job);
                let point = r.submit(spaces[space], &[job]);
                jobs.push(Job {
                    point,
                    space,
                    slot,
                    value,
                    kind,
                });
            }
            5 | 6 => s.advance(Duration::from_nanos(d.roll(3000))),
            7 => s.advance(us(d.roll(600))),
            8 => {
                let f = r
                    .gpu
                    .set_level(&s, &mut r.gmu, Some(d.roll(3) as u8), None, None);
                s.run_within(PATIENCE, f).unwrap().unwrap();
            }
            _ => r.inject(Injection::DropInterrupts(1)),
        }
        if d.roll(4) == 0 || r.q.outstanding() == 8 {
            while r.settle().is_err() {
                let f = r.faults.iter().rev().find(|f| f.is_stalled()).copied();
                r.faults.clear();
                let (why, table) = f.map_or((HANG, None), |f| (f.fault(), Some(f.ttbr0)));
                r.recover(why, table, |_, _| true);
                count[2] += 1;
            }
            // Interrupts may have been lost.
            r.collect();
            assert_eq!(r.q.outstanding(), 0);
        }
        r.collect();
        for (point, outcome) in r.outcomes() {
            let job = &jobs[ended];
            ended += 1;
            assert_eq!(point, job.point);
            match (job.kind, outcome) {
                (Kind::Good, Outcome::Done) => {
                    expect[job.space][job.slot as usize] = job.value;
                    expect[job.space][job.slot as usize + 32] = job.value;
                    count[0] += 1;
                }
                (kind, Outcome::Failed(_)) => {
                    // In one space the older job pays for a fault that BV
                    // meets in a later one, whose own time comes too.
                    let rest = jobs[ended..].iter().take_while(|j| j.space == job.space);
                    let paid = rest.map(|j| j.kind).any(|k| k == Kind::Fault);
                    assert!(kind != Kind::Good || paid, "{seed}: an innocent job failed");
                    // It got anywhere between nothing and all of its work.
                    let have = words(&out[job.space], 64);
                    for i in [job.slot as usize, job.slot as usize + 32] {
                        if have[i] == job.value {
                            expect[job.space][i] = job.value;
                        }
                    }
                    count[1] += 1;
                }
                (k, o) => panic!("{seed}: {k:?} ended as {o:?}"),
            }
        }
        if r.q.outstanding() == 0 {
            for (mem, want) in out.iter().zip(&expect) {
                assert_eq!(words(mem, 64), want, "{seed} at {n}");
            }
        }
        r.clean();
    }
    count
}

#[test]
fn random_work_matches_the_oracle() {
    let mut sum = [0; 3];
    for seed in 1..=24 {
        for (s, n) in sum.iter_mut().zip(day(seed)) {
            *s += n;
        }
    }
    eprintln!("{sum:?} jobs done, jobs failed, recoveries");
    assert!(sum[0] > 500 && sum[1] > 20, "{sum:?}");
}
