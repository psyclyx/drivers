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

/// The same with contexts, priorities and the firmware's scheduler, and
/// stops at any moment. Each context keeps its order.
mod scheduled {
    use super::{Dice, Kind};
    use crate::common::{
        BASE, CODE, DATA, Dma, Finder, HANG, LEVEL, PATIENCE, Rest, clean, code, config, gmu, map,
        power_up, space, windows, words, work,
    };
    use adreno_gen8::sched::{Context, Dependency, Event, Options, Signal};
    use adreno_gen8::{Controller, Outcome, StallsTerminated, Table};
    use adreno_gen8_model::{Injection, Model, ModelConfig, Stream};
    use core::time::Duration;
    use gpu::Point;
    use hw::time::us;
    use std::collections::{BTreeSet, VecDeque};

    struct Job {
        seqno: u64,
        slot: usize,
        value: u32,
        kind: Kind,
        after: Vec<Point>,
    }
    /// With fences: work waits for other work and for fences from outside,
    /// and fences are signalled for some of it.
    #[allow(clippy::too_many_lines)]
    fn day(seed: u64, fences: bool) -> [usize; 4] {
        let s = adreno_gen8_model::coherent(ModelConfig {
            protocol: if fences { 7 } else { 5 },
            ..ModelConfig::canoe()
        });
        // Fences: of others that are not signalled, and of ours.
        let (mut theirs, mut ours) = (Vec::new(), BTreeSet::new());
        let mut d = Dice(seed * 0x9e37_79b9 + 1);
        let mut gmu = gmu(&s);
        let mut w = work(&s, &gmu);
        assert!(w.globals().all(|g| g.va >= BASE));
        let kernel = space(&s, w.globals(), 1, 0);
        let mut gpu = Controller::new(windows(&s.mmio()), config(), LEVEL);
        let (bell, irq) = (gpu.bell(), gpu.scheduler_irq_handle());
        let mut find = Finder {
            s: &s,
            asked: Vec::new(),
            refuse: None,
        };
        let mut rest = Rest {
            s: &s,
            refuse: None,
        };
        let mut count = [0; 4];
        let (mut spaces, mut contexts, mut out) = (Vec::<Table>::new(), Vec::new(), Vec::new());
        let mut jobs: [VecDeque<Job>; 4] = Default::default();
        let mut expect = [[0u32; 64]; 4];
        let mut up = false;
        for n in 0..120u32 {
            if !up {
                s.with_device(|m, _| {
                    for page in w.mappings() {
                        m.maps.map_gmu(page.va, page.pa, page.len);
                    }
                });
                power_up(&s, &gmu, kernel);
                let f = gpu.start_scheduled(&s, &mut gmu, &mut w, &mut rest, &mut find);
                s.run_within(PATIENCE, f).unwrap().unwrap();
                if contexts.is_empty() {
                    for i in 0..4u16 {
                        let table = space(&s, w.globals(), 0x10 + i, i.into());
                        let priority = d.roll(16) as u8;
                        let options = Options {
                            priority,
                            ..Options::default()
                        };
                        let c: Context = w.open(table, options, i.into()).unwrap();
                        let out_i: Dma = map(&s, table, DATA, &[]);
                        spaces.push(table);
                        contexts.push(c);
                        out.push(out_i);
                    }
                }
                let f = gpu.resume(&s, &mut gmu, &mut w, |_, _| true);
                s.run_within(PATIENCE, f).unwrap().unwrap();
                for c in &contexts {
                    let f = gpu.register(&s, &mut gmu, &mut w, *c);
                    s.run_within(PATIENCE, f).unwrap().unwrap();
                }
                up = true;
            }
            match d.roll(10) {
                0..=4 if w.outstanding() < 24 => {
                    let i = d.roll(4) as usize;
                    let kind = if d.roll(16) == 0 {
                        Kind::Hang
                    } else {
                        Kind::Good
                    };
                    let (slot, value) = (d.roll(32) as usize, n + 1);
                    let at = DATA + slot as u64 * 4;
                    let mut job = Stream::new()
                        .bin(at + 128, value)
                        .work(d.roll(9000) as u32)
                        .draw(at, value);
                    if kind == Kind::Hang {
                        job = job.hang();
                    }
                    let job = code(&s, spaces[i], CODE + u64::from(n) * 0x1000, &job);
                    let count = d.roll(4) as usize;
                    // Without a stream it neither works nor hangs.
                    let kind = if count == 0 { Kind::Fault } else { kind };
                    let streams = vec![job; count];
                    let (mut after, mut points) = (Vec::new(), Vec::new());
                    if fences && d.roll(2) == 0 {
                        let o = d.roll(4) as usize;
                        if let Some(j) = jobs[o].back() {
                            let point = Point {
                                timeline: o as u32,
                                seqno: j.seqno,
                            };
                            points.push(point);
                            after.push(Dependency::Point(contexts[o], point));
                        }
                    }
                    if fences && d.roll(3) == 0 {
                        theirs.push(1000 + n);
                        after.push(Dependency::Fence {
                            handle: 1000 + n,
                            context: 1,
                            seqno: 1,
                            signalled: false,
                        });
                    }
                    let c = contexts[i];
                    let sent = w.submit_after(&s, &bell, c, &streams, false, &after);
                    let point = sent.unwrap();
                    jobs[i].push_back(Job {
                        seqno: point.seqno,
                        slot,
                        value,
                        kind,
                        after: points,
                    });
                    if fences && d.roll(2) == 0 && w.signalling() < 16 {
                        let signal = Signal {
                            handle: n,
                            context: 9,
                        };
                        let (now, at) = (hw::Clock::now(&s), (c, point));
                        if w.signal_at(&s, &mut gmu, &bell, at, signal, now).unwrap() {
                            ours.insert(n);
                        }
                    }
                }
                5 | 6 => s.advance(Duration::from_nanos(d.roll(3000))),
                7 => s.advance(us(d.roll(600))),
                8 => {
                    let level = Some(d.roll(3) as u8);
                    let f = gpu.set_level(&s, &mut gmu, level, None, None);
                    match s.run_within(PATIENCE, f).unwrap() {
                        // It heard of the hang while it waited.
                        Ok(()) | Err(adreno_gen8::Error::Device(_)) => {}
                        Err(e) => panic!("{e}"),
                    }
                }
                _ => s.with_device(|m, cx| m.inject(cx, Injection::DropInterrupts(1))),
            }
            let stop = d.roll(20) == 0;
            let wait = d.roll(4) == 0;
            let mut failed = false;
            while let Some(f) = theirs.pop_if(|_| wait || d.roll(2) == 0) {
                s.with_device(|m, cx| m.signal_fence(cx.now(), f));
            }
            for _ in 0..2000 {
                irq.take_irq().unwrap();
                irq.take_gmu_irq().unwrap();
                while let Some(e) = w.service(&s, &mut gmu).unwrap() {
                    failed |= matches!(e, Event::Failed(_));
                    if let Event::Asked(q) = e {
                        w.answer(&s, &mut gmu, &bell, &q, |_| false).unwrap();
                    }
                }
                if failed || !wait || w.outstanding() == 0 {
                    break;
                }
                while let Some(c) = w.poll(&s) {
                    check(&mut jobs, &mut expect, &out, c, &mut count);
                }
                s.advance(us(20));
            }
            assert!(!wait || failed || w.outstanding() == 0, "{seed} at {n}");
            if failed || stop {
                gpu.abort(&s, &mut w).unwrap();
                s.with_device(|m, _| m.terminate());
                let f = gpu.suspend(&s, StallsTerminated);
                let core = s.run_within(PATIENCE, f).unwrap().unwrap();
                if core.is_on() {
                    s.with_device(Model::cut_core);
                }
                let f = gpu.sleep(&s, core);
                s.run_within(PATIENCE, f).unwrap().unwrap();
                s.with_device(Model::power_down);
                gpu.power_lost(&s, &mut w);
                let guilty = w.settle(&s, &mut gmu, HANG, None).unwrap();
                assert!(guilty.is_some() || !failed, "{seed} at {n}");
                count[2] += 1;
                up = false;
            }
            while let Some(c) = w.poll(&s) {
                check(&mut jobs, &mut expect, &out, c, &mut count);
            }
            if w.outstanding() == 0 {
                assert!(jobs.iter().all(VecDeque::is_empty));
                s.advance(us(if fences { 20 } else { 0 }));
                while let Some(f) = w.signalled(&s) {
                    assert!(ours.remove(&f.signal.handle), "{seed} at {n}");
                }
                assert_eq!((ours.len(), w.signalling()), (0, 0), "{seed} at {n}");
                for (mem, want) in out.iter().zip(&expect) {
                    assert_eq!(words(mem, 64), want, "{seed} at {n}");
                }
            }
            clean(&s);
        }
        count[3] = s.with_device(|m, _| m.interruptions()) as usize;
        count
    }
    fn check(
        jobs: &mut [VecDeque<Job>; 4],
        expect: &mut [[u32; 64]; 4],
        out: &[Dma],
        c: adreno_gen8::Completion,
        count: &mut [usize; 4],
    ) {
        let i = c.point.timeline as usize;
        let job = jobs[i].pop_front().expect("a job");
        assert_eq!(job.seqno, c.point.seqno);
        for p in job.after {
            let mut left = jobs[p.timeline as usize].iter();
            assert!(left.all(|j| j.seqno > p.seqno), "it did not wait");
        }
        let places = [job.slot, job.slot + 32];
        match (job.kind, c.outcome) {
            (Kind::Fault, Outcome::Done) => count[0] += 1,
            (Kind::Good, Outcome::Done) => {
                for p in places {
                    expect[i][p] = job.value;
                }
                count[0] += 1;
            }
            (Kind::Hang, Outcome::Failed(_)) => {
                let have = words(&out[i], 64);
                for p in places.into_iter().filter(|p| have[*p] == job.value) {
                    expect[i][p] = job.value;
                }
                count[1] += 1;
            }
            (k, o) => panic!("{k:?} ended as {o:?}"),
        }
    }

    #[test]
    fn random_contexts_match_the_oracle() {
        let mut sum = [0; 4];
        for seed in 1..=32 {
            for (s, n) in sum.iter_mut().zip(day(seed, seed > 16)) {
                *s += n;
            }
        }
        eprintln!("{sum:?} jobs done, jobs failed, recoveries, preemptions");
        assert!(
            sum[0] > 800 && sum[1] > 20 && sum[2] > 60 && sum[3] > 10,
            "{sum:?}"
        );
    }
}
