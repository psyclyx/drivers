//! More groups than slots and address spaces, doing everything at once and
//! being interrupted by everything, against an oracle that only counts.

#![allow(clippy::many_single_char_names, clippy::needless_range_loop)] // Groups are a, b and c.

mod common;

use common::*;
use gpu::Cause;
use hw::DmaBuffer;
use hw::time::{ms, us};
use mali_csf::sched::{Class, Report};
use mali_csf::{Config, Error, Escalation, Invalid, Rails, State};
use proptest::prelude::*;

const CLIENTS: usize = 9;
/// Where queue `q` counts its jobs.
const COUNT: usize = 64;

#[derive(Debug, Clone, Copy)]
enum Op {
    /// Add one to the queue's count.
    Add(usize, usize),
    /// A shader that writes the client's cached page.
    Shade(usize, usize, u32),
    /// A shader that fails.
    Fail(usize, usize),
    /// A stream that touches a hole. Ends the group.
    Hole(usize, usize),
    /// One client signals, another waits for it.
    Pair((usize, usize), (usize, usize)),
    /// Draw, with this many heap chunks.
    Render(usize, u32),
    /// Map a page and let a shader write to it.
    Map(usize, u32),
    /// Finish what uses the page, and take it back.
    Unmap(usize),
    /// Remove the client whatever it is doing, and put another in its place.
    Replace(usize, Class),
    Rest(Rails),
    Reset,
    FirmwareDies,
    LoseInterrupt(Line),
    Run(u64),
}

fn op() -> impl Strategy<Value = Op> {
    let class = prop::sample::select(vec![
        Class::Low,
        Class::Medium,
        Class::High,
        Class::Realtime,
    ]);
    let c = 0..CLIENTS;
    let q = 0..Q;
    let line = prop::sample::select(vec![Line::Job, Line::Gpu]);
    prop_oneof![
        8 => (c.clone(), q.clone()).prop_map(|(c, q)| Op::Add(c, q)),
        6 => (c.clone(), q.clone(), 0..200u32).prop_map(|(c, q, t)| Op::Shade(c, q, t)),
        2 => (c.clone(), q.clone()).prop_map(|(c, q)| Op::Fail(c, q)),
        1 => (c.clone(), q.clone()).prop_map(|(c, q)| Op::Hole(c, q)),
        8 => ((c.clone(), q.clone()), (c.clone(), q.clone())).prop_map(|(a, b)| Op::Pair(a, b)),
        3 => (c.clone(), 1..6u32).prop_map(|(c, n)| Op::Render(c, n)),
        4 => (c.clone(), any::<u32>()).prop_map(|(c, v)| Op::Map(c, v)),
        3 => c.clone().prop_map(Op::Unmap),
        2 => (c, class).prop_map(|(c, k)| Op::Replace(c, k)),
        1 => prop::sample::select(vec![Rails::Kept, Rails::Lost]).prop_map(Op::Rest),
        1 => Just(Op::Reset),
        1 => Just(Op::FirmwareDies),
        1 => line.prop_map(Op::LoseInterrupt),
        8 => (0..60u64).prop_map(|n| Op::Run(n * 50)),
    ]
}

/// What a client was told to do, and may have run into.
#[derive(Default)]
struct Expected {
    /// By queue, for each job: does it add to the count, and does it work?
    jobs: [Vec<(bool, Option<bool>)>; Q],
    /// Heap chunks its draws may have filled.
    chunks: u32,
    /// What the last shader wrote, if nothing can have overtaken it.
    data: Option<(usize, u32)>,
    page: Option<(Dma, u32, usize, Option<u64>)>,
    /// Asked for trouble that ends the group.
    asked: bool,
    /// The signals it owes: which object.
    owes: Vec<usize>,
}

struct Run {
    w: World,
    all: Vec<Expected>,
    /// How often each shared object has been signalled, once all is done.
    signals: [u64; 64],
    next: usize,
    lost: usize,
    unflushed: bool,
    /// The firmware has died, and perhaps nobody has noticed.
    dying: bool,
}

impl Run {
    fn new(groups: u32, spaces: u32, extract: Option<u64>) -> Self {
        let cfg = Config {
            ping: ms(20),
            ..config()
        };
        let mut model = small(groups, spaces);
        model.latency.extract = extract.map(us);
        let mut w = world_with(model, &cfg).up();
        w.thorough = false;
        let mut r = Self {
            w,
            all: Vec::new(),
            signals: [0; 64],
            next: 0,
            lost: 0,
            unflushed: false,
            dying: false,
        };
        for n in 0..CLIENTS {
            let c = r.w.client([Class::Low, Class::Medium, Class::High][n % 3]);
            r.w.heap(c, 8, 1, limits());
            r.all.push(Expected::default());
            r.all[c].jobs[0].push((false, Some(true)));
        }
        r
    }

    /// Turn the loop until `done`; a GPU that fails is brought back.
    fn until(&mut self, limit: u64, done: impl Fn(&World) -> bool) -> bool {
        let end = self.w.sim.now().saturating_add(us(limit));
        loop {
            let left = end.since(self.w.sim.now());
            match self.w.until(left.min(ms(5)), &done) {
                Ok(true) => return true,
                Ok(false) if left <= ms(5) => return false,
                Ok(false) => self.settle_debts(),
                Err(e) => self.revive(e),
            }
        }
    }
    fn revive(&mut self, e: Error) {
        assert!(
            !matches!(e, Error::Invalid(_) | Error::Unsupported(_)),
            "{e:?}"
        );
        assert_eq!(self.w.c.state(), State::Failed);
        self.w.heal();
        assert_eq!(self.w.recover(), Ok(Escalation::Done));
        self.settle_debts();
    }

    /// The caller answers for signals that will never come: whoever waits
    /// may go on. One that did come does no harm.
    fn settle_debts(&mut self) {
        for i in (0..CLIENTS)
            .filter(|&i| self.w.clients[i].is_some())
            .collect::<Vec<_>>()
        {
            let over = self
                .w
                .at(i)
                .reports
                .iter()
                .any(|r| matches!(r, Report::Ended(_)));
            if over {
                self.forgive(i);
            }
        }
    }
    fn forgive(&mut self, i: usize) {
        for o in core::mem::take(&mut self.all[i].owes) {
            self.w.common.write_u64_le(o * 64, 1 << 40);
            self.w.common.sync_for_device(o * 64, 8);
            self.w.seen.tick = true;
        }
        let _all = self.w.c.signalled(&self.w.sim, &mut self.w.g, |_, _| None);
    }

    /// Submit, waiting for room if there is none. False if the group is over.
    fn submit(
        &mut self,
        i: usize,
        q: usize,
        program: &[u64],
        adds: bool,
        works: impl Into<Option<bool>>,
    ) -> bool {
        loop {
            match self.w.try_submit(i, q, program) {
                Ok(_) => {
                    self.all[i].jobs[q].push((adds, works.into()));
                    return true;
                }
                Err(Error::Invalid(Invalid::RingFull)) => {
                    let room = move |w: &World| {
                        let j = &w.clients[i].as_ref().unwrap().jobs[q];
                        j.timeline().issued() - j.timeline().done() < 16
                    };
                    self.settle_debts();
                    assert!(self.until(400_000, room), "{}", self.w.stuck());
                }
                Err(Error::Invalid(Invalid::GroupOver)) => return false,
                Err(e) => panic!("{e:?}"),
            }
        }
    }
    fn shade(&mut self, i: usize, q: usize, job: asm::Job, works: bool) -> bool {
        // The description must not change under a shader that has yet to run.
        let c = self.w.at(i);
        let at = 0x400 + 32 * (c.issued[q] as usize % 32 + 32 * q);
        c.shared.write_bytes(at, &job.bytes());
        c.shared.sync_for_device(at, 32);
        self.submit(i, q, &compute(SHARED + at as u64), false, works)
    }

    fn apply(&mut self, op: Op) {
        match op {
            Op::Add(c, q) => {
                self.submit(
                    c,
                    q,
                    &signal(SHARED + (COUNT * (1 + q)) as u64, 1),
                    true,
                    true,
                );
            }
            Op::Shade(c, q, micros) => {
                let value = self.next as u32 + 1;
                let job = asm::Job {
                    address: DATA,
                    value,
                    micros,
                    fault: 0,
                };
                if self.shade(c, q, job, true) {
                    // Queues are not ordered against each other.
                    let e = &mut self.all[c];
                    e.data = match e.data {
                        Some((last, _)) if last != q => Some((Q, 0)),
                        _ => Some((q, value)),
                    };
                }
            }
            Op::Fail(c, q) => {
                let job = asm::Job {
                    address: DATA + 64,
                    value: 1,
                    micros: 3,
                    fault: 0x58,
                };
                self.shade(c, q, job, false);
            }
            Op::Hole(c, q) => {
                if self.submit(c, q, &store(SPARE + 0x10_0000, 1), false, false) {
                    self.all[c].asked = true;
                }
            }
            Op::Pair((a, p), (b, q)) => {
                let o = self.next % 64;
                let va = COMMON + o as u64 * 64;
                if self.submit(a, p, &signal(va, 1), false, true) {
                    let before = self.signals[o];
                    self.signals[o] += 1;
                    self.all[a].owes.push(o);
                    self.submit(b, q, &wait_above(va, before), false, true);
                }
            }
            Op::Render(c, n) => {
                // Up to four chunks there are, more fails the job.
                self.all[c].chunks += n;
                // A few may be lost when the group is moved.
                let works = (self.all[c].chunks <= 4).then_some(true);
                self.submit(c, 0, &render(n), false, works);
            }
            Op::Map(c, value) => {
                if self.all[c].page.is_some() {
                    return;
                }
                let d = zeroed(&self.w.sim, PAGE);
                let mut client = self.w.clients[c].take().unwrap();
                let f = self
                    .w
                    .c
                    .map(&self.w.sim, &mut client.space, SPARE, extent(&d), CACHED);
                let r = self.w.sim.run(f);
                self.w.clients[c] = Some(client);
                match r {
                    Ok(()) => {}
                    // A space that faulted is not mended.
                    Err(Error::Invalid(e)) => {
                        assert!(self.all[c].asked, "{e:?}");
                        return;
                    }
                    Err(e) => {
                        // It may be mapped or not, and the page is not free.
                        self.revive(e);
                        self.take_page(c, &d);
                        return;
                    }
                }
                let job = asm::Job {
                    address: SPARE + 128,
                    value,
                    micros: 10,
                    fault: 0,
                };
                let q = value as usize % Q;
                let going = self.shade(c, q, job, true);
                let n = going.then_some(self.w.at(c).issued[q]);
                self.all[c].page = Some((d, value, q, n));
            }
            Op::Unmap(c) => self.unmap(c),
            Op::Replace(c, class) => self.replace(c, class),
            Op::Rest(rails) => {
                if let Err(e) = self.w.suspend() {
                    return self.revive(e);
                }
                self.w.rails(false, false);
                self.w.rails(true, rails == Rails::Kept);
                match self.w.resume(rails) {
                    Ok(e) => assert_eq!(e, Escalation::Done),
                    Err(e) => self.revive(e),
                }
            }
            Op::Reset => {
                self.w.c.give_up(&self.w.sim);
                self.revive(Error::Gone);
            }
            Op::FirmwareDies => {
                self.w.inject(Injection::FirmwareFatal);
                self.lost += 1;
                self.dying = true;
            }
            Op::LoseInterrupt(line) => {
                self.w.inject(Injection::LoseInterrupts(line, 1));
                // The end of a flush: then nobody can say who was saved.
                // What jobs left in the caches goes with it.
                self.lost += usize::from(line == Line::Gpu);
                self.unflushed |= line == Line::Gpu;
            }
            Op::Run(n) => {
                self.until(n, |_| false);
            }
        }
        self.next += 1;
        self.settle_debts();
    }

    fn unmap(&mut self, c: usize) {
        let Some((d, value, q, n)) = self.all[c].page.take() else {
            return;
        };
        let finished = move |w: &World| n.is_none_or(|n| w.result(c, q, n).is_some());
        self.settle_debts();
        assert!(self.until(400_000, finished), "{}", self.w.stuck());
        self.take_page(c, &d);
        if n.and_then(|n| self.w.result(c, q, n)) == Some(true) {
            d.sync_for_cpu(128, 4);
            let found = d.read_u32_le(128);
            assert!(found == value || self.unflushed, "{found} {value}");
        }
    }
    fn take_page(&mut self, c: usize, d: &Dma) {
        let mut client = self.w.clients[c].take().unwrap();
        loop {
            let (ctrl, sim) = (&mut self.w.c, &self.w.sim);
            let f = ctrl.unmap(sim, &mut client.space, SPARE, PAGE as u64);
            match sim.run(f) {
                Ok(()) => break,
                Err(e) => self.revive_without(e),
            }
        }
        self.w.clients[c] = Some(client);
        self.w.freed(d);
    }
    /// While one client is out of the list.
    fn revive_without(&mut self, e: Error) {
        assert!(!matches!(e, Error::Invalid(_)), "{e:?}");
        self.w.heal();
        assert_eq!(self.w.recover(), Ok(Escalation::Done));
        self.w.seen.tick = true;
    }

    fn replace(&mut self, c: usize, class: Class) {
        self.unmap(c);
        self.check(c, false);
        self.forgive(c);
        let mut old = self.w.clients[c].take().unwrap();
        loop {
            let f = self.w.c.detach(&self.w.sim, &mut self.w.g, old.group);
            match self.w.sim.run(f) {
                Ok(()) => break,
                Err(e) => self.revive_without(e),
            }
        }
        let _group = self.w.g.remove(old.group).unwrap();
        loop {
            let f = self
                .w
                .c
                .release_space(&self.w.sim, &self.w.g, &mut old.space);
            match self.w.sim.run(f) {
                Ok(()) => break,
                Err(e) => self.revive_without(e),
            }
        }
        self.w.freed(&old.data);
        // Whatever else has gone wrong shows by the next ping.
        self.w.clients[c] = None;
        self.until(if self.dying { 25_000 } else { 0 }, |_| false);
        self.dying = false;
        assert_eq!(self.w.client(class), c);
        self.all[c] = Expected::default();
        self.w.heap(c, 8, 1, limits());
        self.all[c].jobs[0].push((false, Some(true)));
    }

    /// Compare one client with what it was told. `all`: nothing is under way.
    fn check(&mut self, i: usize, all: bool) {
        self.w.collect();
        let e = &self.all[i];
        let c = self.w.clients[i].as_ref().unwrap();
        let end = c.reports.iter().find_map(|r| match r {
            Report::Ended(f) => Some(*f),
            Report::Fault { .. } => None,
        });
        if let Some(f) = end {
            assert!(
                e.asked || (self.lost > 0 && f.cause == Cause::Collateral),
                "{f:?}"
            );
        }
        for q in 0..Q {
            let told: Vec<_> = c.done.iter().filter(|d| d.0 == q).collect();
            // Each once, in order, and all of them if it is over.
            assert!(told.iter().map(|d| d.1).eq(1..=told.len() as u64));
            if all || end.is_some() {
                assert_eq!(told.len(), e.jobs[q].len());
            }
            let mut counted = 0;
            for (d, &(adds, works)) in told.iter().zip(&e.jobs[q]) {
                // The one or the other, unless the group ended before.
                let right = works.is_none_or(|w| w != d.2);
                assert!(right || (d.2 && end.is_some()), "{i}: job {} of {q}", d.1);
                counted += u32::from(adds && !d.2);
            }
            let at = COUNT * (1 + q);
            c.shared.sync_for_cpu(at, 4);
            let found = c.shared.read_u32_le(at);
            let most = e.jobs[q].iter().filter(|j| j.0).count() as u32;
            assert!(
                (counted..=most).contains(&found),
                "{counted} {found} {most}"
            );
            if all && end.is_none() {
                assert_eq!(found, most);
            }
        }
    }

    fn finish(mut self) {
        // A dead firmware shows within the time of a ping, not at the end.
        self.until(25_000, |_| false);
        self.settle_debts();
        assert!(self.until(1_000_000, World::drained), "{}", self.w.stuck());
        self.w.heal();
        for c in 0..CLIENTS {
            self.unmap(c);
        }
        for c in 0..CLIENTS {
            self.check(c, true);
        }
        for c in 0..CLIENTS {
            let ended = !self
                .w
                .at(c)
                .reports
                .iter()
                .all(|r| matches!(r, Report::Fault { .. }));
            let client = self.w.retire(c);
            if let Some((q, value)) = self.all[c].data
                && q < Q
                && !ended
            {
                client.data.sync_for_cpu(0, 4);
                let found = client.data.read_u32_le(0);
                assert!(found == value || self.unflushed, "{found} {value}");
            }
        }
        self.w.clean();
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: if cfg!(miri) { 1 } else { 64 },
        failure_persistence: None,
        max_shrink_iters: 400,
        ..ProptestConfig::default()
    })]
    #[test]
    fn everything_at_once(
        ops in prop::collection::vec(op(), 1..80),
        groups in 3..6u32,
        spaces in 1..5u32,
        // How late the firmware says how far it has read.
        extract in prop::option::of(0..1000u64),
    ) {
        let mut r = Run::new(groups, spaces, extract);
        for op in ops {
            r.apply(op);
        }
        r.finish();
    }
}
