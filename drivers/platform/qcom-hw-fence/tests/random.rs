//! Everything at once, for many orders of events.
mod common;
use common::*;
use proptest::prelude::*;
use qcom_hw_fence::{Child, Client, Fence, Notice, Owner, RESET, Reset};
use std::collections::BTreeMap;

const CLIENTS: [Client; 4] = [GPU, VPU, IPE, DISPLAY];

#[derive(Debug, Clone)]
enum Op {
    Create(usize),
    Wait(usize, usize),
    Join(usize, usize, usize),
    /// The hardware, with an error.
    Done(usize, u32),
    /// The kernel, on the client's behalf.
    Signal(usize),
    /// The `SoCCP` makes some progress.
    Steps(usize),
    Reset(usize),
    Crash(bool),
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        6 => (0..4usize).prop_map(Op::Create),
        6 => (0..4usize, any::<usize>()).prop_map(|(c, f)| Op::Wait(c, f)),
        3 => (1..3usize, any::<usize>(), any::<usize>()).prop_map(|(c, a, b)| Op::Join(c, a, b)),
        6 => (any::<usize>(), 0..3u32).prop_map(|(f, e)| Op::Done(f, e)),
        1 => any::<usize>().prop_map(Op::Signal),
        4 => (0..12usize).prop_map(Op::Steps),
        1 => (0..4usize).prop_map(Op::Reset),
        1 => any::<bool>().prop_map(Op::Crash),
    ]
}

/// A fence that the test holds a reference to.
#[derive(Debug)]
struct Held {
    fence: Fence,
    owner: usize,
    /// The hardware or the kernel has signalled it.
    signalled: bool,
    references: usize,
    /// Clients that will be told through their queue, and how often.
    expect: BTreeMap<usize, usize>,
}

struct Test {
    w: World,
    held: Vec<Held>,
    /// What each client was told of each handle.
    got: BTreeMap<(usize, u32), usize>,
    serial: u64,
}

impl Test {
    fn drain(&mut self) {
        for (i, c) in CLIENTS.iter().enumerate() {
            for (handle, _) in self.w.read(*c) {
                *self.got.entry((i, handle)).or_default() += 1;
            }
        }
    }

    fn pick(&self, n: usize) -> Option<usize> {
        // Joins have no hardware.
        let own: Vec<_> = (0..self.held.len())
            .filter(|i| self.held[*i].owner < 4)
            .collect();
        (!own.is_empty()).then(|| own[n % own.len()])
    }

    fn step(&mut self, op: &Op) {
        self.serial += 1;
        match *op {
            Op::Create(owner) => {
                let c = Owner::Client(CLIENTS[owner]);
                let f = &mut self.w.f;
                if let Ok(fence) = f.create(&self.w.host, c, owner as u64 + 1, self.serial) {
                    self.held.push(Held {
                        fence,
                        owner,
                        signalled: false,
                        references: 1,
                        expect: BTreeMap::new(),
                    });
                }
            }
            Op::Wait(c, f) => {
                let Some(f) = self.pick(f) else { return };
                if self.held[f].owner == c || self.held[f].expect.contains_key(&c) {
                    return;
                }
                let fence = self.held[f].fence;
                let late = self.w.wait(CLIENTS[c], &fence);
                self.held[f].references += 1;
                // The GPU is not told of the past, and the display has no
                // use for its queue.
                let queued = c != 3 && !(c == 0 && late.is_some());
                self.held[f].expect.insert(c, usize::from(queued));
            }
            Op::Join(c, a, b) => {
                let (Some(a), Some(b)) = (self.pick(a), self.pick(b)) else {
                    return;
                };
                let children = [a, b].map(|i| Child::Fence(self.held[i].fence));
                let j = self
                    .w
                    .f
                    .join(&self.w.host, CLIENTS[c], 99, self.serial, &children, |n| {
                        panic!("{n:?}")
                    });
                if let Ok(j) = j {
                    self.held.push(Held {
                        fence: j.fence,
                        owner: 9,
                        signalled: true,
                        references: 1,
                        expect: [(c, 1)].into(),
                    });
                }
            }
            Op::Done(f, error) => {
                let Some(f) = self.pick(f) else { return };
                let held = &mut self.held[f];
                if !held.signalled {
                    held.signalled = true;
                    let (owner, fence) = (CLIENTS[held.owner], held.fence);
                    self.w.done(owner, &fence, error);
                }
            }
            Op::Signal(f) => {
                let Some(f) = self.pick(f) else { return };
                let held = &mut self.held[f];
                // The display's hardware has to do it as well.
                if !held.signalled && held.owner != 3 {
                    held.signalled = true;
                    let (owner, fence) = (CLIENTS[held.owner], held.fence);
                    let f = &mut self.w.f;
                    f.signal(&self.w.host, owner, &fence, 0, |n| panic!("{n:?}"))
                        .unwrap();
                }
            }
            Op::Steps(n) => {
                for _ in 0..n {
                    self.w.soccp().step();
                }
            }
            Op::Reset(c) => {
                // Its hardware is stopped and has nothing under way.
                self.w.host.settle();
                self.drain();
                let how = Reset {
                    error: RESET,
                    release: false,
                };
                self.w.reset(CLIENTS[c], how);
                for h in &mut self.held {
                    h.signalled |= h.owner == c;
                    let told = (c, h.fence.handle());
                    if let Some(n) = h.expect.get_mut(&c) {
                        *n = self.got.get(&told).copied().unwrap_or(0);
                    }
                }
            }
            Op::Crash(holding) => {
                // Before it has marked a fence, or after all is done. In
                // between, those it has not told are lost, as in Linux.
                self.w.host.settle();
                if let Some(f) = self.pick(0)
                    && holding
                {
                    self.w.soccp().die_with_lock = true;
                    self.step(&Op::Done(f, 0));
                    self.w.host.settle();
                }
                self.w.soccp().crash();
                self.w.f.stopping(&self.w.host).unwrap();
                let tell = |n: Notice| panic!("{n:?}");
                self.w.f.stopped(&self.w.host, tell).unwrap();
                for h in &mut self.held {
                    h.signalled = true;
                }
                self.w.boot();
            }
        }
        // The clients' hardware keeps up.
        self.drain();
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(400))]

    /// Every client is told of every fence exactly once, and nothing is left
    /// in the table.
    #[test]
    fn everybody_is_told_once(ops in prop::collection::vec(op(), 1..60), seed in 1..u64::MAX) {
        let mut t = Test {
            w: World::ready(small(24), seed),
            held: vec![],
            got: BTreeMap::new(),
            serial: 0,
        };
        for op in &ops {
            t.step(op);
            // Handles come back only once everybody has forgotten them.
            if t.held.len() > 5 {
                t.finish();
            }
        }
        t.finish();
        t.w.clean();
        prop_assert!(t.w.told.is_empty());
    }
}

impl Test {
    /// Signal what is left, give everything back, and compare.
    fn finish(&mut self) {
        for i in 0..self.held.len() {
            if !self.held[i].signalled {
                self.held[i].signalled = true;
                let (owner, fence) = (CLIENTS[self.held[i].owner], self.held[i].fence);
                self.w.done(owner, &fence, 0);
            }
            self.w.host.settle();
            self.drain();
        }
        self.w.host.settle();
        self.drain();
        for h in self.held.drain(..) {
            assert!(self.w.f.status(&self.w.host, &h.fence).unwrap().is_some());
            for (c, n) in &h.expect {
                let got = self.got.get(&(*c, h.fence.handle())).copied();
                assert_eq!(got.unwrap_or(0), *n, "client {c} and {:?}", h.fence);
            }
            for _ in 0..h.references {
                self.w.f.release(&self.w.host, h.fence).unwrap();
            }
        }
        self.got.clear();
        assert_eq!(self.w.soccp().used(), 0);
        let none: [String; 0] = [];
        assert_eq!(self.w.soccp().wrong, none);
    }
}
