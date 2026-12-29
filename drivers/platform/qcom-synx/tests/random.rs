//! This side and two firmwares do anything in any order, next to a plain
//! account of what has to come out.
#![allow(missing_docs, clippy::unwrap_used, clippy::many_single_char_names)]
use proptest::prelude::*;
use qcom_synx::{Core, Error, Handle, Invalid, Table, status};
use qcom_synx_model::{Firmware, Region, STRIDE, Told};
use std::collections::BTreeSet;

#[derive(Debug, Clone)]
enum Op {
    /// By whom, 0 is this side.
    Create(usize),
    Import(usize, usize),
    Release(usize, usize),
    Wait(usize, usize),
    Signal(usize, usize, u32),
    Merge(usize, usize, usize),
    Crash(usize),
}

fn op() -> impl Strategy<Value = Op> {
    let (who, which) = (|| 0..3usize, || 0..64usize);
    let ends = prop_oneof![3 => Just(2u32), 1 => Just(3), 1 => Just(4), 1 => Just(65)];
    prop_oneof![
        3 => who().prop_map(Op::Create),
        3 => (who(), which()).prop_map(|(a, b)| Op::Import(a, b)),
        3 => (who(), which()).prop_map(|(a, b)| Op::Release(a, b)),
        3 => (who(), which()).prop_map(|(a, b)| Op::Wait(a, b)),
        4 => (who(), which(), ends).prop_map(|(a, b, c)| Op::Signal(a, b, c)),
        4 => (which(), which(), which()).prop_map(|(a, b, c)| Op::Merge(a, b, c)),
        1 => (1..3usize).prop_map(Op::Crash),
    ]
}

/// What is known of a fence. Never removed.
#[derive(Debug)]
struct Fence {
    number: u32,
    held: [bool; 3],
    waits: BTreeSet<usize>,
    status: u32,
    parts: usize,
    joins: Vec<usize>,
}

const CORES: [Core; 3] = [Core::Apps, Core::Icp, Core::Iris];

#[derive(Default)]
struct Account {
    all: Vec<Fence>,
    told: Vec<Told>,
}

impl Account {
    fn add(&mut self, number: u32, by: usize) -> usize {
        let mut held = [false; 3];
        held[by] = true;
        self.all.push(Fence {
            number,
            held,
            waits: BTreeSet::new(),
            status: 1,
            parts: 0,
            joins: vec![],
        });
        self.all.len() - 1
    }
    fn pending(&self, i: usize) -> bool {
        self.all[i].status == 1 || self.all[i].parts > 0
    }
    /// Somebody has it, or its parts do.
    fn there(&self, i: usize) -> bool {
        self.all[i].held.contains(&true) || self.all[i].parts > 0
    }
    /// Those that a processor has, by the order they were made in.
    fn pick(&self, n: usize, f: impl Fn(&Fence) -> bool) -> Option<usize> {
        let fit: Vec<_> = (0..self.all.len())
            .filter(|i| self.there(*i) && f(&self.all[*i]))
            .collect();
        (!fit.is_empty()).then(|| fit[n % fit.len()])
    }
    fn end(&mut self, by: usize, i: usize, status: u32) {
        self.all[i].status = status;
        self.over(by, i, status);
    }
    fn over(&mut self, by: usize, i: usize, given: u32) {
        let f = &mut self.all[i];
        for w in core::mem::take(&mut f.waits) {
            if w != by || by == 0 {
                self.told.push((CORES[w], f.number, f.status));
            }
        }
        // Firmware passes on what ended the last part, this side what the
        // fence itself ended with.
        let pass = if by == 0 { f.status } else { given };
        for j in core::mem::take(&mut f.joins) {
            let k = &mut self.all[j];
            k.parts -= 1;
            if k.status == 1 || (3..=64).contains(&pass) {
                k.status = pass;
            }
            if k.parts == 0 {
                self.over(by, j, pass);
            }
        }
    }
}

fn run(seed: u64, ops: Vec<Op>) -> Result<(), TestCaseError> {
    let region = Region::phone(seed);
    let mut t = Table::new(region.clone(), STRIDE).unwrap();
    t.start();
    let fw = CORES.map(|c| Firmware::new(&region, c));
    let mut a = Account::default();
    let mut mine: Vec<Option<Handle>> = vec![];
    for op in ops {
        match op {
            Op::Create(0) => {
                let h = t.create(0).unwrap();
                a.add(h.number(), 0);
                mine.push(Some(h));
            }
            Op::Create(by) => {
                a.add(fw[by].create(), by);
                mine.push(None);
            }
            Op::Import(by, n) => {
                let Some(i) = a.pick(n, |f| !f.held[by]) else {
                    continue;
                };
                a.all[i].held[by] = true;
                if by == 0 {
                    mine[i] = Some(t.import(a.all[i].number).unwrap());
                } else {
                    fw[by].import(a.all[i].number, true);
                }
            }
            Op::Release(by, n) => {
                let Some(i) = a.pick(n, |f| f.held[by]) else {
                    continue;
                };
                a.all[i].held[by] = false;
                if by == 0 {
                    t.release(mine[i].take().unwrap()).unwrap();
                } else {
                    fw[by].release(a.all[i].number);
                }
                // Gone without an end: joins it is part of never end.
                if !a.there(i) && a.pending(i) && !a.all[i].joins.is_empty() {
                    return Ok(());
                }
            }
            Op::Wait(by, n) => {
                let Some(i) = a.pick(n, |f| f.held[by]) else {
                    continue;
                };
                let pending = a.pending(i);
                if pending {
                    a.all[i].waits.insert(by);
                }
                if by == 0 {
                    let is = (!pending).then_some(a.all[i].status);
                    prop_assert_eq!(t.wait(mine[i].unwrap()), Ok(is));
                } else {
                    prop_assert_eq!(fw[by].wait(a.all[i].number), pending);
                }
            }
            Op::Signal(by, n, status) => {
                let Some(i) = a.pick(n, |f| f.held[by]) else {
                    continue;
                };
                let can = a.all[i].status == 1 && a.all[i].parts == 0;
                if by == 0 {
                    let is = match t.signal(mine[i].unwrap(), status) {
                        Ok(()) => true,
                        Err(Error::Invalid(Invalid::Signalled | Invalid::Joined)) => false,
                        Err(e) => panic!("{e:?}"),
                    };
                    prop_assert_eq!(is, can);
                } else {
                    prop_assert_eq!(fw[by].signal(a.all[i].number, status), can);
                }
                if can {
                    a.end(by, i, status);
                }
            }
            Op::Merge(x, y, z) => {
                let held = |f: &Fence| f.held[0] && f.joins.len() < 4;
                let mut parts: Vec<_> = [x, y, z].iter().filter_map(|n| a.pick(*n, held)).collect();
                parts.sort_unstable();
                parts.dedup();
                if parts.len() < 2 {
                    continue;
                }
                let handles: Vec<_> = parts.iter().map(|i| mine[*i].unwrap()).collect();
                let j = t.merge(&handles, 0).unwrap();
                let k = a.add(j.number(), 0);
                mine.push(Some(j));
                for p in parts {
                    if a.pending(p) {
                        a.all[p].joins.push(k);
                        a.all[k].parts += 1;
                    } else {
                        let s = a.all[p].status;
                        let f = &mut a.all[k];
                        if f.status == 1 || (3..=64).contains(&s) {
                            f.status = s;
                        }
                    }
                }
            }
            Op::Crash(by) => {
                region.crash(CORES[by]);
                t.recover(CORES[by], |_| ()).unwrap();
                // In the order of the entries, as the driver does.
                let mut theirs: Vec<_> = (0..a.all.len()).filter(|i| a.all[*i].held[by]).collect();
                theirs.sort_by_key(|i| a.all[*i].number as u16);
                for i in theirs {
                    a.all[i].held[by] = false;
                    a.all[i].waits.remove(&by);
                    if a.all[i].status == 1 && a.all[i].parts == 0 {
                        a.end(0, i, status::CRASHED);
                    }
                }
            }
        }
        let mut told = region.told();
        told.sort_unstable();
        a.told.sort_unstable();
        prop_assert_eq!(told, core::mem::take(&mut a.told));
        let mut there: Vec<_> = (0..a.all.len()).filter(|i| a.there(*i)).collect();
        there.sort_by_key(|i| a.all[*i].number as u16);
        let numbers: Vec<_> = there.iter().map(|i| a.all[*i].number as u16).collect();
        prop_assert_eq!(region.taken(), numbers);
        for i in there {
            if let Some(h) = mine[i] {
                let is = (!a.pending(i)).then_some(a.all[i].status);
                prop_assert_eq!(t.status(h), Ok(is));
            }
        }
        prop_assert_eq!(region.wrong(), Vec::<String>::new());
    }
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]
    #[test]
    fn anything_in_any_order(seed: u64, ops in prop::collection::vec(op(), 1..120)) {
        run(seed, ops)?;
    }

    /// The others write anything anywhere. Nothing panics or runs forever.
    #[test]
    fn a_region_of_rubbish(
        seed: u64,
        rubbish in prop::collection::vec((0..400usize, any::<u32>()), 1..60),
        numbers in prop::collection::vec(0x10_0000..0x10_0010u32, 1..30),
    ) {
        let region = Region::phone(seed);
        let mut t = Table::new(region.clone(), STRIDE).unwrap();
        t.start();
        let own: Vec<_> = (0..6).map(|_| t.create(0).unwrap()).collect();
        let _ = t.merge(&own[..3], 0);
        for (at, v) in rubbish {
            // Links that lead somewhere are worse than those that do not.
            let near = if v & 1 == 0 { v & 0x000f_000f } else { v };
            region.set_remote(if at < 4 { at * 4 } else { 520 + at * 4 }, near);
        }
        for n in numbers {
            let _ = t.create(0);
            if let Ok(h) = t.import(n) {
                let _ = (t.wait(h), t.link_hardware(h, 1, true), t.merge(&[h, own[0]], 0));
                let _ = (t.signal(h, 2), t.stand_in(Core::Soccp, h, 2), t.release(h));
            }
        }
        let _ = t.recover(Core::Icp, |_| ());
        prop_assert_eq!(region.wrong(), Vec::<String>::new());
    }
}
