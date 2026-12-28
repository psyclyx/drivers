//! Memory with a second reader that sees writes late and out of order.
use hw::{BusAddr, DmaBuffer};
use qcom_hw_fence::Shared;
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::rc::Rc;

#[derive(Debug)]
struct State {
    /// What the others see.
    seen: Vec<u8>,
    /// Written by this side and not yet ordered, oldest first.
    pending: Vec<(usize, u8)>,
    /// Decides which part of `pending` shows early, and how late this side
    /// sees what the others write.
    dice: u64,
    /// What this side may still see of bytes that others have changed since
    /// its last fence.
    stale: BTreeMap<usize, u8>,
    /// Read by this side since its last full fence.
    loaded: BTreeSet<usize>,
    /// Bytes that this side may write only in a certain state.
    rules: Vec<(Range<usize>, Rule)>,
    broken: Vec<String>,
}

/// What a write needs.
#[derive(Debug, Clone)]
pub enum Rule {
    /// The lock at this offset is this side's.
    Lock(usize),
    /// A full fence since these bytes were read.
    After(Range<usize>),
}

impl State {
    fn roll(&mut self) -> u64 {
        self.dice ^= self.dice << 13;
        self.dice ^= self.dice >> 7;
        self.dice ^= self.dice << 17;
        self.dice
    }
    fn own(&self, at: usize) -> u8 {
        let late = self.pending.iter().rev().find(|(o, _)| *o == at);
        late.map_or(self.seen[at], |(_, v)| *v)
    }
    fn flush(&mut self) {
        for (at, v) in core::mem::take(&mut self.pending) {
            self.seen[at] = v;
        }
        self.stale.clear();
        self.loaded.clear();
    }
    /// A write by this side: is it allowed?
    fn judge(&mut self, at: usize) {
        for (range, rule) in &self.rules {
            if !range.contains(&at) {
                continue;
            }
            let wrong = match rule {
                Rule::Lock(lock) => self.own(*lock) != 1,
                Rule::After(what) => self.loaded.range(what.clone()).next().is_some(),
            };
            if wrong {
                self.broken
                    .push(format!("a write at {at:#x} breaks {rule:?}"));
            }
        }
    }
    /// The word that is being looked at may arrive early, ahead of others.
    fn leak(&mut self, at: usize) {
        let mine = |o: usize| o / 4 == at / 4;
        if self.pending.iter().any(|p| mine(p.0)) && self.roll() & 1 == 0 {
            for i in 0..self.pending.len() {
                let (o, v) = self.pending[i];
                if mine(o) {
                    self.seen[o] = v;
                }
            }
            self.pending.retain(|p| !mine(p.0));
        }
    }
    fn word(&self, at: usize) -> u32 {
        u32::from_le_bytes(self.seen[at..at + 4].try_into().expect("four bytes"))
    }
}

/// Memory that two processors share. Clones are the same memory.
#[derive(Debug, Clone)]
pub struct Memory(Rc<RefCell<State>>);

/// Where it is. The kernel allocates it anywhere.
pub const BASE: BusAddr = BusAddr(0x8_8340_0000);

impl Memory {
    /// Full of rubbish, as pages are.
    #[must_use]
    pub fn new(len: usize, seed: u64) -> Self {
        Self(Rc::new(RefCell::new(State {
            seen: vec![0xa5; len],
            pending: vec![],
            dice: seed | 1,
            stale: BTreeMap::new(),
            loaded: BTreeSet::new(),
            rules: vec![],
            broken: vec![],
        })))
    }
    /// The word that the others see now, with this side's last write to it
    /// or without, as the dice say.
    #[must_use]
    pub fn remote(&self, at: usize) -> u32 {
        let mut s = self.0.borrow_mut();
        s.leak(at);
        s.word(at)
    }
    /// One of the others writes. Its own order is its own business.
    pub fn set_remote(&self, at: usize, value: u32) {
        let mut s = self.0.borrow_mut();
        for (i, v) in value.to_le_bytes().into_iter().enumerate() {
            let old = core::mem::replace(&mut s.seen[at + i], v);
            s.stale.entry(at + i).or_insert(old);
        }
    }
    /// From now on this side's writes have to follow these rules.
    pub fn rules(&self, rules: Vec<(Range<usize>, Rule)>) {
        self.0.borrow_mut().rules = rules;
    }
    /// The rules that were broken since the last look.
    #[must_use]
    pub fn broken(&self) -> Vec<String> {
        core::mem::take(&mut self.0.borrow_mut().broken)
    }
    /// The first byte in the range that this side has written and that the
    /// others cannot count on yet.
    #[must_use]
    pub fn unordered(&self, range: Range<usize>) -> Option<usize> {
        let s = self.0.borrow();
        let mut all = s.pending.iter().map(|p| p.0);
        all.find(|o| range.contains(o))
    }
    /// What this side has written is ordered, but not what it has read.
    pub fn order_writes(&self) {
        let mut s = self.0.borrow_mut();
        for (at, v) in core::mem::take(&mut s.pending) {
            s.seen[at] = v;
        }
    }
    /// What this side has read is ordered.
    pub fn order_reads(&self) {
        self.0.borrow_mut().stale.clear();
    }
    /// What this side has written is ordered.
    pub fn order(&self) {
        self.0.borrow_mut().flush();
    }
}

impl DmaBuffer for Memory {
    fn bus_addr(&self) -> BusAddr {
        BASE
    }
    fn len(&self) -> usize {
        self.0.borrow().seen.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        let mut s = self.0.borrow_mut();
        // A word is seen whole, and once new it stays new.
        for (i, d) in dst.iter_mut().enumerate() {
            let at = offset + i;
            if (i == 0 || at.is_multiple_of(4))
                && s.stale.contains_key(&(at / 4 * 4))
                && s.roll() & 1 == 0
            {
                for o in at / 4 * 4..at / 4 * 4 + 4 {
                    s.stale.remove(&o);
                }
            }
            let old = s.stale.get(&at).copied();
            let late = s.pending.iter().any(|p| p.0 == at);
            *d = old.filter(|_| !late).unwrap_or_else(|| s.own(at));
            s.loaded.insert(at);
        }
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        let mut s = self.0.borrow_mut();
        s.judge(offset);
        for (i, v) in src.iter().enumerate() {
            s.pending.push((offset + i, *v));
        }
    }
    /// Nobody listens while this much is cleared.
    fn zero(&mut self, offset: usize, len: usize) {
        let mut s = self.0.borrow_mut();
        s.flush();
        s.seen[offset..offset + len].fill(0);
    }
}

impl Shared for Memory {
    fn compare_exchange(&self, at: usize, current: u32, new: u32) -> u32 {
        let mut s = self.0.borrow_mut();
        s.flush();
        let old = s.word(at);
        if old == current {
            s.seen[at..at + 4].copy_from_slice(&new.to_le_bytes());
        }
        old
    }
}
