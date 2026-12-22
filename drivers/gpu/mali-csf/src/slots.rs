//! Who holds which of a few hardware slots, least recently used first out.
//!
//! Pure bookkeeping, with nothing about Mali in it: a slot is an index and an
//! owner is a number the caller picks. Programming and clearing the hardware
//! takes time and can be interrupted, so both are states here. An interrupted
//! step leaves a slot that the next [`Slots::acquire`] offers again, never one
//! that looks usable.
//!
//! ```text
//! Vacant --acquire--> Claimed --programmed--> Live --acquire/retire--> Retiring
//!    ^                   |                                                 |
//!    |                   +------------------ retire ---------------------->|
//!    +---------------------------- vacated --------------------------------+
//! ```

/// A slot as it was when handed out. Using one after the slot has changed
/// hands is refused, not misdirected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Slot {
    index: u8,
    generation: u32,
}

impl Slot {
    /// The hardware index.
    #[inline(always)]
    #[must_use]
    pub const fn index(self) -> u8 {
        self.index
    }
}

/// What the caller must do to have its owner in a slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Acquire {
    /// Already there and programmed.
    Hit(Slot),
    /// Reserved for the owner. Program it, then call [`Slots::programmed`].
    Vacant(Slot),
    /// Every slot is taken. Clear this one, call [`Slots::vacated`], and
    /// acquire again.
    Evict(Slot),
    /// Every slot is pinned.
    Busy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Vacant,
    Claimed { owner: u64 },
    Live { owner: u64, pins: u32 },
    Retiring,
}

#[derive(Debug, Clone, Copy)]
struct Entry {
    state: State,
    generation: u32,
    used: u64,
}

/// Up to `N` slots, of which the hardware has those in a mask.
#[derive(Debug, Clone)]
pub struct Slots<const N: usize> {
    entries: [Entry; N],
    present: u32,
    clock: u64,
}

impl<const N: usize> Slots<N> {
    /// Every slot in `present` vacant. Bits at or above `N` are ignored.
    #[must_use]
    pub const fn new(present: u32) -> Self {
        const { assert!(N > 0 && N <= 32) };
        Self {
            entries: [Entry {
                state: State::Vacant,
                generation: 0,
                used: 0,
            }; N],
            present: present & (u32::MAX >> (32 - N as u32)),
            clock: 0,
        }
    }

    /// How many slots there are.
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.present.count_ones()
    }

    fn slot(&self, index: usize) -> Slot {
        Slot {
            index: index as u8,
            generation: self.entries[index].generation,
        }
    }

    fn find(&self, want: impl Fn(&State) -> bool) -> Option<usize> {
        (0..N).find(|&i| self.present & (1 << i) != 0 && want(&self.entries[i].state))
    }

    fn entry(&mut self, slot: Slot) -> Option<&mut Entry> {
        self.entries
            .get_mut(usize::from(slot.index))
            .filter(|e| e.generation == slot.generation)
    }

    /// Find `owner` a slot. An interrupted clear comes first, because until
    /// it is finished that slot serves nobody.
    pub fn acquire(&mut self, owner: u64) -> Acquire {
        if let Some(i) = self.find(|s| matches!(*s, State::Live { owner: o, .. } if o == owner)) {
            return Acquire::Hit(self.slot(i));
        }
        if let Some(i) = self.find(|s| *s == State::Claimed { owner }) {
            return Acquire::Vacant(self.slot(i));
        }
        if let Some(i) = self.find(|s| *s == State::Vacant) {
            self.entries[i].state = State::Claimed { owner };
            return Acquire::Vacant(self.slot(i));
        }
        // A claim someone else abandoned may be half programmed: clear it.
        let idle = self
            .find(|s| *s == State::Retiring)
            .or_else(|| self.find(|s| matches!(s, State::Claimed { .. })))
            .or_else(|| {
                (0..N)
                    .filter(|&i| {
                        self.present & (1 << i) != 0
                            && matches!(self.entries[i].state, State::Live { pins: 0, .. })
                    })
                    .min_by_key(|&i| self.entries[i].used)
            });
        match idle {
            Some(i) => {
                self.entries[i].state = State::Retiring;
                Acquire::Evict(self.slot(i))
            }
            None => Acquire::Busy,
        }
    }

    /// The hardware now holds what `slot` was reserved for.
    #[must_use]
    pub fn programmed(&mut self, slot: Slot) -> bool {
        self.clock += 1;
        let now = self.clock;
        match self.entry(slot) {
            Some(e) => match e.state {
                State::Claimed { owner } => {
                    e.state = State::Live { owner, pins: 0 };
                    e.used = now;
                    true
                }
                _ => false,
            },
            None => false,
        }
    }

    /// Keep `slot` from being evicted, once per call.
    #[must_use]
    pub fn pin(&mut self, slot: Slot) -> bool {
        match self.entry(slot).map(|e| &mut e.state) {
            Some(State::Live { pins, .. }) => {
                *pins += 1;
                true
            }
            _ => false,
        }
    }

    /// Undo one [`pin`](Self::pin). The last one makes the slot the most
    /// recently used.
    #[must_use]
    pub fn unpin(&mut self, slot: Slot) -> bool {
        self.clock += 1;
        let now = self.clock;
        match self.entry(slot) {
            Some(Entry {
                state: State::Live { pins, .. },
                used,
                ..
            }) if *pins > 0 => {
                *pins -= 1;
                *used = now;
                true
            }
            _ => false,
        }
    }

    /// Take `slot` from its owner, pinned or not. It must be cleared next.
    #[must_use]
    pub fn retire(&mut self, slot: Slot) -> bool {
        match self.entry(slot) {
            Some(e) if e.state != State::Vacant => {
                e.state = State::Retiring;
                true
            }
            _ => false,
        }
    }

    /// The hardware no longer holds anything in `slot`. Every copy of it
    /// goes stale.
    #[must_use]
    pub fn vacated(&mut self, slot: Slot) -> bool {
        match self.entry(slot) {
            Some(e) if e.state == State::Retiring => {
                e.state = State::Vacant;
                e.generation = e.generation.wrapping_add(1);
                true
            }
            _ => false,
        }
    }

    /// A device reset cleared every slot at once.
    pub fn reset(&mut self) {
        for e in &mut self.entries {
            e.state = State::Vacant;
            e.generation = e.generation.wrapping_add(1);
        }
    }

    /// The programmed slot of `owner`.
    #[must_use]
    pub fn lookup(&self, owner: u64) -> Option<Slot> {
        self.find(|s| matches!(*s, State::Live { owner: o, .. } if o == owner))
            .map(|i| self.slot(i))
    }

    /// Who hardware slot `index` is programmed for.
    #[must_use]
    pub fn owner(&self, index: u8) -> Option<(u64, Slot)> {
        let i = usize::from(index);
        match self.entries.get(i)?.state {
            State::Live { owner, .. } => Some((owner, self.slot(i))),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn an_interrupted_step_is_offered_again() {
        let mut s = Slots::<4>::new(0b0010);
        let Acquire::Vacant(a) = s.acquire(7) else {
            panic!()
        };
        // Programming never finished: not a hit.
        assert_eq!(s.acquire(7), Acquire::Vacant(a));
        // Somebody else must clear the half-programmed slot first.
        assert_eq!(s.acquire(8), Acquire::Evict(a));
        assert!(!s.programmed(a));
        assert_eq!(s.acquire(7), Acquire::Evict(a));
        assert!(s.vacated(a) && !s.vacated(a) && !s.retire(a));
        assert!(matches!(s.acquire(8), Acquire::Vacant(b) if b != a && b.index() == 1));
    }

    #[test]
    fn pins_hold_and_the_oldest_goes_first() {
        let mut s = Slots::<3>::new(0b110);
        for o in [1, 2] {
            let Acquire::Vacant(x) = s.acquire(o) else {
                panic!()
            };
            assert!(s.programmed(x) && s.pin(x));
        }
        assert_eq!(s.acquire(3), Acquire::Busy);
        let (one, two) = (s.lookup(1).unwrap(), s.lookup(2).unwrap());
        assert!(s.unpin(two) && s.unpin(one) && !s.unpin(one));
        assert_eq!(s.acquire(3), Acquire::Evict(two));
        assert_eq!(s.lookup(2), None);
    }

    proptest! {
        /// Against a list: no two owners share a slot, a hit is always the
        /// last thing programmed there, and pinned slots stay.
        #[test]
        fn agrees_with_a_list(ops in prop::collection::vec((0u8..6, 0u64..7), 1..200)) {
            let mut s = Slots::<5>::new(0b1_0110);
            // Hardware contents by index, and (owner, pins).
            let mut hw = [None::<u64>; 5];
            let mut pins = [0u32; 5];
            for (op, owner) in ops {
                match op {
                    0..=2 => match s.acquire(owner) {
                        Acquire::Hit(x) => prop_assert_eq!(hw[x.index() as usize], Some(owner)),
                        Acquire::Vacant(x) => {
                            prop_assert_eq!(hw[x.index() as usize], None);
                            if op != 2 {
                                hw[x.index() as usize] = Some(owner);
                                prop_assert!(s.programmed(x));
                            }
                        }
                        Acquire::Evict(x) => {
                            let i = x.index() as usize;
                            prop_assert_eq!(pins[i], 0);
                            hw[i] = None;
                            if op != 2 { prop_assert!(s.vacated(x)); }
                        }
                        Acquire::Busy => {
                            for i in [1, 2, 4] { prop_assert!(pins[i] > 0); }
                        }
                    },
                    3 => if let Some(x) = s.lookup(owner) {
                        prop_assert!(s.pin(x));
                        pins[x.index() as usize] += 1;
                    },
                    _ => if let Some(x) = s.lookup(owner) {
                        let p = &mut pins[x.index() as usize];
                        prop_assert_eq!(s.unpin(x), *p > 0);
                        *p = p.saturating_sub(1);
                    },
                }
                let mut seen = std::collections::BTreeSet::new();
                for i in 0..5u8 {
                    if let Some((o, _)) = s.owner(i) {
                        prop_assert!(seen.insert(o));
                        prop_assert_eq!(hw[i as usize], Some(o));
                    }
                }
            }
        }
    }
}
