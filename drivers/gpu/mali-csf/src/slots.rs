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
//!
//! Between `Vacant` and `Vacant` a slot always has an owner, because until it
//! is cleared the hardware may still hold that owner's state.
//! [`Slots::held_by`] answers "might it?", [`Slots::acquire`] "is it usable?".

/// A slot as it was when handed out. Using one after the slot has changed
/// hands is refused, not misdirected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Slot {
    index: u8,
    generation: u32,
}

impl Slot {
    /// The hardware index.
    #[inline(always)]
    #[must_use]
    pub(crate) const fn index(self) -> u8 {
        self.index
    }
}

/// What the caller must do to have its owner in a slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Acquire {
    /// Already there and programmed.
    Hit(Slot),
    /// Reserved for the owner. Program it, then call [`Slots::programmed`].
    Vacant(Slot),
    /// Clear this one, call [`Slots::vacated`], and acquire again. Every slot
    /// is taken, or this one still holds the owner's old state.
    Evict(Slot),
    /// Every slot is pinned, or the owner's own was retired and is still
    /// pinned. Try again when a pin is gone.
    Busy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum State {
    Vacant,
    Claimed,
    Live,
    Retiring,
}

#[derive(Debug, Clone, Copy)]
struct Entry {
    state: State,
    owner: u64,
    pins: u32,
    generation: u32,
    used: u64,
}

/// Up to `N` slots, of which the hardware has those in a mask.
#[derive(Debug, Clone)]
pub(crate) struct Slots<const N: usize> {
    entries: [Entry; N],
    present: u32,
    clock: u64,
}

impl<const N: usize> Slots<N> {
    /// Every slot in `present` vacant. Bits at or above `N` are ignored.
    #[must_use]
    pub(crate) const fn new(present: u32) -> Self {
        const { assert!(N > 0 && N <= 32) };
        Self {
            entries: [Entry {
                state: State::Vacant,
                owner: 0,
                pins: 0,
                generation: 0,
                used: 0,
            }; N],
            present: present & (u32::MAX >> (32 - N as u32)),
            clock: 0,
        }
    }

    /// How many slots there are.
    #[must_use]
    pub(crate) const fn count(&self) -> u32 {
        self.present.count_ones()
    }

    fn slot(&self, index: usize) -> Slot {
        Slot {
            index: index as u8,
            generation: self.entries[index].generation,
        }
    }

    fn find(&self, want: impl Fn(&Entry) -> bool) -> Option<usize> {
        (0..N).find(|&i| self.present & (1 << i) != 0 && want(&self.entries[i]))
    }

    fn entry(&mut self, slot: Slot) -> Option<&mut Entry> {
        self.entries
            .get_mut(usize::from(slot.index))
            .filter(|e| e.generation == slot.generation)
    }

    /// Find `owner` a slot. An interrupted clear comes first, because until
    /// it is finished that slot serves nobody. A pinned slot is never
    /// offered, whatever its state.
    ///
    /// An owner whose slot was retired gets no other one before that is
    /// cleared: [`held_by`](Self::held_by) could name only one of the two.
    ///
    /// linux: `panthor_vm_active()`, where a space keeps its `as.id`
    /// through a fault
    pub(crate) fn acquire(&mut self, owner: u64) -> Acquire {
        let mine = |s: State| move |e: &Entry| e.state == s && e.owner == owner;
        if let Some(i) = self.find(mine(State::Live)) {
            return Acquire::Hit(self.slot(i));
        }
        if let Some(i) = self.find(mine(State::Claimed)) {
            return Acquire::Vacant(self.slot(i));
        }
        if let Some(i) = self.find(mine(State::Retiring)) {
            return if self.entries[i].pins == 0 {
                Acquire::Evict(self.slot(i))
            } else {
                Acquire::Busy
            };
        }
        if let Some(i) = self.find(|e| e.state == State::Vacant) {
            let e = &mut self.entries[i];
            (e.state, e.owner, e.pins) = (State::Claimed, owner, 0);
            return Acquire::Vacant(self.slot(i));
        }
        // A claim someone else abandoned may be half programmed: clear it.
        let idle = self
            .find(|e| e.state == State::Retiring && e.pins == 0)
            .or_else(|| self.find(|e| e.state == State::Claimed))
            .or_else(|| {
                (0..N)
                    .filter(|&i| {
                        let e = &self.entries[i];
                        self.present & (1 << i) != 0 && e.state == State::Live && e.pins == 0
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
    pub(crate) fn programmed(&mut self, slot: Slot) -> bool {
        self.clock += 1;
        let now = self.clock;
        match self.entry(slot) {
            Some(e) if e.state == State::Claimed => {
                (e.state, e.used) = (State::Live, now);
                true
            }
            _ => false,
        }
    }

    /// Keep `slot` from being evicted, once per call.
    #[must_use]
    pub(crate) fn pin(&mut self, slot: Slot) -> bool {
        match self.entry(slot) {
            Some(e) if e.state == State::Live => {
                e.pins += 1;
                true
            }
            _ => false,
        }
    }

    /// Undo one [`pin`](Self::pin). The last one makes the slot the most
    /// recently used.
    #[must_use]
    pub(crate) fn unpin(&mut self, slot: Slot) -> bool {
        self.clock += 1;
        let now = self.clock;
        match self.entry(slot) {
            Some(e) if e.pins > 0 => {
                e.pins -= 1;
                e.used = now;
                true
            }
            _ => false,
        }
    }

    /// Take `slot` from its owner. It must be cleared next. While it is
    /// pinned it cannot be [`vacated`](Self::vacated).
    #[must_use]
    pub(crate) fn retire(&mut self, slot: Slot) -> bool {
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
    pub(crate) fn vacated(&mut self, slot: Slot) -> bool {
        match self.entry(slot) {
            Some(e) if e.state == State::Retiring && e.pins == 0 => {
                e.state = State::Vacant;
                e.generation = e.generation.wrapping_add(1);
                true
            }
            _ => false,
        }
    }

    /// A device reset cleared every slot at once, and stopped whoever
    /// pinned them.
    pub(crate) fn reset(&mut self) {
        for e in &mut self.entries {
            (e.state, e.pins) = (State::Vacant, 0);
            e.generation = e.generation.wrapping_add(1);
        }
    }

    /// The programmed slot of `owner`.
    #[cfg(any(test, kani))]
    #[must_use]
    pub(crate) fn lookup(&self, owner: u64) -> Option<Slot> {
        self.find(|e| e.state == State::Live && e.owner == owner)
            .map(|i| self.slot(i))
    }

    /// The slot in which the hardware may hold anything of `owner`:
    /// programmed, half programmed or half cleared.
    #[must_use]
    pub(crate) fn held_by(&self, owner: u64) -> Option<Slot> {
        self.find(|e| e.state != State::Vacant && e.owner == owner)
            .map(|i| self.slot(i))
    }

    /// How often `slot` is pinned.
    #[must_use]
    pub(crate) fn pins(&self, slot: Slot) -> u32 {
        match self.entries.get(usize::from(slot.index)) {
            Some(e) if e.generation == slot.generation => e.pins,
            _ => 0,
        }
    }

    /// Who hardware slot `index` is programmed for.
    #[must_use]
    pub(crate) fn owner(&self, index: u8) -> Option<(u64, Slot)> {
        let i = usize::from(index);
        let e = self.entries.get(i)?;
        (e.state == State::Live).then(|| (e.owner, self.slot(i)))
    }
}

#[cfg(kani)]
impl Slots<2> {
    /// Two present slots with anything in them. The clock is
    /// not at the end of its 2^64 steps.
    pub(crate) fn any() -> Self {
        let entry = || Entry {
            state: match kani::any() {
                0u8 => State::Vacant,
                1 => State::Claimed,
                2 => State::Live,
                _ => State::Retiring,
            },
            owner: kani::any(),
            pins: kani::any(),
            generation: kani::any(),
            used: kani::any(),
        };
        let clock = kani::any();
        kani::assume(clock < u64::MAX - 8);
        Self {
            entries: [entry(), entry()],
            present: 0b11,
            clock,
        }
    }

    /// What holds between the steps of a caller that evicts only what
    /// [`Self::acquire`] offers and has pinned nothing but `pinned`, once:
    /// no owner has two slots, and a slot is cleared only while the other one
    /// is taken.
    pub(crate) fn valid(&self, pinned: Option<Slot>) -> bool {
        use State::{Live, Retiring, Vacant};
        let [a, b] = &self.entries;
        let pins = |i: usize| u32::from(pinned == Some(self.slot(i)));
        let live = |e: &Entry| e.pins == 0 || e.state == Live;
        let clears = |e: &Entry, other: &Entry| {
            e.state != Retiring || !matches!(other.state, Vacant | Retiring)
        };
        self.one_each()
            && (a.pins, b.pins) == (pins(0), pins(1))
            && live(a)
            && live(b)
            && clears(a, b)
            && clears(b, a)
    }

    /// No owner has two slots.
    pub(crate) fn one_each(&self) -> bool {
        let [a, b] = &self.entries;
        a.state == State::Vacant || b.state == State::Vacant || a.owner != b.owner
    }

    /// What holds between any steps of any caller: no owner has two slots,
    /// and only a slot that was programmed is pinned.
    pub(crate) fn sound(&self) -> bool {
        let [a, b] = &self.entries;
        let pins = |e: &Entry| e.pins == 0 || matches!(e.state, State::Live | State::Retiring);
        self.one_each() && pins(a) && pins(b)
    }

    /// Is no slot without a pin?
    pub(crate) fn all_pinned(&self) -> bool {
        self.entries[0].pins > 0 && self.entries[1].pins > 0
    }

    /// State, owner and pins of a slot, if `slot` is current.
    pub(crate) fn seen(&self, slot: Slot) -> Option<(State, u64, u32)> {
        let e = &self.entries[usize::from(slot.index)];
        (e.generation == slot.generation).then_some((e.state, e.owner, e.pins))
    }

    /// Is the slot at `index` as it was in `old`?
    pub(crate) fn same(&self, old: &Self, index: u8) -> bool {
        let e = |s: &Self| {
            let e = s.entries[usize::from(index)];
            (e.state, e.owner, e.pins, e.generation, e.used)
        };
        e(self) == e(old)
    }
}

#[cfg(kani)]
impl Slot {
    /// One of two slots, now or from any time before.
    pub(crate) fn any() -> Self {
        let index = kani::any();
        kani::assume(index < 2);
        Self {
            index,
            generation: kani::any(),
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
        // Programming never finished: not a hit, but the hardware may hold it.
        assert_eq!(s.acquire(7), Acquire::Vacant(a));
        assert_eq!((s.lookup(7), s.held_by(7)), (None, Some(a)));
        // Somebody else must clear the half-programmed slot first.
        assert_eq!(s.acquire(8), Acquire::Evict(a));
        assert!(!s.programmed(a));
        assert_eq!(s.held_by(7), Some(a));
        assert_eq!(s.acquire(7), Acquire::Evict(a));
        assert!(s.vacated(a) && !s.vacated(a) && !s.retire(a));
        assert_eq!(s.held_by(7), None);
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

    /// A slot taken from its owner by a fault still serves whoever runs
    /// through it. Giving it away then would hand them another's memory.
    #[test]
    fn a_retired_slot_waits_for_its_pins() {
        let mut s = Slots::<1>::new(1);
        let Acquire::Vacant(a) = s.acquire(1) else {
            panic!()
        };
        assert!(s.programmed(a) && s.pin(a) && s.retire(a));
        assert_eq!(s.acquire(2), Acquire::Busy);
        assert!(!s.vacated(a) && !s.pin(a));
        assert!(s.unpin(a));
        assert_eq!(s.acquire(2), Acquire::Evict(a));
        assert!(s.vacated(a));
    }

    proptest! {
        /// Against a list of who is in which slot and how far along. The list
        /// says who gets what: an owner has one slot, and gets that one or
        /// none until it is cleared. Others get an empty slot, then one that
        /// nobody has pinned. Pinned slots stay, and whatever the hardware
        /// may hold is found by its owner.
        #[test]
        fn agrees_with_a_list(ops in prop::collection::vec((0u8..7, 0u64..7), 1..200)) {
            #[derive(Clone, Copy, PartialEq, Debug)]
            enum Is { Claimed, Programmed, Leaving }
            const PRESENT: [usize; 3] = [1, 2, 4];
            let mut s = Slots::<5>::new(0b1_0110);
            // Hardware contents by index, and pins.
            let mut hw = [None::<(u64, Is)>; 5];
            let mut pins = [0u32; 5];
            let mut slots = [None::<Slot>; 5];
            for (op, owner) in ops {
                match op {
                    0..=2 => {
                        let mine = PRESENT.into_iter().find(|&i| hw[i].is_some_and(|h| h.0 == owner));
                        let how = mine.and_then(|i| hw[i]).map(|h| h.1);
                        let empty = PRESENT.into_iter().any(|i| hw[i].is_none());
                        match s.acquire(owner) {
                            Acquire::Hit(x) => {
                                prop_assert_eq!(mine, Some(x.index() as usize));
                                prop_assert_eq!(how, Some(Is::Programmed));
                            }
                            Acquire::Vacant(x) => {
                                let i = x.index() as usize;
                                // An interrupted attempt left our own state at most.
                                if let Some(m) = mine {
                                    prop_assert_eq!((m, how), (i, Some(Is::Claimed)));
                                } else {
                                    prop_assert_eq!(hw[i], None);
                                }
                                hw[i] = Some((owner, Is::Claimed));
                                slots[i] = Some(x);
                                if op != 2 {
                                    prop_assert!(s.programmed(x));
                                    hw[i] = Some((owner, Is::Programmed));
                                }
                            }
                            Acquire::Evict(x) => {
                                let i = x.index() as usize;
                                prop_assert_eq!(pins[i], 0);
                                if let Some(m) = mine {
                                    prop_assert_eq!((m, how), (i, Some(Is::Leaving)));
                                } else {
                                    prop_assert!(!empty);
                                }
                                hw[i] = hw[i].map(|h| (h.0, Is::Leaving));
                                if op != 2 {
                                    hw[i] = None;
                                    prop_assert!(s.vacated(x));
                                }
                            }
                            Acquire::Busy => match mine {
                                Some(m) => prop_assert!(how == Some(Is::Leaving) && pins[m] > 0),
                                None => prop_assert!(PRESENT.into_iter().all(|i| pins[i] > 0)),
                            },
                        }
                    }
                    3 => if let Some(x) = s.lookup(owner) {
                        prop_assert!(s.pin(x));
                        pins[x.index() as usize] += 1;
                    },
                    4 => if let Some(x) = s.lookup(owner) {
                        prop_assert!(s.retire(x));
                        hw[x.index() as usize] = Some((owner, Is::Leaving));
                    },
                    _ => for i in 0..5 {
                        if let Some(x) = slots[i].filter(|_| hw[i].is_some_and(|h| h.0 == owner)) {
                            prop_assert_eq!(s.unpin(x), pins[i] > 0);
                            pins[i] = pins[i].saturating_sub(1);
                        }
                    },
                }
                for i in 0..5u8 {
                    let programmed = hw[i as usize].filter(|h| h.1 == Is::Programmed);
                    prop_assert_eq!(s.owner(i).map(|o| o.0), programmed.map(|h| h.0));
                }
                for o in 0..7 {
                    let mut held = (0..5u8).filter(|&i| hw[i as usize].is_some_and(|h| h.0 == o));
                    prop_assert_eq!(s.held_by(o).map(Slot::index), held.next());
                    prop_assert_eq!(held.next(), None);
                }
            }
        }
    }
}
