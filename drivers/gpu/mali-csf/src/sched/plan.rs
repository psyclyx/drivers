//! Which groups get the slots: a pure function from what is known about each
//! group to what each slot should do.
//!
//! Classes are strict: a lower one runs in what the higher ones leave. Within
//! a class groups take turns. [`Candidate::turn`] orders them, and
//! [`Plan::rotated`] tells the caller who goes to the back: the first of each
//! class, behind those still waiting. Everyone else moves up by one, so each
//! of `n` groups is first within `n` rotations. Being first matters as much as
//! having a slot: the firmware serves slots by priority, and a group that is
//! always second can go without shader cores.
//!
//! linux: `tick_work()`, `tick_ctx_pick_groups_from_list()`,
//! `tick_ctx_apply()`

/// How urgent a group is. linux: `enum panthor_csg_priority`
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Class {
    /// Runs when nothing else wants to.
    Low,
    /// The default.
    Medium,
    /// Ahead of the default.
    High,
    /// Takes a slot at once instead of at the next rotation.
    Realtime,
}

/// The highest slot priority. Slots hold distinct ones: equal priorities can
/// deadlock the firmware. linux: `MAX_CSG_PRIO`
pub(crate) const MAX_PRIORITY: u8 = 15;

/// What the planner needs to know about a group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Candidate {
    /// Its class.
    pub class: Class,
    /// Its address space. Groups of one space share an MMU slot.
    pub space: u64,
    /// The slot it is on, and that slot's priority.
    pub on: Option<(u8, u8)>,
    /// Every queue empty or blocked?
    pub idle: bool,
    /// May it run? A group that faulted or is going away may not.
    pub usable: bool,
    /// Its place among its class. Lower goes first.
    pub turn: u64,
}

/// What to do with one slot before anything new starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Before {
    /// Leave it.
    Keep,
    /// Save the group and free the slot.
    Suspend,
    /// End the group and free the slot.
    Terminate,
    /// Give the group this priority.
    Priority(u8),
}

/// A group to put on a slot afterwards.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Start {
    /// Index among the candidates.
    pub candidate: usize,
    /// The priority it runs at.
    pub priority: u8,
}

/// The decision, in the two rounds it must be carried out in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Plan<const N: usize> {
    /// First round, by slot.
    pub before: [Before; N],
    /// Second round, by slot, once the first has been acknowledged.
    pub start: [Option<Start>; N],
    /// Every group on a slot afterwards, highest priority first.
    pub order: [Option<usize>; N],
    /// Someone is waiting for a turn, on a slot or off: look again after
    /// the period.
    pub contended: bool,
    /// Nothing on a slot has work.
    pub all_idle: bool,
}

/// Decide for the first `slots` of `N` slots, with `spaces` MMU slots to
/// share. `rotate` is a turn of the clock; without it only real-time groups
/// may push others out.
#[must_use]
pub(crate) fn plan<const N: usize>(
    groups: &[Candidate],
    slots: u8,
    spaces: usize,
    rotate: bool,
) -> Plan<N> {
    const { assert!(N > 0 && N <= MAX_PRIORITY as usize + 1) };
    let slots = usize::from(slots).min(N);
    // Lowest first. A busy group beats an idle one; between rotations a
    // group that is on beats one that is not, unless that one is real-time.
    // An idle group keeps its slot if it can, because moving it costs.
    let rank = |i: usize| {
        let g = &groups[i];
        let waits = !rotate && g.on.is_none() && g.class != Class::Realtime;
        let moves = g.idle && g.on.is_none();
        (g.idle, waits, core::cmp::Reverse(g.class), moves, g.turn, i)
    };
    let mut chosen = [None::<usize>; N];
    let mut count = 0;
    let mut last = None;
    while count < slots {
        let next = (0..groups.len())
            .filter(|&i| groups[i].usable && last.is_none_or(|l| rank(i) > l))
            .min_by_key(|&i| rank(i));
        let Some(i) = next else { break };
        last = Some(rank(i));
        let mine = &chosen[..count];
        let new_space = !mine
            .iter()
            .flatten()
            .any(|&c| groups[c].space == groups[i].space);
        let used = (0..count)
            .filter(|&k| {
                let space = mine[k].map(|c| groups[c].space);
                !mine[..k]
                    .iter()
                    .any(|&e| e.map(|c| groups[c].space) == space)
            })
            .count();
        if new_space && used == spaces {
            continue;
        }
        chosen[count] = Some(i);
        count += 1;
    }

    // Slot priority follows the class, whatever order they were picked in.
    let mut order = chosen;
    order[..count].sort_unstable_by_key(|c| {
        c.map(|i| {
            (
                core::cmp::Reverse(groups[i].class),
                groups[i].idle,
                groups[i].turn,
                i,
            )
        })
    });

    let mut out = Plan {
        before: [Before::Keep; N],
        start: [None; N],
        order,
        contended: false,
        all_idle: order.iter().flatten().all(|&i| groups[i].idle),
    };
    let mut free = u32::MAX >> (32 - slots.max(1) as u32);
    for (i, g) in groups.iter().enumerate() {
        let Some((slot, _)) = g.on else { continue };
        if order.contains(&Some(i)) {
            free &= !(1 << slot);
        } else {
            out.before[usize::from(slot)] = if g.usable {
                Before::Suspend
            } else {
                Before::Terminate
            };
        }
    }
    let priorities = priorities::<N>(groups, &order[..count]);
    for (&c, priority) in order.iter().zip(priorities) {
        let Some(i) = c else { break };
        match groups[i].on {
            Some((_, now)) if now == priority => {}
            Some((slot, _)) => out.before[usize::from(slot)] = Before::Priority(priority),
            None => {
                let slot = free.trailing_zeros();
                free &= free - 1;
                out.start[slot as usize] = Some(Start {
                    candidate: i,
                    priority,
                });
            }
        }
    }
    let busy = |i: usize| groups[i].usable && !groups[i].idle;
    out.contended = (0..groups.len()).any(|i| {
        busy(i)
            && (!order.contains(&Some(i))
                || (0..i).any(|k| busy(k) && groups[k].class == groups[i].class))
    });
    out
}

/// Priorities for the groups in `order`, highest first.
///
/// Changes take effect slot by slot, so a value that another group still has
/// is avoided: two groups would share it for a moment. A group keeps the one
/// it has if the others fit around it, which spares a request. Both work as
/// long as at most half the values are taken, which is true of every chip up
/// to 8 slots. Beyond that this is what Linux does, sharing for a moment.
pub(crate) fn priorities<const N: usize>(groups: &[Candidate], order: &[Option<usize>]) -> [u8; N] {
    let mut out: [u8; N] = core::array::from_fn(|rank| MAX_PRIORITY.saturating_sub(rank as u8));
    let taken = groups.iter().filter_map(|g| g.on);
    let mut free = taken.fold(u16::MAX, |f, (_, p)| f & !(1 << p));
    if (free.count_ones() as usize) < order.len() {
        return out;
    }
    for (rank, c) in order.iter().enumerate() {
        let after = order.len() - rank - 1;
        let fits = |p: u8, free: u16| (free & ((1 << p) - 1)).count_ones() as usize >= after;
        let above = if rank == 0 { 16 } else { out[rank - 1] };
        let own = c.and_then(|i| groups[i].on).map(|(_, p)| p);
        out[rank] = match own.filter(|&p| p < above && fits(p, free)) {
            Some(p) => p,
            None => 15 - free.leading_zeros() as u8,
        };
        // Everything below only.
        free &= (1 << out[rank]) - 1;
    }
    out
}

impl<const N: usize> Plan<N> {
    /// The groups that go to the back of their class, and their new
    /// [`Candidate::turn`], given the next unused number. Uses at most one
    /// number per class.
    pub(crate) fn rotated<'a>(
        &'a self,
        groups: &'a [Candidate],
        next: u64,
    ) -> impl Iterator<Item = (usize, u64)> + 'a {
        (0..N)
            .filter_map(move |k| {
                let i = self.order[k]?;
                let first = !self.order[..k]
                    .iter()
                    .flatten()
                    .any(|&c| groups[c].class == groups[i].class);
                first.then_some(i)
            })
            .zip(next..)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::{collections::BTreeSet, vec, vec::Vec};

    const G: Candidate = Candidate {
        class: Class::Medium,
        space: 0,
        on: None,
        idle: false,
        usable: true,
        turn: 0,
    };

    /// Carry a plan out on the plain data.
    fn apply<const N: usize>(g: &mut [Candidate], p: &Plan<N>) {
        let old: Vec<_> = g.iter().map(|c| c.on).collect();
        for (i, c) in g.iter_mut().enumerate() {
            if let Some((s, _)) = c.on {
                if let Before::Priority(v) = p.before[s as usize] {
                    // Whatever the order in which the changes take effect.
                    let mut others = old.iter().enumerate().filter(|(k, _)| *k != i);
                    assert!(others.all(|(_, o)| o.is_none_or(|(_, q)| q != v)));
                }
                match p.before[s as usize] {
                    Before::Suspend | Before::Terminate => c.on = None,
                    Before::Priority(v) => c.on = Some((s, v)),
                    Before::Keep => {}
                }
            }
        }
        for (s, st) in p.start.iter().enumerate() {
            if let Some(st) = st {
                assert!(g.iter().all(|c| c.on.is_none_or(|(o, _)| o as usize != s)));
                assert!(g[st.candidate].on.is_none());
                g[st.candidate].on = Some((s as u8, st.priority));
            }
        }
    }

    #[test]
    fn realtime_pushes_in_between_rotations_and_others_wait() {
        let mut g = vec![
            Candidate {
                on: Some((0, 15)),
                ..G
            },
            Candidate {
                on: Some((1, 14)),
                turn: 1,
                ..G
            },
            Candidate {
                class: Class::High,
                ..G
            },
        ];
        let p = plan::<2>(&g, 2, 4, false);
        assert_eq!(
            (p.before, p.start, p.contended),
            ([Before::Keep; 2], [None; 2], true)
        );
        g[2].class = Class::Realtime;
        let p = plan::<2>(&g, 2, 4, false);
        assert_eq!(p.before, [Before::Priority(12), Before::Suspend]);
        assert_eq!(
            p.start[1],
            Some(Start {
                candidate: 2,
                priority: 13
            })
        );
    }

    /// The usual rotation, the first to the back, is one request.
    #[test]
    fn a_rotation_moves_one_group() {
        let on = |slot, priority, turn| Candidate {
            on: Some((slot, priority)),
            turn,
            ..G
        };
        let g = [on(0, 15, 9), on(1, 14, 1), on(2, 13, 2)];
        let p = plan::<4>(&g, 4, 4, true);
        let want = [
            Before::Priority(12),
            Before::Keep,
            Before::Keep,
            Before::Keep,
        ];
        assert_eq!(p.before, want);
    }

    #[test]
    fn an_unusable_group_is_ended_not_saved() {
        let g = [Candidate {
            on: Some((1, 15)),
            usable: false,
            ..G
        }];
        let p = plan::<4>(&g, 4, 4, false);
        assert_eq!(p.before[1], Before::Terminate);
        assert!(p.all_idle && !p.contended);
    }

    fn group() -> impl Strategy<Value = Candidate> {
        (0u8..4, 0u64..5, any::<bool>(), prop::bool::weighted(0.9)).prop_map(
            |(class, space, idle, usable)| Candidate {
                class: [Class::Low, Class::Medium, Class::High, Class::Realtime][class as usize],
                space,
                idle,
                usable,
                ..G
            },
        )
    }

    proptest! {
        #[test]
        fn plans_are_sound(
            mut g in prop::collection::vec(group(), 0..14),
            slots in 1u8..=6, spaces in 1usize..5,
            flips in prop::collection::vec((any::<prop::sample::Index>(), 0u8..3, any::<bool>()), 1..12),
        ) {
            let mut next = 0;
            for c in &mut g { c.turn = next; next += 1; }
            for (who, what, rotate) in flips {
                if !g.is_empty() {
                    let i = who.index(g.len());
                    match what { 0 => g[i].idle ^= true, 1 => g[i].usable = false, _ => {} }
                }
                let p = plan::<6>(&g, slots, spaces, rotate);
                apply(&mut g, &p);
                let on: Vec<_> = g.iter().filter(|c| c.on.is_some()).collect();
                prop_assert!(on.len() <= slots as usize);
                prop_assert!(on.iter().all(|c| c.usable && c.on.unwrap().0 < slots));
                let uniq = |f: &dyn Fn(&Candidate) -> u64| on.iter().map(|c| f(c)).collect::<BTreeSet<_>>().len();
                prop_assert_eq!(uniq(&|c| c.on.unwrap().0.into()), on.len());
                prop_assert_eq!(uniq(&|c| c.on.unwrap().1.into()), on.len());
                prop_assert!(uniq(&|c| c.space) <= spaces);
                // A higher class never runs below a lower one.
                for a in &on { for b in &on {
                    if a.class > b.class { prop_assert!(a.on.unwrap().1 > b.on.unwrap().1); }
                }}
                // No slot is empty, or held by an idle group, while a busy
                // group that would fit waits at a rotation.
                if rotate {
                    let spare = on.len() < slots as usize || on.iter().any(|c| c.idle);
                    for c in g.iter().filter(|c| c.usable && !c.idle && c.on.is_none()) {
                        prop_assert!(!spare || !on.iter().any(|o| o.space == c.space));
                    }
                }
                if rotate {
                    let turns: Vec<_> = p.rotated(&g, next).collect();
                    for (i, t) in turns { g[i].turn = t; }
                    next += 4;
                }
            }
        }

        /// Every busy group of one class reaches a slot, and the top of its
        /// class, within a bounded number of turns.
        #[test]
        fn nobody_starves(n in 1usize..20, slots in 1u8..=6, spaces in 1usize..5, spread in 1u64..6) {
            let mut g: Vec<_> = (0..n)
                .map(|i| Candidate { space: i as u64 % spread, turn: i as u64, ..G })
                .collect();
            let mut next = n as u64;
            let mut top = vec![0u32; n];
            let bound = n as u32;
            for _ in 0..4 * bound {
                let p = plan::<6>(&g, slots, spaces, true);
                apply(&mut g, &p);
                for t in &mut top { *t += 1; }
                top[p.order[0].unwrap()] = 0;
                prop_assert!(top.iter().all(|&t| t <= bound), "{:?}", top);
                let turns: Vec<_> = p.rotated(&g, next).collect();
                for (i, t) in turns { g[i].turn = t; }
                next += 4;
            }
        }
    }
}
