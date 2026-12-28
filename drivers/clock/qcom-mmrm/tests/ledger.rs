//! The budget against the phone's clocks, the vendor driver's figures and
//! a plain recount.
mod common;
use common::{all, rates};
use proptest::prelude::*;
use qcom_mmrm::{
    CANOE, Client, Domain, Error, Invalid, Ledger, Platform, Priority, Profile, Request, Voter,
};
use std::collections::BTreeSet;
/// Row numbers of the clocks the tests move.
const OFE: usize = 7;
const MDP: usize = 30;
/// The same clocks on a weaker supply.
static TIGHT: Platform = Platform {
    limit: 4_000,
    corners: CANOE.corners,
    rows: CANOE.rows,
    yields: CANOE.yields,
};
fn top(row: usize) -> Request {
    let row = CANOE.rows[row];
    Request {
        blocks: row.blocks,
        ..Request::rate(rates(row).last().unwrap().0)
    }
}
fn set(l: &mut Ledger, c: Client, r: Request) -> Result<(), Error> {
    let p = l.propose(c, r)?;
    l.commit(p)
}
#[test]
fn rows_are_roots() {
    let mut seen = BTreeSet::new();
    for &row in CANOE.rows {
        assert_ne!(rates(row), []);
        assert!(seen.insert((row.domain as u8, row.id)));
        assert!((1..=6).contains(&row.blocks));
    }
    assert_eq!(seen.len(), 31);
    let yields = CANOE.yields.iter().map(|&i| CANOE.rows[usize::from(i)]);
    assert_eq!(
        yields.map(|r| (r.domain, r.id)).collect::<Vec<_>>(),
        [
            (Domain::Display, 0x44),
            (Domain::Video, 0x03),
            (Domain::Camera, 0x40),
            (Domain::Vision, 0x03),
            (Domain::Camera, 0x49),
        ]
    );
}
/// Printed by the vendor functions, compiled and run on the same figures.
#[test]
fn vendor_figures() {
    let (l, ids) = all(&CANOE, Priority::Low);
    let row = |i: usize, need| {
        let p = l.profile(ids[i]).unwrap();
        [0, 1, 4, 8].map(|rail| p.current(need, rail))
    };
    assert_eq!(row(OFE, 4), [2195, 2079, 1646, 1394]);
    assert_eq!(row(OFE, 1), [803, 761, 602, 510]);
    assert_eq!(row(MDP, 4), [882, 836, 661, 560]);
    assert_eq!(row(MDP, 6), [1271, 1204, 953, 807]);
}
#[test]
fn the_rail_makes_everyone_dearer() {
    let (mut l, ids) = all(&CANOE, Priority::Low);
    set(&mut l, ids[OFE], Request::rate(484_000_000)).unwrap();
    let alone = l.current();
    assert_eq!(l.corner(), 1);
    set(&mut l, ids[MDP], top(MDP)).unwrap();
    assert_eq!(l.corner(), 6);
    let mdp = l.profile(ids[MDP]).unwrap().current(6, 6);
    let ofe = l.current() - mdp;
    // Fewer milliamperes at a higher voltage for the same work.
    assert!(ofe < alone, "{ofe} {alone}");
    set(&mut l, ids[MDP], Request::rate(0)).unwrap();
    assert_eq!((l.current(), l.corner()), (alone, 1));
    set(&mut l, ids[OFE], Request::rate(0)).unwrap();
    assert_eq!((l.current(), l.corner()), (0, 0));
}
/// Everything at once is far beyond the limit.
#[test]
fn low_priority_is_refused() {
    let (mut l, ids) = all(&CANOE, Priority::Low);
    let mut refused = 0;
    for (i, &id) in ids.iter().enumerate() {
        let before = l.current();
        match set(&mut l, id, top(i)) {
            Ok(()) => assert_eq!(l.rate(id), Ok(top(i).hz)),
            Err(Error::Invalid(Invalid::Peak(sum))) => {
                assert!(sum >= CANOE.limit);
                assert_eq!((l.current(), l.rate(id)), (before, Ok(0)));
                refused += 1;
            }
            Err(e) => panic!("{e}"),
        }
        assert!(l.current() < CANOE.limit);
    }
    assert!(refused > 0);
}
#[test]
fn a_clock_yields_and_returns() {
    let (mut l, ids) = all(&CANOE, Priority::High);
    // Clocks that stay at the nominal corner: a higher one costs less.
    for i in (0..25).chain([29]).filter(|&i| i != OFE) {
        let p = l.propose(ids[i], top(i)).unwrap();
        if p.throttle.is_none() {
            l.commit(p).unwrap();
        }
    }
    let p = l.propose(ids[OFE], top(OFE)).unwrap();
    let victim = p.throttle.expect("no clock gives way");
    assert!(!p.over && p.current < CANOE.limit);
    assert!(victim.live && victim.to < victim.from);
    // Nothing moved yet.
    assert_eq!(l.rate(victim.client), Ok(victim.from));
    l.commit(p).unwrap();
    assert_eq!(l.rate(victim.client), Ok(victim.to));
    assert_eq!(l.current(), p.current);
    assert_eq!(l.relieved(), None);
    // The new clock stops and the old one is told, once.
    set(&mut l, ids[OFE], Request::rate(0)).unwrap();
    let back = l.relieved().unwrap();
    assert_eq!((back.client, back.to), (victim.client, victim.from));
    assert_eq!(l.relieved(), None);
    set(&mut l, back.client, Request::rate(back.to)).unwrap();
    assert!(l.current() < CANOE.limit);
}
/// When nobody can give way the vendor driver lets the clock through. Here
/// the caller sees it and can still drop the proposal.
#[test]
fn over_the_limit_is_said() {
    let mut l = Ledger::new(&TIGHT);
    let mut over = 0;
    for i in (0..31u8)
        .filter(|i| !CANOE.yields.contains(i))
        .map(usize::from)
    {
        let row = CANOE.rows[i];
        // Only clocks outside the yield list are registered high.
        let c = l
            .register(row.domain, row.id, Priority::High, &rates(row), None)
            .unwrap();
        let p = l.propose(c, top(i)).unwrap();
        assert_eq!(p.over, p.current >= TIGHT.limit);
        if p.over {
            over += 1;
            assert_eq!(p.throttle, None);
        } else {
            l.commit(p).unwrap();
        }
        assert!(l.current() < TIGHT.limit);
    }
    println!("{over} over");
    assert!(over > 0);
}
#[test]
fn reservations() {
    let (mut l, ids) = all(&CANOE, Priority::Low);
    let ask = |reserve| Request {
        reserve,
        ..top(OFE)
    };
    let p = l.propose(ids[OFE], ask(true)).unwrap();
    assert!(!p.program);
    l.commit(p).unwrap();
    let held = l.current();
    assert!(held > 0);
    let p = l.propose(ids[OFE], ask(false)).unwrap();
    assert!(p.program);
    l.commit(p).unwrap();
    // Asking again changes nothing, in either form.
    for reserve in [false, true] {
        assert!(!l.propose(ids[OFE], ask(reserve)).unwrap().program);
    }
    assert_eq!(l.current(), held);
}
#[test]
fn resource_manager_votes() {
    let row = CANOE.rows[MDP];
    let mut l = Ledger::new(&CANOE);
    let c = l
        .register(
            row.domain,
            row.id,
            Priority::High,
            &rates(row),
            Some((3, 2)),
        )
        .unwrap();
    let ask = |hz, instance, state| Request {
        voter: Voter::Hardware { instance, state },
        ..Request::rate(hz)
    };
    for (request, rate) in [
        (ask(337_000_000, 0, 0), 337_000_000),
        (ask(532_000_000, 2, 1), 532_000_000),
        (ask(207_000_000, 0, 0), 532_000_000),
        (Request::rate(417_000_000), 532_000_000),
        (ask(0, 2, 1), 417_000_000),
        (Request::rate(0), 207_000_000),
        (ask(0, 0, 0), 0),
    ] {
        let p = l.propose(c, request).unwrap();
        assert!(p.program);
        l.commit(p).unwrap();
        assert_eq!(l.rate(c), Ok(rate));
    }
    assert_eq!(l.current(), 0);
    for bad in [ask(1, 3, 0), ask(1, 0, 2)] {
        assert_eq!(l.propose(c, bad), Err(Invalid::Voter.into()));
    }
}
#[test]
fn refusals() {
    let row = CANOE.rows[OFE];
    let good = rates(row);
    let mut l = Ledger::new(&CANOE);
    let mut add = |id, list: &[(u32, u16)], hardware| {
        l.register(row.domain, id, Priority::Low, list, hardware)
    };
    assert_eq!(add(9999, &good, None), Err(Invalid::Client.into()));
    for bad in [(0, 1), (1, 0), (7, 1), (1, 6)] {
        assert_eq!(add(row.id, &good, Some(bad)), Err(Invalid::Voter.into()));
    }
    for list in [
        &[][..],
        &[(0, 64)],
        &[(5, 64), (5, 64)],
        &[(5, 128), (6, 64)],
    ] {
        assert_eq!(add(row.id, list, None), Err(Invalid::Rates.into()));
    }
    for level in [100, 432] {
        let e = add(row.id, &[(5, 64), (6, level)], None);
        assert_eq!(e, Err(Invalid::Corner.into()));
    }
    let c = add(row.id, &good, None).unwrap();
    assert_eq!(add(row.id, &good, None), Err(Invalid::Client.into()));
    for blocks in [0, 2] {
        let r = Request { blocks, ..top(OFE) };
        assert_eq!(l.propose(c, r), Err(Invalid::Blocks.into()));
    }
    let voter = Voter::Hardware {
        instance: 0,
        state: 0,
    };
    let e = l.propose(c, Request { voter, ..top(OFE) });
    assert_eq!(e, Err(Invalid::Voter.into()));
    let old = l.propose(c, top(OFE)).unwrap();
    set(&mut l, c, Request::rate(484_000_000)).unwrap();
    assert_eq!(l.commit(old), Err(Invalid::Stale.into()));
    l.unregister(c).unwrap();
    assert_eq!(l.current(), 0);
    assert_eq!(l.rate(c), Err(Invalid::Absent.into()));
    assert_eq!(l.unregister(c), Err(Invalid::Absent.into()));
}
proptest! {
    /// Whatever is asked, the books match a recount from scratch and stay
    /// below the limit unless a proposal said otherwise.
    #[test]
    fn books_balance(
        high in any::<bool>(),
        ops in prop::collection::vec((0usize..31, 0u32..1_700_000_000, 1u8..7), 1..60),
    ) {
        let priority = if high { Priority::High } else { Priority::Low };
        let (mut l, ids) = all(&CANOE, priority);
        let profiles: Vec<Profile> = ids.iter().map(|&c| *l.profile(c).unwrap()).collect();
        let mut state = [(0u32, 1u8); 31];
        for (i, hz, blocks) in ops {
            let blocks = blocks.min(CANOE.rows[i].blocks);
            let hz = if hz < 200_000_000 { 0 } else { hz };
            let before = l.current();
            match l.propose(ids[i], Request { blocks, ..Request::rate(hz) }) {
                Ok(p) if p.over => prop_assert!(high && p.throttle.is_none()),
                Ok(p) => {
                    l.commit(p).unwrap();
                    if let Some(v) = p.throttle {
                        let at = ids.iter().position(|&c| c == v.client).unwrap();
                        state[at].0 = v.to;
                    }
                    state[i] = (hz, blocks);
                    prop_assert_eq!(l.current(), p.current);
                }
                Err(e) => {
                    prop_assert!(matches!(e, Error::Invalid(Invalid::Peak(_))));
                    prop_assert!(!high);
                    prop_assert_eq!(l.current(), before);
                }
            }
            let need = |i: usize, hz: u32| {
                let list = rates(CANOE.rows[i]);
                let level = list.iter().find(|r| r.0 >= hz).unwrap_or(list.last().unwrap()).1;
                qcom_mmrm::current::LEVELS.iter().position(|&l| l == level.max(64)).unwrap()
            };
            let running: Vec<_> = (0..31).filter(|&i| state[i].0 != 0).collect();
            let rail = running.iter().map(|&i| need(i, state[i].0)).max().unwrap_or(0);
            let sum: u32 = running
                .iter()
                .map(|&i| profiles[i].current(need(i, state[i].0), rail) * u32::from(state[i].1))
                .sum();
            prop_assert_eq!((l.corner(), l.current()), (rail, sum));
            prop_assert!(sum < CANOE.limit);
        }
    }
}
