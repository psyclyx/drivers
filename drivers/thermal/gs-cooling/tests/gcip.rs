//! GCIP power budgets and interleaved firmware votes.
use core::{pin::pin, task::Poll};
use gs_cooling::{
    Error, Invalid,
    gcip::{Controller, MAX_STATES, Point, Table, Vote},
};
use hw::{Kind, NopHal, exec::step, hal::block_on};
use proptest::prelude::*;
use sim::Interruption;
use thermal::Cooling;

const fn p(khz: u32, mw: u32) -> Point {
    Point { khz, mw }
}
const ROWS: [Point; 4] = [
    p(1_100_000, 1300),
    p(1_100_000, 1300),
    p(600_000, 320),
    p(200_000, 90),
];
fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}

#[test]
fn levels_keep_repeated_rates_and_saturate() {
    let t = Table::new(&ROWS).unwrap();
    assert_eq!(t.maximum(), 3);
    for (i, &row) in ROWS.iter().enumerate() {
        assert_eq!(t.point(i as u32), Ok(row));
        assert_eq!(t.requested(Some(row.khz)), Ok(row.mw));
    }
    assert_eq!(t.requested(None), Ok(0));
    assert_eq!(t.requested(Some(7)), Err(Invalid::Level.into()));
    assert_eq!(t.point(4), Err(Invalid::Level.into()));
    assert_eq!(t.power_state(1300), 0);
    assert_eq!(t.power_state(1299), 2);
    assert_eq!(t.power_state(0), 3);
    assert_eq!(t.rate_state(u32::MAX), 0);
    assert_eq!(t.rate_state(599_999), 3);
    assert_eq!(t.rate_state(0), 3);
    let full = [ROWS[0]; MAX_STATES];
    assert_eq!(Table::new(&full).unwrap().maximum(), 25);
    for levels in [
        &[][..],
        &[ROWS[0]; MAX_STATES + 1],
        &[p(1, 5), p(0, 1)],
        &[p(2, 1), p(1, 3)],
        &[p(1, 2), p(2, 1)],
        &[p(1, 2), p(1, 1)],
    ] {
        assert!(matches!(
            Table::new(levels),
            Err(Error::Invalid(Invalid::Table))
        ));
    }
}

#[test]
fn changing_a_weaker_vote_or_a_paused_client_needs_no_command() {
    let mut c = Controller::new(Table::new(&ROWS).unwrap());
    let mut calls = Vec::new();
    let mut send = async |khz| {
        calls.push(khz);
        Ok::<_, Kind>(())
    };
    run(c.cool(&mut send, &NopHal, 1)).unwrap();
    assert_eq!(c.current(), 1);
    run(c.apply(&mut send, Vote::User(2))).unwrap();
    run(c.apply(&mut send, Vote::Ceiling(210_000))).unwrap();
    run(c.apply(&mut send, Vote::User(0))).unwrap();
    run(c.apply(&mut send, Vote::Budget(400))).unwrap();
    assert_eq!(c.current(), 3);
    run(c.apply(&mut send, Vote::Pause(true))).unwrap();
    run(c.apply(&mut send, Vote::Ceiling(u32::MAX))).unwrap();
    assert_eq!(c.current(), 2);
    assert_eq!(c.khz(), 0);
    run(c.apply(&mut send, Vote::Pause(false))).unwrap();
    assert_eq!(c.khz(), 600_000);
    assert_eq!(
        run(c.apply(&mut send, Vote::User(4))),
        Err(Invalid::Level.into())
    );
    assert_eq!(
        run(c.cool(&mut send, &NopHal, u32::MAX)),
        Err(Invalid::Level.into())
    );
    assert!(!c.pending());
    assert_eq!(calls, [1_100_000, 600_000, 200_000, 0, 600_000]);
}

#[test]
fn interrupted_votes_retain_old_state_and_replay_the_requested_limit() {
    for at in 1..=2 {
        let mut c = Controller::new(Table::new(&ROWS).unwrap());
        let mut calls = Vec::new();
        let mut cut = Interruption::new(at);
        {
            let mut send = async |khz| {
                cut.around(|| {
                    calls.push(khz);
                    Ok::<_, Kind>(())
                })
                .await
            };
            let mut request = pin!(c.apply(&mut send, Vote::Budget(100)));
            assert_eq!(step(request.as_mut()), Poll::Pending);
            assert_eq!(step(request.as_mut()), Poll::Pending);
        }
        assert!(cut.hit());
        assert_eq!(calls.len(), at - 1);
        assert_eq!(c.current(), 0);
        assert!(c.pending());
        assert_eq!(
            run(c.apply(&mut async |_| Ok::<_, Kind>(()), Vote::User(1))),
            Err(Invalid::State.into())
        );
        assert_eq!(
            run(c.restore(&mut async |_| Err(Kind::Gone))),
            Err(Error::Gone)
        );
        assert!(c.pending());
        let mut send = async |khz| {
            calls.push(khz);
            Ok::<_, Kind>(())
        };
        run(c.restore(&mut send)).unwrap();
        assert_eq!(c.current(), 3);
        assert_eq!(c.khz(), 200_000);
        assert!(!c.pending());
        assert_eq!(calls, vec![200_000; at]);
    }
}

proptest! {
    #[test]
    fn any_table(points in proptest::collection::vec((1..=u32::MAX,0..=u32::MAX),1..=MAX_STATES),
             budget:u32, khz:u32){
        let mut rates: Vec<_>=points.iter().map(|p|p.0).collect();
        rates.sort_unstable_by(|a,b|b.cmp(a));
        rates.dedup();
        let mut powers: Vec<_>=points.iter().map(|p|p.1).collect();
        powers.sort_unstable_by(|a,b|b.cmp(a));
        let rows:Vec<_>=rates.into_iter().zip(powers).map(|(k,m)|p(k,m)).collect();
        let table=Table::new(&rows).unwrap();
        let last=rows.len()-1;
        prop_assert_eq!(table.power_state(budget) as usize,rows.partition_point(|p|p.mw>budget).min(last));
        prop_assert_eq!(table.rate_state(khz) as usize,rows.partition_point(|p|p.khz>khz).min(last));
    }
}

#[test]
fn cooling_updates_are_send() {
    fn measured(f: &(impl core::future::Future + Send)) -> usize {
        core::mem::size_of_val(f)
    }
    let mut c = Controller::new(Table::new(&ROWS).unwrap());
    let mut command = async |_| Ok::<_, Kind>(());
    let update = measured(&c.cool(&mut command, &NopHal, 2));
    let replay = measured(&c.restore(&mut command));
    println!("accelerator cooling update {update} restore {replay}");
    assert!(update < 512 && replay < 512);
}
