//! Ordered updates of multiple voltage and load contributions.
use hw::{Diag, Kind, Sleep, time::us};
use proptest::prelude::*;
use regulator::demand::{Consumer, Demand, Failure, Group};
use sim::{DMA_BASE, FlatRegs, Sim};

struct Client(usize);
#[derive(Default)]
struct Bus {
    applied: [Demand; 3],
    log: Vec<usize>,
    fail: Option<usize>,
}
impl Consumer<Bus> for Client {
    type Error = Kind;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus,
        h: &H,
        next: Demand,
    ) -> Result<(), Kind> {
        b.log.push(self.0);
        b.applied[self.0] = next;
        hw::wait::delay(h, us(10)).await;
        if b.fail == Some(b.log.len()) {
            return Err(Kind::Timeout);
        }
        Ok(())
    }
}

const FORWARD: [usize; 3] = [0, 1, 2];
const TARGET: [Demand; 3] = [Demand::ON; 3];
const NONE: [Demand; 3] = [Demand::OFF; 3];

#[test]
fn invalid_plans_are_rejected_before_changes() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus::default();
    let mut ports = FORWARD.map(Client);
    let mut g = Group::new();
    let mut bad = TARGET;
    bad[2].voltage = Some((2, 1));
    assert_eq!(Group::adopt(bad).err(), Some(Failure::Invalid(2)));
    assert_eq!(
        s.run(g.apply(&mut b, &s, &mut ports, bad, FORWARD)),
        Err(Failure::Invalid(2))
    );
    for order in [[0, 1, 1], [0, usize::MAX, 1]] {
        assert_eq!(
            s.run(g.apply(&mut b, &s, &mut ports, TARGET, order)),
            Err(Failure::Order)
        );
        assert_eq!(
            s.run(g.rollback(&mut b, &s, &mut ports, order)),
            Err(Failure::Order)
        );
    }
    assert_eq!(b.log.len(), 0);
    assert_eq!(g.committed(), &NONE);
    assert!(!g.pending());
}

#[test]
fn cancelled_update_and_rollback_repair_only_uncertain_slots() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus::default();
    let mut ports = FORWARD.map(Client);
    let mut g = Group::default();
    assert_eq!(
        s.run_within(us(25), g.apply(&mut b, &s, &mut ports, TARGET, [1, 2, 0])),
        None
    );
    assert_eq!(g.committed(), &NONE);
    assert_eq!(b.applied, TARGET);
    assert!(g.pending());
    assert_eq!(
        s.run(g.apply(&mut b, &s, &mut ports, NONE, FORWARD)),
        Err(Failure::Pending)
    );
    assert_eq!(
        s.run_within(us(15), g.rollback(&mut b, &s, &mut ports, FORWARD)),
        None
    );
    assert!(g.pending());
    b.fail = Some(6);
    let err = Failure::Provider {
        index: 1,
        kind: Kind::Timeout,
    };
    assert_eq!(s.run(g.rollback(&mut b, &s, &mut ports, FORWARD)), Err(err));
    s.run(g.rollback(&mut b, &s, &mut ports, FORWARD)).unwrap();
    assert!(!g.pending());
    assert_eq!(b.applied, NONE);
    assert_eq!(b.log, [1, 2, 0, 0, 1, 1, 1, 2]);
}

#[test]
fn optional_clients_only_accept_absence() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus::default();
    let mut ports = [Some(Client(0)), None, Some(Client(2))];
    let mut g = Group::new();
    let err = Failure::Provider {
        index: 1,
        kind: Kind::Unsupported,
    };
    assert_eq!(
        s.run(g.apply(&mut b, &s, &mut ports, TARGET, FORWARD)),
        Err(err)
    );
    s.run(g.rollback(&mut b, &s, &mut ports, [2, 1, 0]))
        .unwrap();
    let two = [Demand::ON, Demand::OFF, Demand::ON];
    s.run(g.apply(&mut b, &s, &mut ports, two, FORWARD))
        .unwrap();
    assert_eq!(g.committed(), &two);
    assert_eq!(b.log, [0, 0, 0, 2]);
    assert_eq!(b.applied, two);
}

#[test]
fn group_control_futures_are_send_and_bounded() {
    let mut b = Bus::default();
    let mut ports = FORWARD.map(Client);
    let mut g = Group::new();
    let h = hw::NopHal;
    let f = g.apply(&mut b, &h, &mut ports, TARGET, FORWARD);
    hw::testing::assert_send(&f);
    let apply = size_of_val(&f);
    drop(f);
    let f = g.rollback(&mut b, &h, &mut ports, FORWARD);
    hw::testing::assert_send(&f);
    let rollback = size_of_val(&f);
    drop(f);
    eprintln!("regulator group {apply}, rollback {rollback}");
    assert!(apply.max(rollback) < 1024);
}

proptest! {
    #[test]
    fn failures_reverse_exactly_changed_slots(
        previous in 0u8..8,
        target in 0u8..8,
        fail in 1usize..=4,
        ranks in any::<[u8;3]>(),
    ) {
        let votes=|flags:u8| FORWARD.map(|i| if flags & (1<<i)!=0 { Demand::ON } else { Demand::OFF });
        let old=votes(previous);
        let next=votes(target);
        let mut order=FORWARD;
        order.sort_by_key(|&i|ranks[i]);
        let changed:Vec<_>=order.into_iter().filter(|&i|old[i]!=next[i]).collect();
        let s=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut b=Bus { applied:old, fail:Some(fail), ..Bus::default() };
        let mut ports=FORWARD.map(Client);
        let mut g=Group::adopt(old).unwrap();
        let result=s.run(g.apply(&mut b,&s,&mut ports,next,order));
        if fail<=changed.len() {
            prop_assert!(result.is_err());
            prop_assert!(g.pending());
            prop_assert_eq!(g.committed(), &old);
            order.reverse();
            s.run(g.rollback(&mut b,&s,&mut ports,order)).unwrap();
            let attempted=&changed[..fail];
            let expected:Vec<_>=attempted.iter().chain(attempted.iter().rev()).copied().collect();
            prop_assert_eq!(b.log,expected);
            prop_assert_eq!(b.applied,old);
        } else {
            prop_assert!(result.is_ok());
            prop_assert_eq!(b.log,changed);
            prop_assert_eq!(b.applied,next);
            prop_assert_eq!(g.committed(),&next);
        }
        prop_assert!(!g.pending());
    }
}
