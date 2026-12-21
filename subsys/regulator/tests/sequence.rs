//! Requests, cancellation and reverse withdrawal on shared voting ports.
use hw::{Diag, Kind, Sleep, time::ms};
use proptest::prelude::*;
use regulator::{
    FixedLevel, Level, Manager,
    sequence::{Sequence, Step},
};
use sim::{DMA_BASE, FlatRegs, Sim};

struct Supply(usize);
#[derive(Default)]
struct Bus {
    log: Vec<(usize, u16)>,
    fail: Option<usize>,
}
impl Level<Bus> for Supply {
    type Error = Kind;
    fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus,
        _: &H,
        level: u16,
    ) -> impl Future<Output = Result<(), Kind>> {
        b.log.push((self.0, level));
        core::future::ready(if b.fail == Some(self.0) {
            Err(Kind::Gone)
        } else {
            Ok(())
        })
    }
}

#[test]
fn settle_and_retry() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus::default();
    let mut v = [Supply(0), Supply(1), Supply(2)];
    let rail = Step {
        level: 9,
        before_on: ms(2),
        after_on: ms(4),
        before_off: ms(3),
        after_off: ms(7),
    };
    let mut q = Sequence::new([Step::new(4), rail, Step::new(2)]).unwrap();
    let start = s.now();
    s.run(q.set(2, &mut v, &mut b, &s)).unwrap();
    assert_eq!(s.now().since(start), ms(6));
    b.fail = Some(2);
    assert_eq!(s.run(q.set(3, &mut v, &mut b, &s)), Err(Kind::Gone));
    assert_eq!(q.held(), 3);
    assert!(q.pending());
    b.fail = None;
    assert_eq!(s.run(q.set(3, &mut v, &mut b, &s)), Err(Kind::Invalid));
    s.run(q.set(0, &mut v, &mut b, &s)).unwrap();
    assert_eq!(s.now().since(start), ms(16));
    assert_eq!(q.held(), 0);
    assert!(!q.pending());
    assert_eq!(b.log, [(0, 4), (1, 9), (2, 2), (2, 0), (1, 0), (0, 0)]);
}

#[test]
fn interrupted_settling() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus::default();
    let mut v = [Supply(0)];
    let mut q = Sequence::new([Step {
        after_on: ms(12),
        after_off: ms(13),
        ..Step::new(1)
    }])
    .unwrap();
    let start = s.now();
    for count in [1, 0, 0] {
        assert_eq!(s.run_within(ms(5), q.set(count, &mut v, &mut b, &s)), None);
        assert_eq!(q.held(), 1);
        assert!(q.pending());
        if s.now().since(start) < ms(12) {
            assert_eq!(b.log, [(0, 1)]);
        }
    }
    s.run(q.set(0, &mut v, &mut b, &s)).unwrap();
    assert_eq!(q.held(), 0);
    assert_eq!(b.log, [(0, 1), (0, 0), (0, 0)]);
}

#[test]
fn uncertain_enable_still_observes_after_on() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus {
        fail: Some(0),
        ..Default::default()
    };
    let mut v = [Supply(0)];
    let mut q = Sequence::new([Step {
        after_on: ms(7),
        before_off: ms(2),
        ..Step::new(8)
    }])
    .unwrap();
    assert_eq!(s.run(q.set(1, &mut v, &mut b, &s)), Err(Kind::Gone));
    b.fail = None;
    let recovered = s.now();
    s.run(q.set(0, &mut v, &mut b, &s)).unwrap();
    assert!(s.now().since(recovered) >= ms(9));
    assert_eq!(b.log, [(0, 8), (0, 0)]);
}

#[test]
fn shared_supply() {
    assert!(matches!(Sequence::new([Step::new(0)]), Err(Kind::Invalid)));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut rail = FixedLevel(15);
    let mut manager = Manager::<2>::new();
    s.run(manager.port(&mut rail, 1).unwrap().level(&mut (), &s, 4))
        .unwrap();
    let mut q = Sequence::new([Step::new(9)]).unwrap();
    for count in [1, 0] {
        let mut votes = [manager.port(&mut rail, 0).unwrap()];
        s.run(q.set(count, &mut votes, &mut (), &s)).unwrap();
        assert_eq!(manager.demand(), if count == 1 { 9 } else { 4 });
    }
}
proptest! {
    #[test]
    fn prefixes(counts in prop::collection::vec(0_usize..6,1..24)){
        let s=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut b=Bus::default();
        let mut v=[Supply(0),Supply(1),Supply(2),Supply(3)];
        let mut q=Sequence::adopt([Step::new(1);4]).unwrap();
        let mut held=4;
        for n in counts {
            b.log.clear();
            let result=s.run(q.set(n,&mut v,&mut b,&s));
            if n>4{
                prop_assert_eq!(result,Err(Kind::Invalid));
                prop_assert_eq!(b.log.len(),0);
                continue;
            }
            result.unwrap();
            let calls:Vec<_>=if n>=held {(held..n).map(|i|(i,1)).collect()}
                else{(n..held).rev().map(|i|(i,0)).collect()};
            prop_assert_eq!(&b.log,&calls);
            prop_assert_eq!(q.held(),n);
            held=n;
        }
    }
}

#[test]
fn mixed_supplies() {
    use regulator::sequence::Either;
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Bus::default();
    let mut v = [
        Either::First(Supply(2)),
        Either::Second(FixedLevel(3)),
        Either::First(Supply(1)),
    ];
    let mut q = Sequence::new([Step::new(1), Step::new(5), Step::new(2)]).unwrap();
    assert_eq!(s.run(q.set(3, &mut v, &mut b, &s)), Err(Kind::Unsupported));
    assert!(q.pending());
    assert_eq!(q.held(), 2);
    s.run(q.set(0, &mut v, &mut b, &s)).unwrap();
    v[1] = Either::Second(FixedLevel(6));
    s.run(q.set(3, &mut v, &mut b, &s)).unwrap();
    assert_eq!(b.log, [(2, 1), (2, 0), (2, 1), (1, 2)]);
    b.fail = Some(1);
    assert_eq!(s.run(q.set(0, &mut v, &mut b, &s)), Err(Kind::Gone));
}
