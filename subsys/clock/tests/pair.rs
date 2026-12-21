//! Clock dependency order and recovery.
use clock::{Demand, Invalid, Pair};
use clock_model::Model;
use hw::{Kind, time::us};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn interrupted() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Model::default();
    let mut pair = Pair::new(0, 1).unwrap();
    p.fail = Some((1, Kind::Gone));
    assert_eq!(
        s.run(pair.apply(&mut p, &mut (), &s, [12, 9])),
        Err(clock::Error::Gone)
    );
    assert_eq!(pair.current(), [0, 0]);
    assert_eq!(pair.pending(), Some([12, 9]));
    assert_eq!(
        s.run(pair.apply(&mut p, &mut (), &s, [2, 1])),
        Err(Invalid::Pending.into())
    );
    s.run(pair.restore(&mut p, &mut (), &s)).unwrap();
    assert_eq!(
        p.attempts,
        [
            (0, Demand::Rate(12_000)),
            (1, Demand::Rate(9_000)),
            (1, Demand::Off),
            (0, Demand::Off)
        ]
    );
    s.run(pair.apply(&mut p, &mut (), &s, [4, 2])).unwrap();
    p.delay = us(8);
    assert!(
        s.run_within(us(10), pair.apply(&mut p, &mut (), &s, [3, 1]))
            .is_none()
    );
    assert_eq!(pair.pending(), Some([3, 1]));
    s.run(pair.restore(&mut p, &mut (), &s)).unwrap();
    assert_eq!(pair.current(), [4, 2]);
    assert_eq!(pair.pending(), None);
    assert_eq!(
        p.attempts[8..],
        [(0, Demand::Rate(4000)), (1, Demand::Rate(2000))]
    );
    assert!(Pair::<u8>::new(0, 0).is_err());
}
proptest! {
#[test]
fn order(a in any::<[u32;2]>(),b in any::<[u32;2]>()){
 let s=Sim::new(FlatRegs::new(0),DMA_BASE);
 let mut p=Model::default();
 let mut pair=Pair::new(0usize,1).unwrap();
 s.run(pair.apply(&mut p,&mut (),&s,a)).unwrap();p.attempts.clear();
 s.run(pair.apply(&mut p,&mut (),&s,b)).unwrap();
 let mut expected=vec![];
 for i in 0..2{
   if a[i]!=b[i]{expected.push((i,if b[i]==0{Demand::Off}else{Demand::Rate(u64::from(b[i])*1000)}));}
 }
 if a[0]>b[0]{expected.reverse();}
 prop_assert_eq!(p.attempts,expected);
 prop_assert_eq!(pair.current(),b);
}
}
