//! Shared clock arbitration and recovery.
use clock::{Ceiling, Demand, Error, Invalid, Manager, Provider};
use clock_model::Model;
use hw::{Kind, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn slots() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Manager::<u16, 2>::new();
    let mut p = Model::default();
    for (client, d) in [
        (1, Demand::Rate(200)),
        (2, Demand::Gate),
        (2, Demand::Rate(500)),
    ] {
        s.run(m.port(&mut p, client).request(&mut (), &s, 2, d))
            .unwrap();
    }
    assert_eq!(p.attempts, [(2, Demand::Rate(200)), (2, Demand::Rate(500))]);
    assert_eq!(
        s.run(m.port(&mut p, 3).request(&mut (), &s, 2, Demand::Gate)),
        Err(Error::Invalid(Invalid::Capacity))
    );
    s.run(m.port(&mut p, 2).request(&mut (), &s, 2, Demand::Off))
        .unwrap();
    assert_eq!(m.demand(2), Demand::Rate(200));
    p.fail = Some((3, Kind::Gone));
    assert_eq!(
        s.run(m.port(&mut p, 1).request(&mut (), &s, 2, Demand::Off)),
        Err(Error::Gone)
    );
    assert_eq!(m.pending(), Some(2));
    assert_eq!(m.demand(2), Demand::Rate(200));
    s.run(m.recover(&mut p, &mut (), &s)).unwrap();
    assert_eq!(p.attempts.last(), Some(&(2, Demand::Rate(200))));
}
#[test]
fn cancellation() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Manager::<u8, 1>::new();
    let mut p = Model {
        delay: ms(5),
        ..Model::default()
    };
    assert!(
        s.run_within(
            ms(1),
            m.port(&mut p, 5).request(&mut (), &s, 8, Demand::Gate)
        )
        .is_none()
    );
    assert_eq!(m.pending(), Some(8));
    s.run(m.recover(&mut p, &mut (), &s)).unwrap();
    assert_eq!(p.attempts.last(), Some(&(8, Demand::Off)));
}
proptest! {
#[test]
fn maximum(v in prop::collection::vec((0u32..8,0u64..=1000),1..50)){
let s=Sim::new(FlatRegs::new(0),DMA_BASE);let mut m=Manager::<u8,8>::new();let mut p=Model::default();let mut rates=[0;8];
for (i,hz) in v{
let d=if hz==0{Demand::Off}else{Demand::Rate(hz)};
s.run(m.port(&mut p,i).request(&mut (),&s,0,d)).unwrap();
rates[i as usize]=hz;
let max=*rates.iter().max().unwrap();
prop_assert_eq!(m.demand(0),if max==0{Demand::Off}else{Demand::Rate(max)});
}
}
}

#[test]
fn ceilings() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Manager::<u8, 2, Ceiling>::new();
    let mut p = Model::default();
    let limit = Ceiling::Rate(400);
    for (client, value) in [(2, limit), (1, Ceiling::Rate(500)), (2, Ceiling::Rate(600))] {
        s.run(m.port(&mut p, client).request(&mut (), &s, 0, value))
            .unwrap();
    }
    assert_eq!(p.attempts, [(0, limit), (0, Ceiling::Rate(500))]);
    assert_eq!(
        s.run(m.port(&mut p, 2).request(&mut (), &s, 0, Ceiling::Rate(0))),
        Err(Error::Invalid(Invalid::Rate))
    );
    p.delay = ms(5);
    assert!(
        s.run_within(
            ms(1),
            m.port(&mut p, 1)
                .request(&mut (), &s, 0, Ceiling::Unbounded)
        )
        .is_none()
    );
    assert_eq!(m.pending(), Some(0));
    assert_eq!(p.attempts.last(), Some(&(0, Ceiling::Rate(600))));
    s.run(m.recover(&mut p, &mut (), &s)).unwrap();
    assert_eq!(p.attempts.last(), Some(&(0, Ceiling::Rate(500))));
}

proptest::proptest! {
    #[test]
    fn rate_units(khz:u32){
        let hz=u64::from(khz)*1000;
        proptest::prop_assert_eq!(clock::Ceiling::from_khz(khz),if hz==0{clock::Ceiling::Unbounded}else{clock::Ceiling::Rate(hz)});
        proptest::prop_assert_eq!(clock::Demand::from_khz(khz),if hz==0{clock::Demand::Off}else{clock::Demand::Rate(hz)});
    }
}
