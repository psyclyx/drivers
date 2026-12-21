//! Fabric configuration, claim contention and shared routes.
use coresight_link::{
    Config, Controller, Error, Fault, Funnel, Identity, Invalid, Routes, State, Unsupported,
    regs::{FUNNEL_FUNCTL, FUNNEL_PRICTL},
    wire,
};
use coresight_link_model::{Fault as Inject, Model, ModelConfig};
use hw::AmbaId;
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
fn world(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
#[test]
fn funnel() {
    let mut cfg = ModelConfig::funnel();
    cfg.reset = [0x8000_000b, 0x00ff_ffff];
    let s = world(cfg);
    let mut timing = Funnel::zuma(0x9a);
    timing.retained = 2;
    timing.priority[1] = 1;
    timing.priority[7] = 5;
    let mut c = Controller::new(s.mmio(), Config::Funnel(timing)).unwrap();
    assert_eq!(s.trace().len(), 0);
    assert_eq!(c.acquire(&s, 1), Err(Invalid::State.into()));
    c.start(&s).unwrap();
    assert_eq!(c.enabled(), Some(2));
    s.with_device(|m, _| {
        assert_eq!(m.words(), [0x8000_0302, 8 | (5 << 21)]);
        assert!(m.block.locked());
        assert_eq!(m.block.tags(), 2);
    });
    let n = s.trace().len();
    c.acquire(&s, 1).unwrap();
    c.release(&s, 1).unwrap();
    assert_eq!(c.release(&s, 1), Err(Invalid::Unused.into()));
    assert_eq!(c.acquire(&s, 2), Err(Invalid::Port(2).into()));
    assert_eq!(s.trace().len(), n);
    c.acquire(&s, 7).unwrap();
    let n = s.trace().len();
    c.acquire(&s, 7).unwrap();
    c.release(&s, 7).unwrap();
    assert_eq!(s.trace().len(), n);
    assert_eq!(s.with_device(|m, _| m.outputs(7)), 1);
    c.release(&s, 7).unwrap();
    assert_eq!(c.enabled(), Some(2));
    assert_eq!(query::count_writes(&s.trace(), FUNNEL_PRICTL.offset), 1);
    c.stop(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.enabled(), 0);
        assert_eq!(m.block.tags(), 0);
    });
}

#[test]
fn filter_restore() {
    let s = world(ModelConfig::replicator());
    let mut c =
        Controller::with_identity(s.mmio(), Config::Replicator, Identity::Platform).unwrap();
    c.start(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.words()), [255; 2]);
    c.acquire(&s, 1).unwrap();
    c.acquire(&s, 0).unwrap();
    c.acquire(&s, 1).unwrap();
    assert_eq!(s.with_device(|m, _| m.outputs(0)), 3);
    c.release(&s, 0).unwrap();
    c.suspend(&s).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.outputs(0), 0);
        m.inject(Inject::PowerLoss);
        assert_eq!(m.words(), [0; 2]);
    });
    c.resume(&s).unwrap();
    c.release(&s, 1).unwrap();
    assert_eq!(s.with_device(|m, _| m.words()), [255, 0]);
    c.release(&s, 1).unwrap();
    assert_eq!(s.with_device(|m, _| m.outputs(0)), 0);
    c.stop(&s).unwrap();
}
#[test]
fn loss_keeps_prior_references() {
    let s = world(ModelConfig::funnel());
    let mut c = Controller::new(s.mmio(), Config::Funnel(Funnel::linux(255))).unwrap();
    c.start(&s).unwrap();
    c.acquire(&s, 0).unwrap();
    s.with_device(|m, _| m.inject(Inject::Ignore));
    assert!(matches!(
        c.acquire(&s, 3),
        Err(Error::Device(Fault::Component(_)))
    ));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.routes().enabled(), 1);
    s.with_device(|m, _| m.inject(Inject::Management(coresight_model::Fault::StuckClaim)));
    assert!(c.stop(&s).is_err());
    assert_eq!(c.routes().enabled(), 1);
    let writes = || query::writes(&s.trace(), FUNNEL_FUNCTL.offset).count();
    let before = writes();
    c.stop(&s).unwrap();
    assert_eq!(writes(), before);
    assert_eq!(c.routes().enabled(), 0);
    c.start(&s).unwrap();
    s.with_device(|m, _| m.inject(Inject::Change(4)));
    assert_eq!(c.acquire(&s, 1), Err(Fault::Context.into()));
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.acquire(&s, 2), Err(Error::Gone));
}
#[test]
fn identity() {
    let s = world(ModelConfig::funnel());
    let mut c = Controller::new(s.mmio(), Config::Replicator).unwrap();
    assert_eq!(c.start(&s), Err(Unsupported::Identity.into()));
    assert!(query::only_reads(&s.trace()));
    let mut c = Controller::with_identity(
        s.mmio(),
        Config::Funnel(Funnel::linux(1)),
        Identity::Firmware(AmbaId(0x001b_b9eb)),
    )
    .unwrap();
    c.start(&s).unwrap();
    c.stop(&s).unwrap();
    assert!(
        Controller::with_identity(
            s.mmio(),
            Config::Funnel(Funnel::linux(1)),
            Identity::Platform
        )
        .is_err()
    );
}
#[test]
fn overflow() {
    let mut links = Routes::new(1).unwrap();
    for _ in 0..u16::MAX {
        links.acquire(0).unwrap();
    }
    assert_eq!(links.acquire(0), Err(Invalid::Overflow.into()));
    assert_eq!(links.users(0), Ok(u16::MAX));
}

proptest! {
    #[test]
    fn shared(inputs in 1u8..=255,seq in prop::collection::vec((0..=9u8,any::<bool>()),0..64)){
        let mut routes=Routes::new(inputs).unwrap();
        let mut model=std::collections::BTreeMap::<u8,u16>::new();
        for (port,add) in seq{
            let next=if add{routes.acquire(port)}else{routes.release(port)};
            let expected=if port>=8||inputs&(1<<port)==0{Err(Invalid::Port(port).into())}
            else{
                let count=model.entry(port).or_default();
                if add{*count+=1;Ok(*count==1)}else if *count==0{Err(Invalid::Unused.into())}else{*count-=1;Ok(*count==0)}
            };
            prop_assert_eq!(next,expected);
            let enabled=model.iter().filter(|&(_,&n)|n!=0).fold(0u8,|a,(&p,_)|a|(1<<p));
            prop_assert_eq!(routes.enabled(),enabled);
        }
    }
    #[test]
    fn priority(inputs:u8,retained:u8,hold in 0u8..=16,priority in prop::array::uniform8(0u8..=8)){
        let f=Funnel{inputs,retained,hold,priority};
        let invalid=inputs==0||retained&!inputs!=0||hold>15||priority.iter().enumerate().any(|(i,&p)|p>=8||((inputs>>i)&1==0&&p!=0));
        let got=f.priorities();
        prop_assert_eq!(got.is_err(),invalid);
        if let Ok(value)=got{
            let packed=priority.into_iter().rev().fold(0u32,|v,p|v*8+u32::from(p));
            prop_assert_eq!(value,packed);
        }
    }
    #[test]
    fn registers(id:u32,mask:u8){
        let pid=id%0x0010_0000;
        prop_assert_eq!(wire::matches(AmbaId(id),true),[0x000b_b908,0x000b_b9eb].contains(&pid));
        prop_assert_eq!(wire::matches(AmbaId(id),false),[0x000b_b909,0x000b_b9ec].contains(&pid));
        prop_assert_eq!(wire::filters(mask),[[255,255],[0,255],[255,0],[0,0]][usize::from(mask%4)]);
    }
}
