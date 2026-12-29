//! Component claims across contention and trace allocation.
use coresight::{
    Component, Fault, Ids, Invalid, TraceId,
    regs::{ACCESS, LAR},
};
use coresight_model::{Fault as Inject, Model, ModelConfig};
use hw::AmbaId;
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

#[test]
fn ownership() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Component::new(h.mmio());
    assert_eq!(c.verify(), Err(Invalid::Unclaimed.into()));
    assert_eq!(h.trace().len(), 0);
    assert_eq!(AmbaId::identify(c.regs()), Ok(AmbaId(0x000b_b908)));
    c.claim(&h).unwrap();
    assert!(c.held());
    assert!(c.confirmed());
    assert_eq!(c.claim(&h), Err(Invalid::Held.into()));
    {
        let _open = c.access(&h).unwrap();
        h.with_device(|m, _| {
            assert_eq!(m.block.tags(), 2);
            assert!(!m.block.locked());
        });
    }
    h.with_device(|m, _| assert!(m.block.locked()));
    c.release(&h).unwrap();
    assert!(!c.held());
    h.with_device(|m, _| {
        assert_eq!(m.block.tags(), 0);
        assert!(m.block.locked());
    });
    let writes = query::writes(&h.trace(), LAR.offset)
        .map(|x| x.1 as u32)
        .collect::<Vec<_>>();
    assert_eq!(writes, [ACCESS, 0, ACCESS, 0, ACCESS, 0]);
}
#[test]
fn contested() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Component::new(h.mmio());
    h.with_device(|m, _| m.inject(Inject::StuckLock));
    assert_eq!(c.claim(&h), Err(Fault::Locked.into()));
    h.with_device(|m, _| m.inject(Inject::Race));
    assert_eq!(c.claim(&h), Err(Fault::Claimed(3).into()));
    assert!(!c.held());
    h.with_device(|m, _| {
        assert!(m.block.locked());
        assert_eq!(m.block.tags(), 1);
    });
    assert_eq!(c.claim(&h), Err(Fault::Claimed(1).into()));
    h.with_device(|m, _| m.inject(Inject::Tags(0)));
    c.claim(&h).unwrap();
    h.with_device(|m, _| m.inject(Inject::Tags(3)));
    assert!(c.access(&h).is_err());
    assert_eq!(c.release(&h), Err(Fault::Lost(3).into()));
    h.with_device(|m, _| {
        assert_eq!(m.block.tags(), 3);
        m.inject(Inject::Tags(2));
        m.inject(Inject::StuckClaim);
    });
    assert!(c.release(&h).is_err());
    assert!(c.held());
    assert!(!c.confirmed());
    assert_eq!(c.verify(), Err(Invalid::Unclaimed.into()));
    c.release(&h).unwrap();
    assert!(!c.held());
    assert!(!c.confirmed());
}
#[test]
fn unlocked() {
    let h = Sim::new(
        Model::new(ModelConfig {
            lock: false,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Component::new(h.mmio());
    c.claim(&h).unwrap();
    h.with_device(|m, _| m.vanish());
    assert_eq!(c.release(&h), Err(coresight::Error::Gone));
    assert!(c.held());
}
#[test]
fn host_exclusive_platform() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut m = h.mmio();
    {
        let g = coresight::Access::platform(&mut m, &h).unwrap();
        g.verify().unwrap();
        h.with_device(|d, _| {
            assert_eq!(d.block.tags(), 0);
            assert!(!d.block.locked());
            d.inject(Inject::Tags(2));
        });
        assert_eq!(g.verify(), Err(Fault::Lost(2).into()));
    }
    h.with_device(|d, _| assert!(d.block.locked()));
    let n = h.trace().len();
    assert_eq!(
        coresight::Access::platform(&mut m, &h).err(),
        Some(Fault::Claimed(2).into())
    );
    assert_eq!(h.trace().len(), n + 1);
    h.with_device(|d, _| assert_eq!(d.block.tags(), 2));
    assert_eq!(
        query::writes(&h.trace(), coresight::regs::CLAIMSET.offset).count(),
        0
    );
}
/// The claim registers of some Qualcomm components are never touched by
/// Linux. A tag that reads as set there must not block the owner either.
#[test]
fn exclusive_component() {
    use coresight::regs::{CLAIMCLR, CLAIMSET};
    let h = Sim::new(Model::default(), DMA_BASE);
    h.with_device(|d, _| d.inject(Inject::Tags(0xd)));
    let mut c = Component::new(h.mmio());
    assert_eq!(c.claim(&h), Err(Fault::Claimed(0xd).into()));
    let before = h.trace().len();
    c.exclusive().unwrap();
    assert_eq!(c.verify(), Err(Invalid::Unclaimed.into()));
    c.claim(&h).unwrap();
    assert!(c.held() && c.confirmed());
    assert_eq!(c.claim(&h), Err(Invalid::Held.into()));
    assert_eq!(c.exclusive(), Err(Invalid::Held.into()));
    {
        let g = c.access(&h).unwrap();
        g.verify().unwrap();
        h.with_device(|d, _| assert!(!d.block.locked()));
    }
    c.release(&h).unwrap();
    c.release(&h).unwrap();
    assert!(!c.held());
    h.with_device(|d, _| {
        assert_eq!(d.block.tags(), 0xd);
        assert!(d.block.locked());
    });
    let trace = &h.trace()[before..];
    for r in [CLAIMSET, CLAIMCLR] {
        assert_eq!(query::writes(trace, r.offset).count(), 0);
        assert_eq!(query::reads(trace, r.offset).count(), 0);
    }
    h.with_device(|d, _| d.inject(Inject::StuckLock));
    assert_eq!(c.claim(&h), Err(Fault::Locked.into()));
    c.claim(&h).unwrap();
    h.with_device(|d, _| d.vanish());
    assert_eq!(c.verify(), Err(coresight::Error::Gone));
    assert_eq!(c.release(&h), Err(coresight::Error::Gone));
    assert!(c.held());
}
#[test]
fn full_id_space() {
    let mut ids = Ids::default();
    for i in 1..0x70u8 {
        assert_eq!(ids.allocate(7), TraceId::new(i));
    }
    assert_eq!(ids.allocate(7), None);
    let id = TraceId::new(64).unwrap();
    ids.release(id);
    assert_eq!(ids.allocate(6), None);
    assert_eq!(ids.allocate(7), Some(id));
}
proptest! {
    #[test]
    fn trace_assignments(ops in prop::collection::vec((any::<u8>(),0u8..=9),0..64)){
        let mut used=std::collections::BTreeSet::new();
        let mut ids=Ids::default();
        for (id,width) in ops{
            let fixed=TraceId::new(id);
            prop_assert_eq!(fixed.is_some(),(1..112).contains(&id));
            if let Some(tag)=fixed{
                prop_assert_eq!(tag.fits(width),width<=7&&u16::from(id)<(1u16<<width));
                if used.contains(&id){
                    prop_assert!(!ids.reserve(tag));
                    ids.release(tag);
                    used.remove(&id);
                }else{
                    prop_assert!(ids.reserve(tag));
                    used.insert(id);
                }
                prop_assert_eq!(ids.reserved(tag),used.contains(&id));
            }
            let want=(1u8..112).find(|n|width<=7&&u16::from(*n)<(1u16<<width)&&!used.contains(n));
            prop_assert_eq!(ids.allocate(width).map(TraceId::get),want);
            if let Some(n)=want{used.insert(n);}
        }
    }
}
