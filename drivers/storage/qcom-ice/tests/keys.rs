//! Slot lifetime, provider errors and exact data-unit selection.
mod common;
use common::world;
use hw::{Hal, Kind, Mmio, exec::step};
use proptest::prelude::*;
use qcom_ice::{
    Binding, Context, Error, Fault, Invalid, Profile,
    keys::{Manager, Slots, Update},
};
use qcom_ice_model::HOST;

#[derive(Default)]
struct Store {
    changes: Vec<(u8, u8)>,
    error: Option<Kind>,
    stall: bool,
}

impl Manager for Store {
    type Error = Kind;
    type Wrapped<'a> = ();
    fn available(&self, p: &Profile, slot: u8) -> bool {
        p.slots() == 16 && slot < 15
    }
    async fn install<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        b: Binding,
        (): Self::Wrapped<'_>,
    ) -> Result<(), Kind> {
        self.changes.push((b.slot, b.size_mask));
        if self.stall {
            core::future::pending::<()>().await;
        }
        self.error.map_or(Ok(()), Err)
    }
    fn remove<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        slot: u8,
    ) -> impl Future<Output = Result<(), Kind>> {
        self.changes.push((slot, 0));
        core::future::ready(self.error.map_or(Ok(()), Err))
    }
}

fn install(slot: u8, data_unit: u32) -> Update<()> {
    Update::Install {
        slot,
        data_unit,
        key: (),
    }
}
fn context(slot: u8, data_unit: u32) -> Context {
    Context {
        slot,
        data_unit,
        dun: 0,
    }
}

#[test]
fn rejection_and_cancellation_require_same_slot_reconciliation() {
    let (s, _) = world();
    let p = Profile::discover(&s.mmio().window(HOST)).unwrap();
    let mut slots = Slots::external();
    let mut store = Store::default();
    assert_eq!(
        s.run(slots.update(&s, &p, &mut store, install(15, 4096))),
        Err(Invalid::Manager(15).into())
    );
    assert_eq!(
        s.run(slots.update(&s, &p, &mut store, install(0, 1024))),
        Err(Invalid::DataUnit(1024).into())
    );
    assert_eq!(
        s.run(slots.update(&s, &p, &mut store, Update::Evict(16))),
        Err(Invalid::Slot(16).into())
    );
    assert!(!slots.managed());
    assert_eq!(store.changes, []);
    s.run(slots.update(&s, &p, &mut store, install(1, 512)))
        .unwrap();
    store.stall = true;
    {
        let mut f = core::pin::pin!(slots.update(&s, &p, &mut store, install(2, 4096)));
        assert!(step(f.as_mut()).is_pending());
    }
    assert_eq!(slots.pending(), Some(2));
    assert_eq!(
        slots.check_io(&p, context(1, 512), 512, u64::MAX),
        Err(Invalid::Unbound(1).into())
    );
    assert_eq!(
        s.run(slots.update(&s, &p, &mut store, Update::Evict(1))),
        Err(Invalid::Pending(2).into())
    );
    store.stall = false;
    store.error = Some(Kind::Gone);
    assert_eq!(
        s.run(slots.update(&s, &p, &mut store, Update::Evict(2))),
        Err(Error::Gone)
    );
    store.error = Some(Kind::Timeout);
    assert_eq!(
        s.run(slots.update(&s, &p, &mut store, Update::Evict(2))),
        Err(Fault::Manager(Kind::Timeout).into())
    );
    store.error = None;
    s.run(slots.update(&s, &p, &mut store, Update::Evict(2)))
        .unwrap();
    assert_eq!(slots.pending(), None);
    assert!(slots.check_io(&p, context(1, 512), 512, u64::MAX).is_ok());
    assert!(
        slots
            .check_io(&p, context(2, 4096), 4096, u64::MAX)
            .is_err()
    );
    assert_eq!(store.changes, [(1, 1), (2, 8), (2, 0), (2, 0), (2, 0)]);
}

proptest! {
    #[test]
    fn acknowledged_masks_only(ops in prop::collection::vec((0u8..15,0u8..4),0..60)){
        let(s,_)=world();
        let p=Profile::discover(&s.mmio().window(HOST)).unwrap();
        let mut slots=Slots::external();
        let mut store=Store::default();
        slots.invalidate();
        let mut wanted=[0u32;15];
        for (slot,operation) in ops{
            let ix=usize::from(slot);
            match operation{
                0=>{slots.reset();wanted.fill(0);}
                1=>{s.run(slots.update(&s,&p,&mut store,Update::Evict(slot))).unwrap();wanted[ix]=0;}
                _=>{
                    let unit=if operation==2{512}else{4096};
                    s.run(slots.update(&s,&p,&mut store,install(slot,unit))).unwrap();
                    wanted[ix]=unit;
                }
            }
            for index in 0u8..15{
                for unit in [512,4096]{
                    prop_assert_eq!(slots.check_io(&p,context(index,unit),4096,u64::MAX).is_ok(),wanted[usize::from(index)]==unit);
                }
            }
        }
    }
}
