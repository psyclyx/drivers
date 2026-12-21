//! Type B transitions and ID wrap.
use proptest::prelude::*;
use touch::{Contact, Frame, Tool, Tracker};

#[test]
fn change_tool_releases_first() {
    let mut t = Tracker::default();
    let mut log = vec![];
    for tool in [
        Some(Tool::Finger),
        Some(Tool::Finger),
        Some(Tool::Pen),
        None,
    ] {
        let mut f = Frame::default();
        if let Some(tool) = tool {
            assert!(f.insert(
                8,
                Contact {
                    tool,
                    ..Contact::default()
                }
            ));
        }
        t.apply(&f, |slot, a| log.push((slot, a.map(|a| a.tracking_id))));
    }
    assert_eq!(log, [(8, Some(0)), (8, None), (8, Some(1)), (8, None)]);
}

#[test]
fn wrap_skips_long_lived_contact() {
    let mut t = Tracker::default();
    let mut base = Frame::default();
    base.insert(1, Contact::default());
    t.apply(&base, |_, a| assert_eq!(a.unwrap().tracking_id, 0));
    let mut both = base;
    both.insert(3, Contact::default());
    for _ in 0..=u16::MAX {
        t.apply(&both, |slot, a| {
            assert_eq!(slot, 3);
            assert_ne!(a.unwrap().tracking_id, 0);
        });
        t.apply(&base, |slot, a| {
            assert_eq!(slot, 3);
            assert!(a.is_none());
        });
    }
}

proptest! {
    #[test]
    fn replay(reports in prop::collection::vec(0u16..1024,0..128)) {
        let mut t=Tracker::default();
        let mut ids=[None;10];
        for (i,bits) in reports.into_iter().enumerate(){
            let mut f=Frame::default();
            for slot in 0..10 {
                if bits&(1<<slot)!=0 {
                    let c = Contact{x:i as u16,..Contact::default()};
                    prop_assert!(f.insert(slot,c));
                }
            }
            t.apply(&f,|slot,a| {
                let id=a.map(|x|x.tracking_id);
                let old=ids[usize::from(slot)];
                if old.is_some() && id.is_some(){assert_eq!(old,id);}
                ids[usize::from(slot)]=id;
            });
            prop_assert_eq!(t.frame().active(),bits);
            for (n,id) in ids.iter().enumerate() {
                prop_assert_eq!(id.is_some(),bits & (1<<n) !=0);
                if id.is_some(){prop_assert!(!ids[..n].contains(id));}
            }
        }
    }
}
