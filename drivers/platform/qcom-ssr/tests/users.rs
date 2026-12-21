//! Shared peripheral loader references and crash recovery.
use hw::NopHal;
use proptest::prelude::*;
use qcom_ssr::{
    Action, Controller, Demand, Error, Fault, Invalid, Node, Protocol, Stage, State, User,
};
fn member(online: bool) -> Node<'static> {
    Node::new(b"main", Some(1), Some(Protocol::Ssctl), online)
}
fn drain<'a>(c: &mut Controller<'a>) -> Vec<Action<'a>> {
    let h = NopHal::new();
    let mut result = Vec::new();
    while let Some(t) = c.next(&h).unwrap() {
        assert!(result.len() < 128);
        assert_eq!(c.next(&h).unwrap(), Some(t));
        assert!(!c.ready(0));
        assert!(c.vote(&h, 0, true).is_err());
        c.complete(t.ticket).unwrap();
        assert_eq!(c.complete(t.ticket), Err(Invalid::Ticket.into()));
        result.push(t.action);
    }
    assert_eq!(c.state(), State::Idle);
    result
}
#[test]
fn validate_preexisting_ownership_before_power_operations() {
    let mut off = [member(false)];
    let mut on = [member(true)];
    let mut users = [User::new(0, true)];
    assert!(Controller::with_users(&mut off, &[], &mut users).is_err());
    let mut empty = [User::new(0, false)];
    assert!(Controller::with_users(&mut on, &[], &mut empty).is_err());
    let mut outside = [User::new(1, false)];
    let mut off = [member(false)];
    assert!(Controller::with_users(&mut off, &[], &mut outside).is_err());
    let mut members = [member(true), Node::new(b"peer", None, None, false)];
    let mut pinned = [User::new(0, true), User::new(0, false)];
    let mut c = Controller::with_users(&mut members, &[], &mut pinned).unwrap();
    assert!(c.ready(0));
    assert!(!c.ready(1));
    assert!(!c.ready(2));
    assert_eq!(c.holders(2), None);
    assert_eq!(c.holders(1), Some(0));
    assert_eq!(c.holders(0), Some(1));
    assert_eq!(c.user(0).unwrap().member(), 0);
    let h = NopHal::new();
    assert_eq!(c.vote(&h, 2, true), Err(Invalid::User.into()));
    assert!(c.begin(&h, Demand::Shutdown(0)).is_err());
    c.begin(&h, Demand::Boot(1)).unwrap();
    drain(&mut c);
    assert!(c.node(1).unwrap().online());
    assert!(c.ready(0));
}
#[test]
fn first_and_last_are_the_only_transitions() {
    let h = NopHal::new();
    let mut members = [member(false)];
    let mut users = [User::new(0, false); 3];
    let mut c = Controller::with_users(&mut members, &[], &mut users).unwrap();
    assert!(c.begin(&h, Demand::Boot(0)).is_err());
    assert_eq!(c.vote(&h, 0, false), Ok(None));
    assert_eq!(c.vote(&h, 1, true), Ok(Some(Demand::Boot(0))));
    assert!(!c.user(1).unwrap().held());
    assert_eq!(c.holders(0), Some(0));
    assert!(drain(&mut c).contains(&Action::Boot));
    assert!(c.ready(1));
    for i in [1, 2, 0, 2] {
        assert_eq!(c.vote(&h, i, true), Ok(None));
    }
    assert_eq!(c.holders(0), Some(3));
    for i in [2, 1, 1, 2] {
        assert_eq!(c.vote(&h, i, false), Ok(None));
    }
    assert!(c.ready(0));
    assert!(!c.ready(2));
    assert_eq!(c.vote(&h, 0, false), Ok(Some(Demand::Shutdown(0))));
    assert_eq!(c.holders(0), Some(1));
    let log = drain(&mut c);
    assert!(log.contains(&Action::Shutdown));
    assert!(log.contains(&Action::Stop { force_stop: false }));
    assert_eq!(log.last(), Some(&Action::Release));
    assert_eq!(c.holders(0), Some(0));
    assert!(!c.node(0).unwrap().online());
}
#[test]
fn forced_shutdown_preserves_monitor_events() {
    let h = NopHal::new();
    let mut members = [
        member(true).direct_shutdown(),
        Node::new(b"peer", None, None, false),
    ];
    let mut users = [User::new(0, true)];
    let mut c = Controller::with_users(&mut members, &[], &mut users).unwrap();
    c.begin(&h, Demand::Boot(1)).unwrap();
    assert!(drain(&mut c).iter().any(
        |a| matches!(a,Action::Event{from:1,peer:0,event} if event.stage==Stage::AfterPowerup)
    ));
    c.vote(&h, 0, false).unwrap();
    let log = drain(&mut c);
    assert!(!log.contains(&Action::Shutdown));
    assert!(log.contains(&Action::Stop { force_stop: false }));
    assert_eq!(log.last(), Some(&Action::Release));
}
#[test]
fn failed_boot_and_interrupted_stop_apply_only_confirmed_power() {
    let h = NopHal::new();
    for hold in [false, true] {
        for online in [false, true] {
            let mut members = [member(!hold)];
            let mut users = [User::new(0, !hold)];
            let mut c = Controller::with_users(&mut members, &[], &mut users).unwrap();
            c.vote(&h, 0, hold).unwrap();
            loop {
                let t = c.next(&h).unwrap().unwrap();
                if matches!(t.action, Action::Boot | Action::Stop { .. }) {
                    c.abort(&h);
                    assert!(c.complete(t.ticket).is_err());
                    break;
                }
                c.complete(t.ticket).unwrap();
            }
            assert!(c.vote(&h, 0, hold).is_err());
            assert_eq!(c.user(0).unwrap().held(), !hold);
            c.recover(&h, &[online]).unwrap();
            assert_eq!(c.user(0).unwrap().held(), online);
            assert_eq!(c.ready(0), online);
            let retry = c.vote(&h, 0, hold).unwrap();
            assert_eq!(retry.is_some(), hold != online);
            drain(&mut c);
            assert_eq!(c.ready(0), hold);
        }
    }
}
fn fail_boot(c: &mut Controller<'_>, member: usize) {
    let h = NopHal::new();
    loop {
        let t = c.next(&h).unwrap().unwrap();
        if t.action == Action::Boot && t.subject == member {
            c.powerup_failed(&h, t.ticket).unwrap();
            break;
        }
        c.complete(t.ticket).unwrap();
    }
    loop {
        match c.next(&h) {
            Ok(Some(t)) => c.complete(t.ticket).unwrap(),
            Err(Error::Device(Fault::Boot(n))) if n == member => break,
            other => panic!("{other:?}"),
        }
    }
}
#[test]
fn crash_holds_survive_failed_reboot_and_retain_recovery_options() {
    let h = NopHal::new();
    let mut members = [member(false), Node::new(b"peer", Some(1), None, true)];
    let mut users = [User::new(0, false), User::new(0, false), User::new(1, true)];
    let mut c = Controller::with_users(&mut members, &[], &mut users).unwrap();
    c.vote(&h, 0, true).unwrap();
    fail_boot(&mut c, 0);
    c.recover(&h, &[false, true]).unwrap();
    assert_eq!(c.holders(0), Some(0));
    c.vote(&h, 0, true).unwrap();
    drain(&mut c);
    c.vote(&h, 1, true).unwrap();
    c.begin(&h, Demand::Crash(1)).unwrap();
    fail_boot(&mut c, 0);
    c.recover(&h, &[false, false]).unwrap();
    assert_eq!(c.holders(0), Some(2));
    assert_eq!(c.holders(1), Some(1));
    assert!(!c.ready(0));
    assert_eq!(c.vote(&h, 1, false), Ok(None));
    assert_eq!(c.vote(&h, 2, false), Ok(None));
    assert_eq!(c.holders(0), Some(1));
    assert_eq!(c.vote(&h, 0, true), Ok(Some(Demand::Boot(0))));
    drain(&mut c);
    assert!(c.ready(0));
    assert_eq!(c.holders(0), Some(1));
}

proptest! {
#[test]
fn shared_references_match_a_set(steps in proptest::collection::vec((0usize..6,any::<bool>()),1..72)){
let h=NopHal::new();
let mut nodes=[member(false),Node::new(b"other",None,None,false)];
let mut owners=core::array::from_fn::<_,6,_>(|i|User::new(i%2,false));
let mut c=Controller::with_users(&mut nodes,&[],&mut owners).unwrap();
let mut held=[false;6];
for (i,on) in steps {
    let member=i%2;
    let count=|v:[bool;6]|v.into_iter().skip(member).step_by(2).filter(|x|*x).count();
    let before=count(held);
    held[i]=on;
    let after=count(held);
    let d=c.vote(&h,i,on).unwrap();
    let expected=match (before==0,after==0){(true,false)=>Some(Demand::Boot(member)),(false,true)=>Some(Demand::Shutdown(member)),_=>None};
    prop_assert_eq!(d,expected);
    drain(&mut c);
    prop_assert_eq!(c.holders(member),Some(after));
    for (j,active) in held.iter().enumerate(){prop_assert_eq!(c.ready(j),*active);}
}
}
}
