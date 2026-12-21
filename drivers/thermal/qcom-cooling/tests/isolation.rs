//! CPU thermal isolation across hotplug and suspend.
use proptest::prelude::*;
use qcom_cooling::{
    Invalid,
    isolation::{Action, Cpu},
};
#[test]
fn max_level() {
    let mut cpu = Cpu::new();
    assert_eq!(cpu.set(2), Err(Invalid::Level(2).into()));
    assert_eq!(cpu.set(1), Ok(true));
    assert_eq!(cpu.set(1), Ok(false));
    assert!(cpu.requested());
    assert_eq!(cpu.reconcile(true, false, Err), Err(Action::Isolate));
    assert!(!cpu.held());
    assert_eq!(cpu.action(true, false), Some(Action::Isolate));
    cpu.reconcile(true, false, |_| Ok::<_, ()>(())).unwrap();
    assert!(cpu.held());
    assert_eq!(cpu.action(true, false), None);
    assert_eq!(cpu.set(0), Ok(true));
    assert_eq!(cpu.reconcile(true, false, Err), Err(Action::Release));
    assert!(cpu.held());
    assert_eq!(cpu.action(true, false), Some(Action::Release));
    cpu.reconcile(true, false, |_| Ok::<_, ()>(())).unwrap();
    assert!(!cpu.held());
}
#[test]
fn hotplug() {
    let mut cpu = Cpu::new();
    let mut events = Vec::new();
    let mut execute = |a| {
        events.push(a);
        Ok::<_, ()>(())
    };
    cpu.set(1).unwrap();
    cpu.reconcile(true, false, &mut execute).unwrap();
    cpu.reconcile(false, false, &mut execute).unwrap();
    assert!(!cpu.allow_online(false));
    assert!(!cpu.allow_online(false));
    cpu.set(0).unwrap();
    assert_eq!(cpu.reconcile(false, false, Err), Err(Action::Online));
    cpu.reconcile(false, false, &mut execute).unwrap();
    cpu.reconcile(true, false, &mut execute).unwrap();
    assert_eq!(events, [Action::Isolate, Action::Release, Action::Online]);
    assert!(cpu.allow_online(false));
}
#[test]
fn suspend() {
    let mut cpu = Cpu::new();
    cpu.set(1).unwrap();
    assert!(!cpu.allow_online(false));
    assert!(cpu.allow_online(true));
    assert_eq!(cpu.action(true, true), None);
    cpu.reconcile(true, true, |_| Err(())).unwrap();
    assert_eq!(cpu.action(true, false), Some(Action::Isolate));
    cpu.reconcile(true, false, |_| Ok::<_, ()>(())).unwrap();
    assert_eq!(cpu.action(false, true), Some(Action::Release));
    cpu.reconcile(false, true, |_| Ok::<_, ()>(())).unwrap();
    cpu.set(0).unwrap();
    assert_eq!(cpu.action(false, false), None);
}
proptest! {
    #[test]
    fn ownership(events in proptest::collection::vec((any::<bool>(),any::<bool>(),any::<bool>(),any::<bool>()),0..64)){
        let mut cpu=Cpu::new();
        let mut balance=0i32;
        for (active,online,pm,fail) in events{
            cpu.set(u32::from(active)).unwrap();
            let status=cpu.reconcile(online,pm,|a|{
                if fail{return Err(());}
                balance+=match a{Action::Isolate=>1,Action::Release=>-1,Action::Online=>0};
                Ok(())
            });
            prop_assert_eq!(balance,i32::from(cpu.held()));
            if status.is_ok()&&!pm{prop_assert_eq!(cpu.held(),active&&online);}
        }
    }
}
