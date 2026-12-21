//! Ordered activation, restart grouping and fault recovery.
use hw::NopHal;
use proptest::prelude::*;
use qcom_ssr::{
    Action, Controller, Demand, Driven, Error, Event, Fault, Node, Phase, Protocol, Route, Stage,
    State,
};
const MON: Option<Protocol> = Some(Protocol::Ssctl);
const LINK: Route<'static> = Route {
    source: 0,
    peer: 1,
    label: b"link",
};
fn peers(active: bool) -> [Node<'static>; 2] {
    [
        Node::new(b"alpha", None, MON, active),
        Node::new(b"beta", None, MON, true),
    ]
}
fn run<'a>(c: &mut Controller<'a>, request: Demand) -> Vec<(usize, Action<'a>)> {
    let h = NopHal::new();
    c.begin(&h, request).unwrap();
    let mut log = Vec::new();
    while let Some(task) = c.next(&h).unwrap() {
        assert!(log.len() < 256);
        assert_eq!(c.next(&h), Ok(Some(task)));
        assert!(c.begin(&h, request).is_err());
        log.push((task.subject, task.action));
        c.complete(task.ticket).unwrap();
        assert!(c.complete(task.ticket).is_err());
    }
    assert_eq!(c.state(), State::Idle);
    log
}
fn event(from: usize, peer: usize, name: &'static [u8], stage: Stage) -> Action<'static> {
    Action::Event {
        from,
        peer,
        event: Event {
            name,
            stage,
            driven: Some(Driven::Forced),
        },
    }
}
fn local(stage: Stage) -> Action<'static> {
    Action::Local(Phase::Transition(stage))
}
#[test]
fn boot_replay_and_shutdown() {
    let mut nodes = peers(false);
    let mut c = Controller::new(&mut nodes, &[LINK]).unwrap();
    let log = run(&mut c, Demand::Boot(0));
    assert_eq!(
        log,
        [
            (0, event(0, 1, b"alpha", Stage::BeforePowerup)),
            (0, local(Stage::BeforePowerup)),
            (0, Action::Boot),
            (0, event(0, 1, b"alpha", Stage::AfterPowerup)),
            (0, event(1, 0, b"beta", Stage::AfterPowerup)),
            (0, local(Stage::AfterPowerup))
        ]
    );
    assert!(c.node(0).unwrap().online());
    let log = run(&mut c, Demand::Shutdown(0));
    assert_eq!(
        log,
        [
            (0, event(0, 1, b"alpha", Stage::BeforeShutdown)),
            (0, local(Stage::BeforeShutdown)),
            (0, Action::Shutdown),
            (0, Action::Stop { force_stop: false }),
            (0, event(0, 1, b"alpha", Stage::AfterShutdown)),
            (0, local(Stage::AfterShutdown)),
            (
                0,
                Action::Cleanup {
                    peer: 1,
                    label: b"link"
                }
            ),
            (0, Action::Release)
        ]
    );
    assert!(!c.node(0).unwrap().online());
    assert_eq!(c.node(0).unwrap().last(), Some(Stage::AfterShutdown));
}
#[test]
fn coupled_crash_barriers() {
    let mut nodes = [
        Node::new(b"a", Some(8), MON, true),
        Node::new(b"b", Some(8), MON, true),
        Node::new(b"c", Some(8), MON, false),
        Node::new(b"d", None, Some(Protocol::Legacy), true),
    ];
    let edges = [
        LINK,
        Route {
            source: 1,
            peer: 3,
            label: b"survivor",
        },
    ];
    let mut c = Controller::new(&mut nodes, &edges).unwrap();
    let log = run(&mut c, Demand::Crash(0));
    assert!(!log.iter().any(|(id, _)| *id >= 2));
    assert!(!log.contains(&(1, event(1, 0, b"b", Stage::BeforeShutdown))));
    assert!(log.contains(&(1, event(1, 3, b"b", Stage::BeforeShutdown))));
    assert!(!log.contains(&(1, event(1, 3, b"b", Stage::AfterShutdown))));
    assert!(
        !log.iter()
            .any(|(_, a)| matches!(a, Action::Shutdown | Action::Cleanup { peer: 1, .. }))
    );
    let local_actions: Vec<_> = log
        .into_iter()
        .filter(|(_, a)| !matches!(a, Action::Event { .. }))
        .collect();
    assert_eq!(
        local_actions,
        [
            (0, local(Stage::BeforeShutdown)),
            (1, local(Stage::BeforeShutdown)),
            (0, Action::Stop { force_stop: false }),
            (1, Action::Stop { force_stop: true }),
            (0, local(Stage::AfterShutdown)),
            (1, local(Stage::AfterShutdown)),
            (
                1,
                Action::Cleanup {
                    peer: 3,
                    label: b"survivor"
                }
            ),
            (0, Action::Local(Phase::Dump)),
            (1, Action::Local(Phase::Dump)),
            (0, Action::Dump),
            (1, Action::Dump),
            (0, Action::Release),
            (1, Action::Release),
            (0, local(Stage::BeforePowerup)),
            (1, local(Stage::BeforePowerup)),
            (0, Action::Boot),
            (1, Action::Boot),
            (0, local(Stage::AfterPowerup)),
            (1, local(Stage::AfterPowerup)),
        ]
    );
    assert!(c.node(0).unwrap().online() && c.node(1).unwrap().online());
    assert!(!c.node(2).unwrap().online());
}
#[test]
fn failed_boot_notifies_and_blocks() {
    let h = NopHal::new();
    let mut nodes = peers(false);
    let mut c = Controller::new(&mut nodes, &[LINK]).unwrap();
    c.begin(&h, Demand::Boot(0)).unwrap();
    let mut work = Vec::new();
    loop {
        let result = c.next(&h);
        if result == Err(Error::Device(Fault::Boot(0))) {
            break;
        }
        let t = result.unwrap().unwrap();
        if t.action == Action::Boot {
            c.powerup_failed(&h, t.ticket).unwrap();
            assert_eq!(c.state(), State::Failing);
        } else {
            if c.state() == State::Failing {
                work.push(t.action);
            }
            c.complete(t.ticket).unwrap();
        }
    }
    assert_eq!(
        work,
        [
            Action::Local(Phase::PowerupFailure),
            Action::Cleanup {
                peer: 1,
                label: b"link"
            }
        ]
    );
    assert_eq!(c.state(), State::Failed);
    assert!(c.next(&h).is_err());
    assert!(c.begin(&h, Demand::Boot(0)).is_err());
    assert!(c.recover(&h, &[false]).is_err());
    c.recover(&h, &[false, true]).unwrap();
    let _ = run(&mut c, Demand::Boot(0));
}
#[test]
fn abort_requires_external_reconciliation() {
    let h = NopHal::new();
    let mut nodes = peers(true);
    let mut c = Controller::new(&mut nodes, &[]).unwrap();
    assert!(c.begin(&h, Demand::Boot(0)).is_err());
    assert!(c.begin(&h, Demand::Restart(3)).is_err());
    c.begin(&h, Demand::Restart(0)).unwrap();
    let t = c.next(&h).unwrap().unwrap();
    assert!(c.powerup_failed(&h, t.ticket).is_err());
    c.abort(&h);
    assert!(c.complete(t.ticket).is_err());
    c.recover(&h, &[true, false]).unwrap();
    c.begin(&h, Demand::Shutdown(0)).unwrap();
    assert_ne!(c.next(&h).unwrap().unwrap().ticket, t.ticket);
    assert!(c.complete(t.ticket).is_err());
}
#[test]
fn invalid_membership() {
    assert!(Controller::new(&mut [], &[]).is_err());
    assert!(Controller::new(&mut [peers(false)[0]; 2], &[]).is_err());
    assert!(Controller::new(&mut peers(false), &[LINK, LINK]).is_err());
    for bad in [
        Route { peer: 0, ..LINK },
        Route { source: 2, ..LINK },
        Route {
            label: b"x\0",
            ..LINK
        },
    ] {
        assert!(Controller::new(&mut peers(false), &[bad]).is_err());
    }
}
proptest! {
 #[test]
 fn arbitrary_groups(active in any::<[bool;4]>(),group in any::<[bool;4]>(),restart in any::<bool>()){
 let mut online=active;
 online[0]=true;
 let names=[b"zero".as_slice(),b"one",b"two",b"three"];
 let mut nodes:[Node<'_>;4]=core::array::from_fn(|i|Node::new(names[i],Some(u16::from(group[i])),MON,online[i]));
 let mut c=Controller::new(&mut nodes,&[]).unwrap();
 let log=run(&mut c,if restart{Demand::Restart(0)}else{Demand::Crash(0)});
 let mut stopped=Vec::new();let mut booted=Vec::new();
 for &(i,ref action) in &log{
 match action{
 Action::Boot=>booted.push(i),
 Action::Stop{force_stop}=>{prop_assert!(booted.is_empty());prop_assert_eq!(*force_stop,i!=0||restart);stopped.push(i);}
 _=>(),
 }
 }
 let expected:Vec<_>=(0..4).filter(|&i|online[i]&&group[i]==group[0]).collect();
 prop_assert_eq!(&stopped,&expected);
 prop_assert_eq!(&booted,&expected);
 for (i,expected) in online.into_iter().enumerate(){prop_assert_eq!(c.node(i).unwrap().online(),expected);}
 }
}
