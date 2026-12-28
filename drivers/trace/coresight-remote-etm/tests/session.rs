//! Session lifecycle, cancellation and endpoint retirement.
use coresight_remote_etm::{
    Action, AssignEtr, AssignIds, Controller, Error, Fault, Invalid, LINUX, Owner, State, Wait,
    service,
};
use coresight_remote_etm_model::{Fault as Inject, Model, ModelConfig};
use hw::{
    Bound, NopHal,
    time::{ms, us},
};
use ipc::qmi::State as Phase;
use proptest::prelude::*;
use qrtr::{Address, Server};
use sim::{DMA_BASE, FlatRegs, Sim};

const FAST: Bound = Bound::new(ms(4), us(100));
fn server() -> Server {
    Server {
        service: service(7).unwrap(),
        address: Address::new(2, 0x4035),
    }
}
fn setup() -> (Controller, Model, Sim<FlatRegs>) {
    let h = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut c = Controller::new(7, FAST).unwrap();
    c.bind(&h, server()).unwrap();
    (c, Model::default(), h)
}
fn reply(m: &mut Model) {
    let mut bytes = vec![0; qmi::coresight::REPLY];
    let n = qmi::coresight::respond(&mut bytes, *m.peer.history.last().unwrap(), qmi::Status::OK)
        .unwrap();
    bytes.truncate(n);
    m.peer.incoming.push_back(bytes);
}
#[test]
fn discovery() {
    let h = NopHal;
    let mut c = Controller::new(7, LINUX).unwrap();
    let mut bad = server();
    bad.service = service(8).unwrap();
    assert_eq!(c.begin(&h, Action::Start), Err(Invalid::Server.into()));
    assert_eq!(c.bind(&h, bad), Err(Invalid::Server.into()));
    bad.service = c.service();
    bad.address = Address::control(1);
    assert_eq!(c.bind(&h, bad), Err(Invalid::Server.into()));
    c.bind(&h, server()).unwrap();
    c.bind(&h, server()).unwrap();
    bad.address = Address::new(9, 0x4043);
    assert_eq!(c.bind(&h, bad), Err(Invalid::Server.into()));
    assert!(!c.disconnect(&h, bad));
    assert_eq!(c.server(), Some(server()));
    assert!(c.disconnect(&h, server()));
    assert_eq!(c.server(), None);
    assert!(Controller::new(0, Bound::new(ms(1), ms(0))).is_err());
}
#[test]
fn pm() {
    let (mut c, mut m, h) = setup();
    for action in [
        Action::Start,
        Action::Suspend,
        Action::Resume,
        Action::Suspend,
        Action::Stop,
        Action::Stop,
    ] {
        h.run_within(ms(12), c.execute(&mut m, &h, action))
            .unwrap()
            .unwrap();
    }
    assert_eq!(m.peer.service.changes, [true, false, true, false]);
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.begin(&h, Action::Resume), Err(Invalid::State.into()));
}
#[test]
fn cancellations() {
    let (mut c, mut m, h) = setup();
    m.peer.busy = 10;
    c.begin(&h, Action::Start).unwrap();
    assert!(!c.poll(&mut m, &h).unwrap());
    c.cancel_unsent(&h).unwrap();
    assert_eq!(c.state(), State::Idle);
    assert_eq!(m.peer.history.len(), 0);
    m.peer.busy = 0;
    m.inject(Inject::Drop);
    assert!(
        h.run_within(ms(1), c.execute(&mut m, &h, Action::Start))
            .is_none()
    );
    assert_eq!(c.state(), State::Changing);
    assert_eq!(c.phase(), Phase::Waiting);
    assert_eq!(c.cancel_unsent(&h), Err(Invalid::State.into()));
    assert_eq!(c.begin(&h, Action::Start), Err(Invalid::State.into()));
    reply(&mut m);
    h.run_within(ms(6), c.finish(&mut m, &h)).unwrap().unwrap();
    assert_eq!(m.peer.history.len(), 1);
    assert_eq!(c.state(), State::Running);
}
#[test]
fn refusal() {
    let (mut c, mut m, h) = setup();
    for (action, expected) in [(Action::Start, State::Idle), (Action::Stop, State::Running)] {
        m.inject(Inject::Reject(12));
        let r = h.run_within(ms(6), c.execute(&mut m, &h, action)).unwrap();
        assert_eq!(r, Err(Fault::Rejected(qmi::Status::failure(12)).into()));
        assert_eq!(c.state(), expected);
        assert_eq!(m.peer.service.enabled, expected == State::Running);
        h.run_within(ms(6), c.execute(&mut m, &h, action))
            .unwrap()
            .unwrap();
    }
    assert_eq!(m.peer.service.changes, [true, false]);
}
#[test]
fn retire() {
    let (mut c, mut m, h) = setup();
    c.begin(&h, Action::Start).unwrap();
    assert!(c.disconnect(&h, server()));
    assert_eq!(c.state(), State::Detached);
    c.bind(&h, server()).unwrap();
    c.begin(&h, Action::Start).unwrap();
    assert!(!c.poll(&mut m, &h).unwrap());
    m.vanish();
    assert_eq!(c.poll(&mut m, &h), Err(Error::Gone));
    assert!(c.disconnect(&h, server()));
    assert_eq!(c.state(), State::Unknown);
    let mut fresh = Model::new(ModelConfig {
        enabled: true,
        busy: 0,
    });
    let mut replacement = server();
    replacement.address.port += 1;
    c.bind(&h, replacement).unwrap();
    assert_eq!(c.begin(&h, Action::Start), Err(Invalid::State.into()));
    assert!(!c.disconnect(&h, server()));
    h.run_within(ms(6), c.execute(&mut fresh, &h, Action::Stop))
        .unwrap()
        .unwrap();
    assert!(!fresh.peer.service.enabled);
    assert_eq!(c.state(), State::Stopped);
    c.reset(&h);
    assert_eq!(c.state(), State::Detached);
}
#[test]
fn pending() {
    let (mut c, mut m, h) = setup();
    m.inject(Inject::Stale);
    assert!(matches!(
        h.run_within(ms(12), c.execute(&mut m, &h, Action::Start))
            .unwrap(),
        Err(Error::Timeout {
            waiting_for: Wait::Set,
            ..
        })
    ));
    assert_eq!(c.phase(), Phase::Waiting);
    reply(&mut m);
    assert!(c.poll(&mut m, &h).unwrap());
    m.inject(Inject::Duplicate);
    h.run_within(ms(10), c.execute(&mut m, &h, Action::Stop))
        .unwrap()
        .unwrap();
    h.run_within(ms(10), c.execute(&mut m, &h, Action::Start))
        .unwrap()
        .unwrap();
    assert_eq!(m.peer.service.changes, [true, false, true]);
}
#[test]
fn malformed() {
    let (mut c, mut m, h) = setup();
    m.inject(Inject::Truncate);
    assert!(
        h.run_within(ms(10), c.execute(&mut m, &h, Action::Start))
            .unwrap()
            .is_err()
    );
    assert_eq!(c.phase(), Phase::Waiting);
    reply(&mut m);
    m.peer.incoming.front_mut().unwrap()[qmi::HEADER] = 1;
    assert!(matches!(
        c.poll(&mut m, &h),
        Err(Error::Device(Fault::Reply(_)))
    ));
    assert_eq!(c.state(), State::Unknown);
    h.run_within(ms(10), c.execute(&mut m, &h, Action::Stop))
        .unwrap()
        .unwrap();
    assert_eq!(m.peer.service.changes, [true, false]);
}
const ROUTER: AssignEtr = AssignEtr {
    etr: 1,
    owner: Owner::Modem,
    base: 0x8800_0000,
    size: 0x0200_0000,
};
#[test]
fn router_to_the_modem_and_back() {
    let (mut c, mut m, h) = setup();
    let ids = AssignIds {
        name: b"modem-etm0",
        ids: &[36],
    };
    h.run_within(ms(10), c.assign_router(&mut m, &h, ROUTER))
        .unwrap()
        .unwrap();
    h.run_within(ms(10), c.assign_ids(&mut m, &h, ids))
        .unwrap()
        .unwrap();
    assert_eq!(c.state(), State::Idle);
    h.run_within(ms(10), c.execute(&mut m, &h, Action::Start))
        .unwrap()
        .unwrap();
    // Not while trace flows into it.
    assert_eq!(c.begin_router(&h, ROUTER), Err(Invalid::State.into()));
    assert_eq!(c.begin_ids(&h, ids), Err(Invalid::State.into()));
    h.run_within(ms(10), c.execute(&mut m, &h, Action::Suspend))
        .unwrap()
        .unwrap();
    let back = AssignEtr {
        owner: Owner::Apps,
        ..ROUTER
    };
    m.inject(Inject::Reject(3));
    assert!(matches!(
        h.run_within(ms(10), c.assign_router(&mut m, &h, back))
            .unwrap(),
        Err(Error::Device(Fault::Rejected(_)))
    ));
    assert_eq!(c.state(), State::Suspended);
    h.run_within(ms(10), c.assign_router(&mut m, &h, back))
        .unwrap()
        .unwrap();
    assert_eq!(m.peer.service.routers, [ROUTER, back]);
    assert_eq!(m.peer.service.ids, [(b"modem-etm0".to_vec(), vec![36])]);
}
#[test]
fn a_router_nobody_confirmed() {
    let (mut c, mut m, h) = setup();
    assert!(
        c.begin_ids(
            &h,
            AssignIds {
                name: b"",
                ids: &[1]
            }
        )
        .is_err()
    );
    assert_eq!(c.state(), State::Idle);
    m.inject(Inject::Drop);
    assert!(
        h.run_within(ms(1), c.assign_router(&mut m, &h, ROUTER))
            .is_none()
    );
    assert_eq!(c.state(), State::Changing);
    assert!(c.disconnect(&h, server()));
    assert_eq!(c.state(), State::Unknown);
    let mut fresh = Model::default();
    c.bind(&h, server()).unwrap();
    assert_eq!(c.begin_router(&h, ROUTER), Err(Invalid::State.into()));
    h.run_within(ms(10), c.execute(&mut fresh, &h, Action::Stop))
        .unwrap()
        .unwrap();
    h.run_within(ms(10), c.assign_router(&mut fresh, &h, ROUTER))
        .unwrap()
        .unwrap();
    assert_eq!(fresh.peer.service.routers, [ROUTER]);
}
#[test]
fn futures() {
    let mut c = Controller::new(7, LINUX).unwrap();
    let mut m = Model::default();
    let h = NopHal;
    {
        let f = c.execute(&mut m, &h, Action::Start);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut m, &h);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn address(i in any::<u32>()){
        let key=service(i);
        prop_assert_eq!(key.is_ok(),i<=0x00ff_ffff);
        if let Ok(s)=key{
            prop_assert_eq!(s.qmi_parts(),(1,i));prop_assert_eq!(s.id,0x33);
        }
    }
    #[test]
    fn lifecycle(actions in prop::collection::vec((0u8..4,any::<bool>()),1..65)){
        let (mut c,mut m,h)=setup();
        for (id,fail) in actions{
            let action=[Action::Start,Action::Stop,Action::Suspend,Action::Resume][usize::from(id)];
            let was=c.state();
            let count=m.peer.history.len();
            m.inject(if fail{Inject::Reject(1)}else{Inject::Normal});
            let result=h.run_within(ms(10),c.execute(&mut m,&h,action)).unwrap();
            if result.is_err(){prop_assert_eq!(c.state(),was);}
            prop_assert_eq!(c.state()==State::Running,m.peer.service.enabled);
            prop_assert!(m.peer.history.len()<=count+1);
        }
    }
}

#[test]
fn lost_boot_before_or_after_publication() {
    for sent in [false, true] {
        let (mut ctl, model, h) = setup();
        let mut port = ipc_model::Boot::new(model, 5);
        port.port.peer.busy = usize::from(!sent);
        ctl.begin(&h, Action::Start).unwrap();
        assert!(!ctl.poll(&mut port, &h).unwrap());
        assert_eq!(port.port.peer.history.len(), usize::from(sent));
        port.generation = Some(6);
        assert_eq!(ctl.poll(&mut port, &h), Err(Error::Gone));
        assert!(ctl.disconnect(&h, server()));
        assert_eq!(
            ctl.state(),
            if sent {
                State::Unknown
            } else {
                State::Detached
            }
        );
        ctl.bind(&h, server()).unwrap();
        if sent {
            assert_eq!(ctl.begin(&h, Action::Start), Err(Invalid::State.into()));
        } else {
            assert_eq!(ctl.begin(&h, Action::Start), Ok(true));
            ctl.cancel_unsent(&h).unwrap();
        }
    }
}
