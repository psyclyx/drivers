//! Provider order, shared client ownership and idle release.
use clock::Demand;
use hw::{NopHal, time::ms};
use interconnect::Bandwidth;
use proptest::prelude::*;
use qcom_ce_power::{
    Client, Clock, Clocks, Config, Controller, Error, Invalid, Line, Order, Recovery, State,
    Timeouts, Vote, plan::HOST,
};
use qcom_ce_power_model::{Model, Port};
use sim::{DMA_BASE, FlatRegs, Sim};
fn setting(order: Order) -> Config<u16> {
    let mut cfg = Config::host(Clocks::branches(Clock::rate(2, 450), 3, 4));
    if order != Order::Secure {
        cfg.clocks.source = Some(Clock::rate(1, 240));
    }
    cfg.order = order;
    cfg
}
fn clock(id: u16, demand: Demand) -> Vote<u16> {
    Vote::Clock(Clock { id, demand })
}
fn off(id: u16) -> Vote<u16> {
    clock(id, Demand::Off)
}
#[test]
fn provider_order_matches_protocol() {
    let source = clock(1, Demand::Rate(240));
    let core = clock(2, Demand::Rate(450));
    let interface = clock(3, Demand::Gate);
    let bus = clock(4, Demand::Gate);
    let path = Vote::Path(HOST);
    let withdraw = Vote::Path(Bandwidth::ZERO);
    for (order, want) in [
        (
            Order::Host,
            vec![
                source,
                core,
                interface,
                bus,
                path,
                withdraw,
                off(4),
                off(3),
                off(2),
                off(1),
            ],
        ),
        (
            Order::BusFirst,
            vec![
                path,
                source,
                core,
                interface,
                bus,
                off(4),
                off(3),
                off(2),
                off(1),
                withdraw,
            ],
        ),
        (
            Order::Secure,
            vec![core, interface, bus, path, off(3), off(2), off(4), withdraw],
        ),
    ] {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut c = Controller::new(setting(order)).unwrap();
        let mut m = Model::default();
        let user = Client::new(31).unwrap();
        assert_eq!(c.config().order, order);
        c.acquire(&h, user).unwrap();
        assert_eq!(c.state(), State::Changing);
        assert!(!c.ready(user));
        assert_eq!(c.granted(Line::Core), Some(false));
        h.run(m.apply(&h, &mut c)).unwrap();
        assert!(c.ready(user));
        assert_eq!(c.granted(Line::Core), Some(true));
        assert_eq!(
            c.granted(Line::Source),
            if order == Order::Secure {
                None
            } else {
                Some(true)
            }
        );
        assert_eq!(m.path(), Bandwidth::kbps(393_600, 393_600));
        c.release(&h, user).unwrap();
        assert!(c.held(user) && !c.ready(user));
        h.run(m.apply(&h, &mut c)).unwrap();
        assert!(m.idle());
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(m.trace, want);
    }
}
#[test]
fn alias_retains_maximum_rate_until_last_logical_release() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::<u16>::default();
    let mut cfg = Config::secure(Clocks::branches(Clock::rate(1, 777), 7, 7));
    let mut c = Controller::new(cfg).unwrap();
    let user = Client::new(2).unwrap();
    c.acquire(&h, user).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    c.release(&h, user).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(
        m.trace,
        [
            clock(1, Demand::Rate(777)),
            clock(7, Demand::Gate),
            off(1),
            off(7)
        ]
    );
    cfg.clocks.source = Some(Clock::rate(1, 990));
    cfg.order = Order::Host;
    let mut c = Controller::new(cfg).unwrap();
    c.acquire(&h, user).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(m.clock(1), Demand::Rate(990));
    c.release(&h, user).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(
        &m.trace[4..],
        [
            clock(1, Demand::Rate(990)),
            clock(7, Demand::Gate),
            off(7),
            off(1)
        ]
    );
}
#[test]
fn release_timer_renews_and_quiesce_cancels() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c =
        Controller::new(Config::scaled(Clocks::<u16>::NONE, HOST, Timeouts::LINUX)).unwrap();
    let mut m = Model::default();
    let user = Client::new(0).unwrap();
    let peer = Client::new(1).unwrap();
    assert_eq!(c.release(&h, user), Err(Error::Invalid(Invalid::Owner)));
    c.acquire(&h, user).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    c.acquire(&h, user).unwrap();
    assert_eq!(c.users(), 1);
    c.acquire(&h, peer).unwrap();
    assert_eq!(c.users(), 2);
    c.release(&h, user).unwrap();
    assert_eq!(c.deadline(), None);
    assert_eq!(c.stop(&h), Err(Error::Invalid(Invalid::Held)));
    c.release(&h, peer).unwrap();
    assert_eq!(c.state(), State::Idle);
    let due = c.deadline().unwrap();
    h.advance(ms(1999));
    c.tick(&h).unwrap();
    assert_eq!(c.deadline(), Some(due));
    c.acquire(&h, peer).unwrap();
    h.advance(ms(1));
    c.tick(&h).unwrap();
    assert!(c.ready(peer));
    c.release(&h, peer).unwrap();
    assert_eq!(c.deadline(), Some(due + ms(2000)));
    h.advance(ms(2000));
    c.tick(&h).unwrap();
    assert_eq!(m.trace, [Vote::Path(HOST)]);
    h.run(m.apply(&h, &mut c)).unwrap();
    assert!(m.idle());
    c.acquire(&h, peer).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    c.release(&h, peer).unwrap();
    c.stop(&h).unwrap();
    assert_eq!(c.deadline(), None);
    h.run(m.apply(&h, &mut c)).unwrap();
    assert!(m.idle());
}
/// linux: qcedev_control_clocks with `qcom,no-clock-support`.
#[test]
fn canoe_votes_only_for_the_path() {
    let h = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut c = Controller::new(Config::<u16>::SM8850).unwrap();
    let mut m = Model::default();
    let client = Client::new(0).unwrap();
    c.acquire(&h, client).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert!(c.ready(client));
    c.release(&h, client).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(
        m.trace,
        [
            Vote::Path(Bandwidth::kbps(384, 384)),
            Vote::Path(Bandwidth::ZERO)
        ]
    );
}
#[test]
fn invalid_bindings_and_operations_do_not_touch_providers() {
    let empty = Config::secure(Clocks::<u16>::NONE);
    for (cfg, err) in [
        (empty, Invalid::Empty),
        (
            Config {
                bandwidth: Some(Bandwidth::ZERO),
                ..empty
            },
            Invalid::Bandwidth,
        ),
        (
            Config::secure(Clocks::source(Clock::gate(1))),
            Invalid::Source,
        ),
        (
            Config::host(Clocks::source(Clock::rate(1, 0))),
            Invalid::Demand,
        ),
        (
            Config::host(Clocks::source(Clock {
                id: 2,
                demand: Demand::Off,
            })),
            Invalid::Demand,
        ),
    ] {
        assert!(matches!(Controller::new(cfg),Err(Error::Invalid(e)) if e==err));
    }
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::host(Clocks::source(Clock::rate(2, 440)))).unwrap();
    let mut m = Model::<u16>::default();
    let user = Client::new(31).unwrap();
    assert_eq!(
        c.recover(&h, Recovery::Apply),
        Err(Error::Invalid(Invalid::Transition))
    );
    c.acquire(&h, user).unwrap();
    assert_eq!(c.acquire(&h, user), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(c.stop(&h), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(
        h.run(c.path(&mut m, &mut Port, &h)),
        Err(Error::Invalid(Invalid::Provider))
    );
    assert_eq!(m.trace.len(), 0);
    h.run(c.clock(&mut m, &mut Port, &h)).unwrap();
    assert_eq!(
        h.run(c.clock(&mut m, &mut Port, &h)),
        Err(Error::Invalid(Invalid::Provider))
    );
    assert_eq!(m.trace.len(), 1);
    c.recover(&h, Recovery::Restore).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert_eq!(m.trace.len(), 2);
    assert!(m.idle());
}
#[test]
fn send() {
    let mut c = Controller::new(setting(Order::Host)).unwrap();
    let mut m = Model::default();
    let mut port = Port;
    {
        let f = c.clock(&mut m, &mut port, &NopHal);
        hw::testing::assert_send(&f);
        println!("clock {}", size_of_val(&f));
    }
    {
        let f = c.path(&mut m, &mut port, &NopHal);
        hw::testing::assert_send(&f);
        println!("path {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn client_range(slot in any::<u8>()){
        let c=Client::new(slot);
        prop_assert_eq!(c.is_some(),slot<32);
        if let Some(c)=c{prop_assert_eq!(c.slot(),slot);}
    }
    #[test]
    fn duplicate_ids(ids in prop::array::uniform4(0u16..4),rates in prop::array::uniform4(1u64..=u64::MAX),early in any::<bool>()){
        let h=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut cfg=setting(if early{Order::BusFirst}else{Order::Host});
        let [source,core,interface,bus]=core::array::from_fn(|i|Some(Clock::rate(ids[i],rates[i])));
        cfg.clocks=Clocks{source,core,interface,bus};
        let mut c=Controller::new(cfg).unwrap();
        let mut m=Model::default();
        let user=Client::new(31).unwrap();
        c.acquire(&h,user).unwrap();
        h.run(m.apply(&h,&mut c)).unwrap();
        let mut count=0;
        for id in 0..4{
            let hz=ids.iter().zip(rates).filter_map(|(&i,hz)|(id==i).then_some(hz)).max();
            prop_assert_eq!(m.clock(id),hz.map_or(Demand::Off,Demand::Rate));
            count+=usize::from(hz.is_some());
        }
        prop_assert_eq!(m.trace.len(),count+1);
        c.release(&h,user).unwrap();
        h.run(m.apply(&h,&mut c)).unwrap();
        prop_assert_eq!(m.trace.len(),(count+1)*2);
        prop_assert!(m.idle());
    }
}
