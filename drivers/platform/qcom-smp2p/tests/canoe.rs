//! What SM8850 adds: version 2 peers that are up first, their restart, and
//! the published power state.
mod common;
use common::world;
use hw::DmaBuffer;
use qcom_smem::Target;
use qcom_smp2p::{
    Config, Controller, Edges, Entry, Error, Event, Invalid, Name, Power, PowerState, State, power,
    sleep, wire,
};
use qcom_smp2p_model::{Peer, fixture::ROUTE, fixture::World};

const ENTRIES: [(&str, u32); 1] = [("state", 5)];

/// A SoCCP that was up before the application processor, at `version`.
fn early(version: u8, newest: u8) -> (World, Peer) {
    let mut w = world();
    let mut peer = w.peer();
    peer.version = version;
    for (name, level) in ENTRIES {
        peer.set(name, level);
    }
    w.s.with_bus(|b| peer.publish(b));
    let mut cfg = Config::v2(0, 2, 40, 41);
    cfg.newest = newest;
    w.c = Controller::new(w.ipc.doorbell(ROUTE).unwrap(), cfg).unwrap();
    w.c.watch(Name::new(b"state").unwrap(), Edges::both(0xff))
        .unwrap();
    let out = [Entry::new(b"control", 0).unwrap()];
    w.s.run(w.c.start(&w.s, &mut w.mem, &out)).unwrap();
    (w, peer)
}
fn service(w: &mut World) -> qcom_smp2p::Update {
    w.s.run(w.c.poll(&w.s, &mut w.mem)).unwrap().unwrap()
}

#[test]
fn levels_of_an_early_peer_are_not_edges() {
    for version in [1, 2] {
        let (mut w, mut peer) = early(version, 2);
        assert_eq!(w.c.version(), version);
        assert_eq!(w.c.value(0), Ok(Some(5)));
        assert_eq!(service(&mut w).pending, 0);
        assert_eq!(w.c.state(), State::Ready);
        peer.set("state", 6);
        w.signal(&peer);
        service(&mut w);
        assert_eq!(w.c.take(0), Ok(Some(Event { pins: 3, value: 6 })));
    }
}

/// The peer restarts with the same signals up. In version 1 that goes
/// unnoticed but for the acknowledgment. In version 2 they are edges again.
#[test]
fn a_restart_raises_standing_signals_again() {
    for (version, pins) in [(1, 0), (2, 5)] {
        let (mut w, mut peer) = early(version, 2);
        service(&mut w);
        peer.flags = 1;
        w.signal(&peer);
        let update = service(&mut w);
        assert_eq!(update.restart, Some(true));
        assert_eq!(w.c.take(0).unwrap().map_or(0, |e| e.pins), pins);
        // The phase is acknowledged now, so nothing repeats.
        let update = service(&mut w);
        assert_eq!((update.restart, update.pending), (None, 0));
    }
}

/// A peer that comes up later finds version 1 and has to come down to it.
#[test]
fn a_late_peer_negotiates_down() {
    let mut w = world();
    let cfg = Config::v2(0, 2, 40, 41);
    w.c = Controller::new(w.ipc.doorbell(ROUTE).unwrap(), cfg).unwrap();
    w.s.run(w.c.start(&w.s, &mut w.mem, &[])).unwrap();
    assert_eq!(w.c.version(), wire::VERSION);
    let mut peer = w.peer();
    peer.version = 2;
    w.signal(&peer);
    assert_eq!(w.s.run(w.c.poll(&w.s, &mut w.mem)), Ok(None));
    assert_eq!(w.c.state(), State::Waiting);
    peer.version = 1;
    w.signal(&peer);
    service(&mut w);
    assert_eq!(w.c.state(), State::Ready);
    let bad = Config { newest: 3, ..cfg };
    assert!(matches!(
        Controller::new(w.ipc.doorbell(ROUTE).unwrap(), bad),
        Err(Error::Invalid(Invalid::Config))
    ));
}

#[test]
fn power_state_record() {
    let mut w = world();
    let state =
        w.s.run(PowerState::start(&w.s, &mut w.mem, 0x1_0000_0002))
            .unwrap();
    let item =
        w.s.run(w.mem.get(&w.s, Target::Global, power::ITEM))
            .unwrap()
            .unwrap();
    let words = |w: &World| {
        w.s.with_bus(|b| {
            core::array::from_fn::<u32, 8, _>(|i| {
                b.read_u32_le(item.bus_addr().offset(4 * i as u64))
            })
        })
    };
    assert_eq!(words(&w), [1, 0, 1, 0, 2, 1, 0, 0]);
    let mem = w.mem.memory().unwrap();
    state.publish(&w.s, mem, Power::Suspend, 7).unwrap();
    assert_eq!(words(&w), [1, 0, 2, 0, 2, 1, 7, 0]);
    let mem = w.mem.memory().unwrap();
    state.publish(&w.s, mem, Power::Resume, 9).unwrap();
    assert_eq!(words(&w), [1, 0, 1, 0, 9, 0, 7, 0]);
    let mut other = hw::dma::HostDma::new([0u8; 64], hw::BusAddr(8));
    assert_eq!(other.len(), 64);
    assert_eq!(
        state.publish(&w.s, &mut other, Power::Resume, 9),
        Err(Error::Invalid(Invalid::Memory))
    );
}

#[test]
fn both_wake_edges() {
    let edges = sleep::Config::canoe(1).edges(Edges::default());
    assert_eq!(edges, Edges::both(1));
    let edges = sleep::Config::linux(1).edges(Edges::both(3));
    assert_eq!((edges.rising, edges.falling), (3, 2));
}
