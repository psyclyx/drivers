//! Late peer, feature negotiation, edge tracking and restart phases.
mod common;
use common::world;
use hw::{NopHal, dma::HostDma, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_smp2p::{
    Controller, Edges, Entry, Error, Event, Fault, Invalid, Name, State, Unsupported, Wait, wire,
};
use qcom_smp2p_model::Peer;
use qcom_smp2p_model::fixture::{LEN, ROUTE, World, fast};
use sim::DMA_BASE;
#[test]
fn late_peer_and_dynamic_names() {
    let mut w = world();
    assert_eq!(w.c.state(), State::Waiting);
    assert!(matches!(
        w.s.run(w.c.connect(&w.s, &mut w.mem)),
        Err(Error::Timeout {
            waiting_for: Wait::Peer,
            ..
        })
    ));
    let mut peer = w.peer();
    assert_eq!(w.s.run(w.c.poll(&w.s, &mut w.mem)), Ok(None));
    peer.set("unrelated", 0xff);
    peer.features = 3;
    w.signal(&peer);
    let update = w.s.run(w.c.connect(&w.s, &mut w.mem)).unwrap();
    assert_eq!(w.c.features(), 1);
    assert_eq!(update.present, 0);
    assert_eq!(w.c.value(0), Ok(None));
    peer.set("state", 0x13);
    w.signal(&peer);
    let update = w.c.on_irq(&w.s, w.mem.memory().unwrap()).unwrap().unwrap();
    assert_eq!((update.present, update.pending), (1, 1));
    assert_eq!(w.c.value(0), Ok(Some(0x13)));
    assert_eq!(
        w.c.take(0),
        Ok(Some(Event {
            pins: 3,
            value: 0x13
        }))
    );
    assert_eq!(w.c.take(0), Ok(None));
    peer.set("state", 0x12);
    w.signal(&peer);
    w.c.on_irq(&w.s, w.mem.memory().unwrap()).unwrap();
    assert_eq!(w.c.take(0).unwrap().unwrap().pins, 1);
    w.c.configure(
        0,
        Edges {
            rising: 3,
            falling: 0,
            enabled: 1,
        },
    )
    .unwrap();
    w.c.retrigger(0, 3).unwrap();
    w.c.on_irq(&w.s, w.mem.memory().unwrap()).unwrap();
    assert_eq!(w.c.take(0), Ok(None));
    w.c.configure(0, Edges::both(3)).unwrap();
    w.c.on_irq(&w.s, w.mem.memory().unwrap()).unwrap();
    assert_eq!(w.c.take(0).unwrap().unwrap().pins, 3);
}
#[test]
fn signaling_is_change_driven_and_preserves_neighbors() {
    let mut w = world();
    let output = w.c.items().0.unwrap();
    assert_eq!(w.s.with_device(|m, _| m.ipcc.sent.clone()), [ROUTE]);
    assert_eq!(
        w.c.update(&w.s, w.mem.memory().unwrap(), 0, 3, 0x80),
        Ok(16)
    );
    assert_eq!(w.s.with_device(|m, _| m.ipcc.sent.len()), 1);
    assert_eq!(
        w.c.update(&w.s, w.mem.memory().unwrap(), 0, 7, 0xff),
        Ok(23)
    );
    assert_eq!(w.s.with_device(|m, _| m.ipcc.sent.len()), 2);
    assert_eq!(w.s.with_bus(|b| Peer::output(b, output, 0)), 23);
    assert_eq!(
        w.c.update(&w.s, w.mem.memory().unwrap(), 1, 7, 2),
        Err(Error::Invalid(Invalid::Index))
    );
    w.c.stop(&w.s, w.mem.memory().unwrap()).unwrap();
    assert_eq!(
        w.s.with_bus(|b| b.read_u32_le(output.bus_addr().offset(12))),
        16
    );
    assert_eq!(w.c.state(), State::Stopped);
    let entry = Entry::new(b"status", 0).unwrap();
    assert_eq!(
        w.s.run(w.c.start(&w.s, &mut w.mem, &[entry, entry])),
        Err(Error::Invalid(Invalid::Name))
    );
    w.s.run(w.c.start(&w.s, &mut w.mem, &[entry])).unwrap();
    assert_eq!(w.c.items().0, Some(output));
    assert_eq!(w.s.with_bus(|b| Peer::output(b, output, 0)), 0);
}
#[test]
fn restart_round_trip_and_version_loss() {
    let mut w = world();
    let mut peer = w.peer();
    peer.flags = 1;
    peer.set("state", 4);
    w.signal(&peer);
    let update = w.s.run(w.c.connect(&w.s, &mut w.mem)).unwrap();
    let out = w.c.items().0.unwrap();
    assert_eq!((update.restart, update.pending), (Some(true), 1));
    assert_eq!(w.s.with_bus(|b| Peer::status(b, out)), (1, 2));
    w.c.restart_done(&w.s, w.mem.memory().unwrap(), true)
        .unwrap();
    assert!(
        !w.c.on_irq(&w.s, w.mem.memory().unwrap())
            .unwrap()
            .unwrap()
            .acknowledged
    );
    peer.flags = 2;
    w.signal(&peer);
    let next = w.c.on_irq(&w.s, w.mem.memory().unwrap()).unwrap().unwrap();
    assert!(next.acknowledged);
    assert_eq!(next.restart, Some(false));
    assert_eq!(w.s.with_bus(|b| Peer::status(b, out)), (1, 1));
    peer.version = 0;
    w.signal(&peer);
    assert_eq!(w.c.on_irq(&w.s, w.mem.memory().unwrap()), Ok(None));
    assert_eq!(w.c.state(), State::Waiting);
    assert_eq!(w.c.take(0), Ok(None));
    peer.version = 1;
    peer.features = 0;
    peer.flags = 1;
    w.signal(&peer);
    let update = w.s.run(w.c.connect(&w.s, &mut w.mem)).unwrap();
    assert_eq!(update.restart, None);
    assert_eq!(w.c.features(), 0);
    assert_eq!(
        w.c.restart_done(&w.s, w.mem.memory().unwrap(), true),
        Err(Error::Invalid(Invalid::State))
    );
}
#[test]
fn peer_corruption_and_bad_names() {
    for name in [&b""[..], b"zero\0byte", b"1234567890123456"] {
        assert_eq!(Name::new(name), Err(Error::Invalid(Invalid::Name)));
    }
    let mut w = world();
    let mut peer = w.peer();
    peer.version = 2;
    w.signal(&peer);
    assert_eq!(
        w.s.run(w.c.poll(&w.s, &mut w.mem)),
        Err(Error::Unsupported(Unsupported::Version(2)))
    );
    peer.version = 1;
    peer.local = 3;
    w.signal(&peer);
    assert_eq!(
        w.s.run(w.c.poll(&w.s, &mut w.mem)),
        Err(Error::Device(Fault::Header))
    );
    peer.local = 2;
    peer.entries = vec![("state".into(), 2), ("state".into(), 3)];
    w.signal(&peer);
    assert_eq!(
        w.s.run(w.c.poll(&w.s, &mut w.mem)),
        Err(Error::Device(Fault::Entries))
    );
    w.s.with_bus(|b| b.write(peer.item.bus_addr().offset(14), &17u16.to_le_bytes()));
    assert_eq!(
        w.s.run(w.c.poll(&w.s, &mut w.mem)),
        Err(Error::Device(Fault::Entries))
    );
}
#[test]
fn futures() {
    let h = NopHal;
    let mut ipcc = qcom_ipcc::Controller::new(ZeroMmio, qcom_ipcc::Config::MPROC).unwrap();
    ipcc.start(&h).unwrap();
    let mut c = Controller::new(ipcc.doorbell(ROUTE).unwrap(), fast()).unwrap();
    let mut memory = qcom_smem::Controller::new(
        ZeroMmio,
        HostDma::new([0; LEN], DMA_BASE),
        qcom_smem::Config::APPS,
    )
    .unwrap();
    {
        let f = c.start(&h, &mut memory, &[]);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.poll(&h, &mut memory);
        hw::testing::assert_send(&f);
        println!("poll {}", size_of_val(&f));
    }
    {
        let f = c.connect(&h, &mut memory);
        hw::testing::assert_send(&f);
        println!("connect {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn active_edges_match_pin_model(before in any::<u32>(),now in any::<u32>(),rising in any::<u32>(),falling in any::<u32>(),enabled in any::<u32>(),force in any::<u32>()){
let e=Edges{rising,falling,enabled};
let mut expected=0u32;
for bit in 0..32{
let mask=1u32<<bit;
let level=now&mask;
if enabled&mask!=0&&(before&mask!=level||force&mask!=0)&&(if level==0{falling}else{rising})&mask!=0{expected|=mask;}
}
prop_assert_eq!(e.active(before,now,force),expected);
}
#[test]
fn encoded_sample(level in any::<u32>(),features in 0u32..=0xff_ffff){
let mut b=[0u8;wire::SIZE];
b[..4].copy_from_slice(b"$SMP");
b[4..8].copy_from_slice(&((features<<8)|1).to_le_bytes());
b[8]=3;b[12]=16;b[14]=1;b[20]=b'x';
b[36..40].copy_from_slice(&level.to_le_bytes());
let mem=HostDma::new(b,DMA_BASE);
let snap=wire::Snapshot::read(&mem,&NopHal,0,3).unwrap().unwrap();
prop_assert_eq!(snap.features,features);
prop_assert_eq!(snap.value(Name::new(b"x").unwrap()),Some(level));
}
}

#[test]
fn bound_client_takes_latched_edges_and_publishes() {
    use ipc::Signals;
    let mut w = world();
    assert!(w.c.port(&mut w.mem, 1, 0).is_err());
    assert!(w.c.port(&mut w.mem, 0, 1).is_err());
    {
        let mut signals = w.c.port(&mut w.mem, 0, 0).unwrap();
        assert_eq!(w.s.run(signals.take(&w.s)), Ok(0));
        assert_eq!(signals.update(&w.s, 3, 1), Ok(17));
    }
    let mut peer = w.peer();
    peer.set("state", 0x13);
    w.signal(&peer);
    {
        let mut signals = w.c.port(&mut w.mem, 0, 0).unwrap();
        assert_eq!(w.s.run(signals.take(&w.s)), Ok(3));
        assert_eq!(w.s.run(signals.take(&w.s)), Ok(0));
    }
    let output = w.c.items().0.unwrap();
    assert_eq!(w.s.with_bus(|b| Peer::output(b, output, 0)), 17);
    assert_eq!(w.c.value(0), Ok(Some(0x13)));
}

#[test]
fn transport_faults_are_independent() {
    use qcom_smp2p_model::{Fault as Inject, ModelConfig};
    let mut cfg = ModelConfig::default();
    cfg.lock.owner = 7;
    cfg.lock.busy_reads = 2;
    let mut w = common::world_with(cfg);
    let irq = w.ipc.irq_handle().unwrap();
    // This signal lies outside the MPROC binding. It must be consumed,
    // leaving the real wake signal available even if the lock is contended.
    let bad = qcom_ipcc::Route::new(3, 17).packed();
    w.s.with_device(|dev, _| {
        assert_eq!(dev.config().lock.owner, 7);
        dev.raise(ROUTE);
        dev.inject(Inject::Signal(Some(qcom_ipcc_model::Fault::Unexpected(
            bad,
        ))));
        dev.inject(Inject::Lock(qcom_smem_model::Fault::Race(7)));
    });
    assert_eq!(
        irq.take_irq(),
        Err(qcom_ipcc::Error::Device(qcom_ipcc::Fault::Signal(bad)))
    );
    let _peer = w.peer();
    assert_eq!(irq.take_irq(), Ok(Some(ROUTE)));
    assert!(!w.s.irq_asserted());
    w.s.with_device(|dev, _| dev.vanish());
    assert_eq!(irq.take_irq(), Err(qcom_ipcc::Error::Gone));
}

#[test]
fn input_only_loan_survives_late_publication_and_preserves_other_pins() {
    use ipc::Signals;
    let name = qcom_smp2p::Name::new(b"inbound").unwrap();
    let mut w = World::new(
        qcom_smp2p_model::ModelConfig::default(),
        name,
        qcom_smp2p::Edges::both(0xff),
        &[],
    );
    assert!(w.c.port(&mut w.mem, 0, 0).is_err());
    assert!(w.c.input(&mut w.mem, 1, 0xff).is_err());
    {
        let mut port = w.c.input(&mut w.mem, 0, 12).unwrap();
        assert_eq!(w.s.run(port.take(&w.s)), Ok(0));
        assert!(port.update(&w.s, 0, 0).is_err());
        assert!(port.update(&w.s, 4, 4).is_err());
    }
    let mut peer = w.peer();
    peer.set("inbound", 0x86);
    w.signal(&peer);
    {
        let mut port = w.c.input(&mut w.mem, 0, 12).unwrap();
        assert_eq!(w.s.run(port.take(&w.s)), Ok(4));
        assert_eq!(w.s.run(port.take(&w.s)), Ok(0));
    }
    assert_eq!(w.c.take(0).unwrap().unwrap().pins, 0x82);
}
