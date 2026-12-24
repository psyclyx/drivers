//! Addressing, slicing, timing and cancellation against the bus model.
use hw::{Kind, NopHal, testing::assert_send, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use slimbus::{
    Access, Action, Bus, Client, Command, Disconnect, Element, Elemental, Error, Fault, Flow,
    Format, Framer, Invalid, Logical, Manager, Operation, Route, Schedule, Space, State, Stream,
    Timing, Transport, schedule, wire,
};
use slimbus_model::{Event, Fault as Inject, Model, ModelConfig};

const EA: Elemental = Elemental::new(0x64a, 0x5ab, 0x77, 3);
const ROUTES: [Route; 2] = [
    Route {
        port: 3,
        channel: 66,
    },
    Route {
        port: 7,
        channel: 90,
    },
];
fn addr() -> Logical {
    Logical::new(0x0d).unwrap()
}
fn manager() -> Model {
    let mut m = Model::default();
    m.attach(EA, addr()).information.insert(0x803, 0xdd);
    m
}
fn schedule() -> Schedule {
    Schedule::new(
        ModelConfig::default().framer,
        Flow::Sink,
        Format::pcm(44_100, 16),
    )
    .unwrap()
}
fn stream(order: Disconnect) -> Stream<2> {
    Stream::new(addr(), schedule(), &ROUTES, order).unwrap()
}
#[test]
fn resolve_and_exchange() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = manager();
    assert_eq!(EA.0, [3, 0x77, 0xab, 5, 0x4a, 6]);
    assert!(Logical::new(wire::MANAGER).is_err());
    assert_eq!(s.run(m.resolve(&s, EA)), Ok(Some(addr())));
    assert_eq!(s.run(m.resolve(&s, Elemental([1; 6]))), Ok(None));
    let mut old = [0];
    let access = Access::exchange(Space::Information, 0x803, &[0x91], &mut old).unwrap();
    assert_eq!(access.operation(), Operation::RequestClearInformation);
    assert_eq!(access.operation().reply(), Some(0x24));
    assert_eq!(access.element().code(), 0x8038);
    s.run(m.transfer(&s, addr(), access)).unwrap();
    assert_eq!(old, [0xdd]);
    assert_eq!(m.device(addr()).unwrap().information[&0x803], 0x4c);
    let c = Client(addr());
    assert_eq!(s.run(c.read(&mut m, &s, 0x803)), Ok(0));
    s.run(c.write(&mut m, &s, 0x803, 0xab)).unwrap();
    assert_eq!(s.run(c.update(&mut m, &s, 0x803, 0x0f, 0x44)), Ok(0xa4));
    let access = Access::exchange(Space::Value, 0x803, &[0x73], &mut old).unwrap();
    assert_eq!(access.operation().reply(), Some(0x64));
    s.run(m.transfer(&s, addr(), access)).unwrap();
    assert_eq!(old, [0xa4]);
    let n = m.events.len();
    assert_eq!(s.run(c.update(&mut m, &s, 0x803, 0x0c, 0x40)), Ok(0x73));
    assert_eq!(m.events.len(), n + 1);
}
#[test]
fn byte_access_checks_before_publication() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = manager();
    for n in [0, 5, 7, 9, 10, 11, 13, 14, 15, 17, usize::MAX] {
        assert!(Element::new(0, n).is_err());
    }
    assert_eq!(Element::decode(0xbff9), Err(Invalid::Range.into()));
    assert_eq!(Element::decode(1), Err(Invalid::Code.into()));
    assert!(Access::exchange(Space::Value, 0, &[0], &mut [0; 2]).is_err());
    let c = Client(addr());
    assert_eq!(
        s.run(c.write_bytes(&mut m, &s, Space::Value, 0xbef, &[3; 18])),
        Err(Invalid::Range.into())
    );
    assert_eq!(
        s.run(c.read_bytes(&mut m, &s, Space::Information, 0xc00, &mut [0])),
        Err(Invalid::Range.into())
    );
    assert_eq!(m.events.len(), 0);
    s.run(c.write_bytes(&mut m, &s, Space::Value, 0xbe1, &[0x55; 31]))
        .unwrap();
    let lengths = m
        .events
        .iter()
        .map(|e| {
            if let Event::Transfer(_, _, x, _) = e {
                x.bytes()
            } else {
                0
            }
        })
        .collect::<Vec<_>>();
    assert_eq!(lengths, [16, 12, 3]);
    assert_eq!(m.device(addr()).unwrap().values.len(), 31);
    let mut out = [0; 31];
    s.run(c.read_bytes(&mut m, &s, Space::Value, 0xbe1, &mut out))
        .unwrap();
    assert_eq!(out, [0x55; 31]);
}
#[test]
fn natural_and_fractional_rates() {
    let f = Framer::new(24_576_000).unwrap();
    assert!(Framer::new(0).is_err());
    assert_eq!(f.message_slots(16_000), 1);
    assert_eq!(f.message_slots(16_001), 2);
    let mut fmt = Format::pcm(48_000, 16);
    let a = Schedule::new(f, Flow::Source, fmt).unwrap();
    assert_eq!((a.presence(), a.coefficient(), a.exponent()), (3, 3, 2));
    assert_eq!(
        (a.segment_slots(), a.multiplier(), a.interval()),
        (4, 12, 128)
    );
    assert_eq!(a.distribution(2), Ok(0xc82));
    assert!(a.distribution(125).is_err());
    let b = Schedule::new(f, Flow::Sink, Format::pcm(8_000, 16)).unwrap();
    assert_eq!(b.distribution(0x20b), Ok(0x90b));
    assert_eq!(b.transport(), Transport::Iso);
    fmt.rate = 44_100;
    let c = Schedule::new(f, Flow::Source, fmt).unwrap();
    assert_eq!(
        (c.transport(), c.presence(), c.cost(2)),
        (Transport::Pulled, 0xb, Ok(120))
    );
    assert_eq!(schedule().transport(), Transport::Pushed);
    fmt.timing = Timing::HardIso;
    assert_eq!(
        Schedule::new(f, Flow::Sink, fmt),
        Err(Invalid::Timing.into())
    );
    let other = Framer::new(22_579_200).unwrap();
    assert_eq!(
        Schedule::new(other, Flow::Sink, fmt).unwrap().multiplier(),
        12
    );
    fmt.bits = 17;
    assert_eq!(
        Schedule::new(other, Flow::Sink, fmt),
        Err(Invalid::Width.into())
    );
    fmt.bits = 124;
    fmt.timing = Timing::Pushed;
    assert_eq!(
        Schedule::new(other, Flow::Sink, fmt),
        Err(Invalid::Width.into())
    );
    fmt.bits = 16;
    fmt.rate = 24_001;
    assert_eq!(
        Schedule::new(other, Flow::Sink, fmt),
        Err(Invalid::Rate.into())
    );
}
#[test]
fn routes_are_exclusive_and_bounded() {
    for bad in [
        Route {
            port: 3,
            channel: 67,
        },
        Route {
            port: 5,
            channel: 66,
        },
        Route {
            port: 32,
            channel: 50,
        },
    ] {
        assert_eq!(
            Stream::<2>::new(addr(), schedule(), &[ROUTES[0], bad], Disconnect::Last).unwrap_err(),
            Invalid::Route.into()
        );
    }
    assert!(Stream::<1>::new(addr(), schedule(), &ROUTES, Disconnect::First).is_err());
    assert_eq!(schedule().cost(26), Err(Invalid::Capacity.into()));
    assert_eq!(schedule().cost(0), Err(Invalid::Count.into()));
}
#[test]
fn stereo_group_start_pause_resume_and_stop() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for order in [Disconnect::First, Disconnect::Last, Disconnect::Implied] {
        let mut m = manager();
        let mut group = stream(order);
        assert_eq!(s.run(group.pause(&mut m, &s)), Err(Invalid::State.into()));
        s.run(group.start(&mut m, &s)).unwrap();
        assert_eq!(m.used(), 120);
        assert_eq!(s.run(group.start(&mut m, &s)), Err(Invalid::State.into()));
        for route in ROUTES {
            assert_eq!(
                m.port(addr(), route.port),
                Some((Flow::Sink, route.channel))
            );
            assert!(m.channel(addr(), route.channel).unwrap().active);
        }
        s.run(group.pause(&mut m, &s)).unwrap();
        assert_eq!(m.used(), 120);
        assert!(!m.channel(addr(), 66).unwrap().active);
        s.run(group.resume(&mut m, &s)).unwrap();
        assert!(m.channel(addr(), 66).unwrap().active);
        m.events.clear();
        s.run(group.stop(&mut m, &s)).unwrap();
        assert_eq!(group.state(), State::Stopped);
        assert_eq!(m.used(), 0);
        assert_eq!(m.port(addr(), 7), None);
        assert_eq!(
            matches!(m.events[0], Event::Disconnect(_)),
            order == Disconnect::First
        );
        assert_eq!(
            matches!(m.events[0], Event::Manage(_, _, Action::Remove)),
            order != Disconnect::First
        );
        s.run(group.stop(&mut m, &s)).unwrap();
        let requests = if order == Disconnect::Implied { 2 } else { 4 };
        assert_eq!(m.events.len(), requests);
        s.run(group.start(&mut m, &s)).unwrap();
        s.run(group.stop(&mut m, &s)).unwrap();
    }
}
#[test]
fn overbooking_never_replaces_a_live_schedule() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = manager();
    let other = Logical::new(3).unwrap();
    m.attach(Elemental([2; 6]), other);
    let mut a = stream(Disconnect::First);
    s.run(a.start(&mut m, &s)).unwrap();
    let commit = Command::Reconfigure { owner: other };
    s.run(m.command(
        &s,
        Command::Reserve {
            owner: other,
            slots: 1300,
        },
    ))
    .unwrap();
    assert_eq!(m.slots(other), 0);
    s.run(m.command(&s, commit)).unwrap();
    assert_eq!(m.used(), 1420);
    m.change(Command::Reserve {
        owner: other,
        slots: 1400,
    })
    .unwrap();
    assert_eq!(m.change(commit), Err(Kind::Device));
    assert_eq!(m.used(), 1420);
    s.run(a.stop(&mut m, &s)).unwrap();
    m.change(commit).unwrap();
    assert_eq!(m.used(), 1400);
}
#[test]
fn partial_start_and_lost_commit_rollback() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let last = (0..4).map(|i| (Disconnect::Last, i));
    // It stops with the first two requests.
    let implied = (0..2).map(|i| (Disconnect::Implied, i));
    for (order, i) in last.chain(implied) {
        for f in [
            Inject::Before(i, Kind::Device),
            Inject::After(i, Kind::Timeout),
        ] {
            let mut m = manager();
            let mut group = stream(order);
            m.inject(f);
            assert!(matches!(
                s.run(group.start(&mut m, &s)),
                Err(Error::Device(Fault::Adapter(_)))
            ));
            assert_eq!(group.state(), State::Failed);
            s.run(group.stop(&mut m, &s)).unwrap();
            for route in ROUTES {
                assert!(m.port(addr(), route.port).is_none());
            }
            assert_eq!(m.used(), 0);
            s.run(group.start(&mut m, &s)).unwrap();
            m.inject(f);
            assert!(s.run(group.stop(&mut m, &s)).is_err());
            s.run(group.stop(&mut m, &s)).unwrap();
            assert_eq!(m.used(), 0);
            assert!(m.port(addr(), 3).is_none());
        }
    }
}
#[test]
fn cancellation_during_commit_requires_teardown() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::new(ModelConfig {
        latency: ms(2),
        ..ModelConfig::default()
    });
    m.attach(EA, addr());
    let mut group = stream(Disconnect::First);
    assert_eq!(s.run_within(ms(7), group.start(&mut m, &s)), None);
    assert_eq!(group.state(), State::Starting);
    assert_eq!(m.used(), 120);
    s.run(group.stop(&mut m, &s)).unwrap();
    assert_eq!(m.used(), 0);
}
#[test]
fn gone_on_every_operation() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for i in 0..12 {
        let mut group = stream(Disconnect::Last);
        let mut m = manager();
        m.inject(Inject::Gone(i));
        let result = s.run(async {
            group.start(&mut m, &s).await?;
            group.pause(&mut m, &s).await?;
            group.resume(&mut m, &s).await?;
            group.stop(&mut m, &s).await
        });
        assert_eq!(m.events.len(), i + 1);
        assert_eq!(result, Err(Error::Gone));
        m.reset();
        group.after_reset(&s);
        assert_eq!(group.state(), State::Stopped);
    }
}
fn measure(f: impl Future + Send) {
    assert_send(&f);
    println!("{}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut group = stream(Disconnect::Last);
    let mut m = manager();
    measure(m.resolve(&NopHal, EA));
    measure(Client(addr()).read_bytes(&mut m, &NopHal, Space::Information, 0, &mut [0; 5]));
    measure(group.start(&mut m, &NopHal));
    measure(group.pause(&mut m, &NopHal));
    measure(group.resume(&mut m, &NopHal));
    measure(group.stop(&mut m, &NopHal));
}
proptest! {
    #[test]
    fn offsets(code in any::<u16>()){
        let result=Element::decode(code);
        let n=wire::LENGTHS[usize::from(code&7)];
        prop_assert_eq!(result.is_ok(),code&8!=0&&(code>>4)+u16::from(n)<=wire::END);
        if let Ok(e)=result{prop_assert_eq!(Element::new(e.offset(),e.bytes()),Ok(e));}
    }
    #[test]
    fn reservations(root in 1u32..,bps in any::<u32>()){
        let slots=Framer::new(root).unwrap().message_slots(bps);
        prop_assert!(slots<=schedule::SLOTS);
        let demand=u64::from(bps.min(root))*1536;
        prop_assert!(u64::from(slots)*u64::from(root)>=demand);
        prop_assert!(slots==0||u64::from(slots-1)*u64::from(root)<demand);
    }
    #[test]
    fn segment_distribution(index in 0usize..schedule::RATES.len(),bits in 1u8..=31,root in 1u32..60_000_000,offset in 0u16..1536){
        let rate=schedule::RATES[index];
        let f=Framer::new(root).unwrap();
        if let Ok(q)=Schedule::new(f,Flow::Sink,Format::pcm(rate,bits*4)){
            prop_assert_eq!(usize::from(q.presence()),index);
            prop_assert_eq!(q.interval()*q.multiplier(),1536);
            let scaled=u64::from(rate)*6144;
            let assigned=u64::from(root)*u64::from(q.multiplier());
            prop_assert!(assigned>=scaled);
            prop_assert_eq!(assigned==scaled,q.transport()==Transport::Iso);
            let dist=q.distribution(offset);
            prop_assert_eq!(dist.is_ok(),offset+u16::from(q.segment_slots())<=q.interval());
            if let Ok(code)=dist{
                let base=512>>q.exponent();
                let third=if q.coefficient()==3{0}else{code>>10};
                prop_assert!(code<=0xfff);
                prop_assert_eq!((code&(base-1))+third*base,offset);
            }
        }
    }
}

#[test]
fn interleaved_port_configuration() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut manager = manager();
    let mut group = stream(Disconnect::Last);
    s.run(group.connect_next(&mut manager, &s)).unwrap();
    assert_eq!(group.state(), State::Connected);
    assert_eq!(
        s.run(group.activate(&mut manager, &s)),
        Err(Invalid::State.into())
    );
    assert!(manager.port(addr(), 3).is_some());
    assert!(manager.port(addr(), 7).is_none());
    s.run(Client(addr()).write(&mut manager, &s, 0x44, 0x80))
        .unwrap();
    s.run(group.connect_next(&mut manager, &s)).unwrap();
    assert_eq!(
        s.run(group.connect_next(&mut manager, &s)),
        Err(Invalid::State.into())
    );
    s.run(group.activate(&mut manager, &s)).unwrap();
    assert_eq!(manager.used(), 120);
    s.run(group.stop(&mut manager, &s)).unwrap();
}
