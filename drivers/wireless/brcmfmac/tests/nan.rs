//! Wi-Fi Aware control and event DMA over the common fullmac flow rings.
mod common;
#[path = "common/group.rs"]
mod group;
use group::{event, traffic};
#[path = "nan/protocol.rs"]
mod protocol;
use brcmfmac::{
    Control, Error, Fault, Flow, Invalid, Slot, Wake,
    wire::wl::{
        event::{Event, Kind, Mask},
        interface::{Create, Role},
        nan::{
            Batch, Command, Data, Discovery, Election, Events, FollowUp, Instance, Match, Notice,
            Publish, Reply, Service,
        },
    },
};
use brcmfmac_model::{Fault as Inject, Nan, Station};
use common::*;
use eth::MacAddr;
use hw::time::us;

const ADDRESS: MacAddr = MacAddr([2, 4, 3, 2, 1, 0]);
const DATA: MacAddr = MacAddr([2, 3, 3, 4, 5, 6]);
const PEER: MacAddr = MacAddr([2, 9, 8, 7, 6, 5]);
const CLUSTER: [u8; 6] = [0x50, 0x6f, 0x9a, 1, 5, 6];
const SUB: Service<'static> = Service {
    id: 3,
    hash: *b"ABCDEF",
    mode: Discovery::Subscribe {
        active: true,
        with_info: false,
    },
    matches: Match::Once,
    ttl: 5,
    period: 2,
    count: 3,
    suspendable: true,
    info: b"abc",
    extended: b"ext",
    sent: &[1, 0xaa, 0],
    expected: &[2, 1, 2],
};
const PUB: Service<'static> = Service {
    id: 4,
    mode: Discovery::Publish(Publish::Both, false),
    ..SUB
};
const FOLLOW: Command<'static> = Command::FollowUp(FollowUp {
    local: 3,
    remote: 8,
    peer: PEER,
    token: 0xabcd,
    priority: 1,
    info: b"hello",
    extended: &[],
});

fn station(s: &S) -> Control<D> {
    let mut peer = Station::new(KEY.source.0, vec![]);
    peer.nan = Some(Nan::default());
    s.with_device(|m, _| m.station = Some(peer));
    Control::new(s.alloc(1024, 128), s.alloc(1024, 128))
}

fn exchange(
    s: &S,
    radio: &mut Radio<'_>,
    control: &mut Control<D>,
    commands: &[Command<'_>],
) -> brcmfmac::Result<Vec<Reply>> {
    let mut client = control.session(radio, s, 0, |e| panic!("unexpected {e:?}"));
    let batch = Batch::new(commands)?;
    let mut x = client.begin_nan(batch, &mut vec![0xaa; batch.bytes()])?;
    assert!(x.pending());
    let mut out = vec![0xcd; batch.response_bytes()];
    let replies = s.run(client.finish_nan(&mut x, &mut out));
    assert!(!x.pending());
    assert!(matches!(
        s.run(client.finish_nan(&mut x, &mut [])),
        Err(Error::Invalid(Invalid::State))
    ));
    Ok(replies?.collect())
}

fn queue(s: &S, reason: u8, data: &[u8]) {
    s.with_device(|m, _| assert!(m.station.as_mut().unwrap().nan_notice(reason, data)));
}

fn cluster(s: &S, radio: &mut Radio<'_>, control: &mut Control<D>) {
    {
        let mut client = control.session(radio, s, 0, |_| panic!());
        let mut mask = Mask::nan();
        mask.set(Kind::IF, true).unwrap();
        s.run(client.events(mask, true)).unwrap();
        s.run(client.up(true)).unwrap();
    }
    exchange(s, radio, control, &[Command::Init(true)]).unwrap();
    let queries = exchange(
        s,
        radio,
        control,
        &[
            Command::Version,
            Command::Capabilities,
            Command::Events(None),
        ],
    )
    .unwrap();
    let [
        Reply::Version(0x301),
        Reply::Capabilities(caps),
        Reply::Events(events),
    ] = queries.as_slice()
    else {
        panic!("{queries:?}")
    };
    assert_eq!(events, &Events::default());
    assert_eq!((caps.paths, caps.publishers, caps.interfaces), (4, 4, 2));
    assert_eq!(caps.extended_ciphers, Some(0));
    assert!(caps.permits(Command::Service(SUB)));
    assert!(!caps.permits(Command::Service(Service {
        expected: &[0; 129],
        ..SUB
    })));
    let mask = Events::discovery();
    exchange(
        s,
        radio,
        control,
        &[
            Command::Address(ADDRESS),
            Command::Cluster(CLUSTER),
            Command::Election(Election {
                random: 220,
                preference: 17,
            }),
            Command::Events(Some(mask)),
            Command::Control(Some(0x88)),
            Command::Control2(Some([17, 42])),
            Command::Enable(true),
        ],
    )
    .unwrap();
    let values = exchange(
        s,
        radio,
        control,
        &[
            Command::Events(None),
            Command::Control(None),
            Command::Control2(None),
        ],
    )
    .unwrap();
    assert_eq!(
        values,
        [
            Reply::Events(mask),
            Reply::Control(0x88),
            Reply::Control2([17, 42])
        ]
    );
    let bytes = event(s, radio);
    let start = Event::parse(&bytes).unwrap();
    assert_eq!((start.kind, start.reason), (Kind::NAN_CRITICAL, 1));
    let Notice::Cluster(info) = start.nan().unwrap() else {
        panic!()
    };
    assert!(info.enabled);
    assert_eq!((info.id, info.address), (CLUSTER, ADDRESS));
    s.with_device(|m, _| {
        let peer = m.station.as_mut().unwrap();
        assert!(!peer.nan_notice(4, b"suppressed"));
        assert_eq!(peer.nan.as_ref().unwrap().election, Some((17, 220)));
    });
}

#[test]
fn discovery_follow_up_suspend_and_termination() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut client = station(&s);
    cluster(&s, &mut radio, &mut client);
    exchange(
        &s,
        &mut radio,
        &mut client,
        &[Command::Service(PUB), Command::Service(SUB)],
    )
    .unwrap();
    for (kind, follow) in [(5, false), (8, true)] {
        queue(&s, kind, &protocol::message(follow));
        let bytes = event(&s, &mut radio);
        let e = Event::parse(&bytes).unwrap();
        assert_eq!(e.kind, Kind::NAN_NON_CRITICAL);
        let msg = match e.nan().unwrap() {
            Notice::Discovery(m) if !follow => m,
            Notice::Received(m) if follow => m,
            _ => panic!(),
        };
        assert_eq!(
            (msg.local, msg.remote, msg.peer, msg.rssi),
            (3, 8, PEER, -52)
        );
        let mut attrs = msg.attributes;
        assert_eq!(attrs.len(), 2);
        let svc = attrs.next().unwrap().descriptor().unwrap().unwrap();
        assert_eq!(svc.hash, SUB.hash);
        assert_eq!(svc.info, Some(&b"data"[..]));
        assert_eq!(svc.matching, Some(&[1, 0xab][..]));
        assert_eq!(attrs.next().unwrap().id, 14);
    }
    exchange(&s, &mut radio, &mut client, &[Command::Suspend(3, true)]).unwrap();
    assert_eq!(
        Event::parse(&event(&s, &mut radio)).unwrap().nan().unwrap(),
        Notice::Suspension(2)
    );
    assert!(matches!(
        exchange(&s, &mut radio, &mut client, &[FOLLOW]),
        Err(Error::Device(Fault::Nan { id: 0x030a, .. }))
    ));
    exchange(
        &s,
        &mut radio,
        &mut client,
        &[Command::Suspend(3, false), FOLLOW],
    )
    .unwrap();
    assert_eq!(
        Event::parse(&event(&s, &mut radio)).unwrap().nan().unwrap(),
        Notice::Suspension(1)
    );
    let Notice::Sent(status) = Event::parse(&event(&s, &mut radio)).unwrap().nan().unwrap() else {
        panic!()
    };
    assert_eq!(
        (status.token, status.instances, status.success),
        (0xabcd, Some((3, 8)), true)
    );
    exchange(
        &s,
        &mut radio,
        &mut client,
        &[
            Command::Cancel(Instance::Subscribe, 3),
            Command::Cancel(Instance::Publish, 4),
        ],
    )
    .unwrap();
    for (kind, id) in [(Instance::Subscribe, 3), (Instance::Publish, 4)] {
        let Notice::Terminated(t) = Event::parse(&event(&s, &mut radio)).unwrap().nan().unwrap()
        else {
            panic!()
        };
        assert_eq!((t.service, t.id, t.reason), (kind, id, 2));
    }
    exchange(
        &s,
        &mut radio,
        &mut client,
        &[Command::Enable(false), Command::Init(false)],
    )
    .unwrap();
    assert_eq!(
        Event::parse(&event(&s, &mut radio)).unwrap().nan().unwrap(),
        Notice::Stopped
    );
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn open_data_path_uses_a_nan_interface_and_real_flow_rings() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut client = station(&s);
    cluster(&s, &mut radio, &mut client);
    let request = Command::Open {
        peer: PEER,
        local: DATA,
        publisher: 8,
        data: Data {
            info: b"abc",
            ndpe: true,
            service: None,
        },
    };
    assert!(exchange(&s, &mut radio, &mut client, &[request]).is_err());
    let create = Create {
        version: 3,
        role: Role::Nan,
        address: Some(DATA),
    };
    let made = s
        .run(
            client
                .session(&mut radio, &s, 0, |_| panic!())
                .create_interface(create),
        )
        .unwrap();
    let id = made.interface.unwrap();
    let notice = Event::parse(&event(&s, &mut radio))
        .unwrap()
        .interface_change()
        .unwrap();
    assert_eq!(
        (notice.interface, notice.bss, notice.role, notice.operation),
        (id, made.bss, 9, 1)
    );
    assert_eq!(
        exchange(&s, &mut radio, &mut client, &[request]).unwrap(),
        [Reply::Open {
            initiator: DATA,
            id: 1
        }]
    );
    queue(&s, 21, &protocol::path(1, DATA, PEER));
    let bytes = event(&s, &mut radio);
    let Notice::Path(path) = Event::parse(&bytes).unwrap().nan().unwrap() else {
        panic!()
    };
    assert_eq!(
        (path.security, path.id, path.peer, path.initiator),
        (0, 1, PEER, DATA)
    );
    assert_eq!(path.info, Some(&b"abc"[..]));
    traffic(&s, &mut radio, id, DATA, PEER);
    assert!(
        s.run(
            client
                .session(&mut radio, &s, id, |_| panic!())
                .with_bss(u32::from(made.bss))
                .remove_interface()
        )
        .is_err()
    );
    exchange(&s, &mut radio, &mut client, &[Command::Close(1)]).unwrap();
    for (key, local) in [(7, None), (8, Some(DATA))] {
        queue(&s, 20, &protocol::path(key, PEER, DATA));
        let bytes = event(&s, &mut radio);
        let Notice::Path(path) = Event::parse(&bytes).unwrap().nan().unwrap() else {
            panic!()
        };
        assert_eq!(path.security, 0);
        exchange(
            &s,
            &mut radio,
            &mut client,
            &[Command::Respond {
                id: path.id,
                initiator: path.initiator,
                local,
                data: Data::default(),
            }],
        )
        .unwrap();
        if local.is_some() {
            exchange(&s, &mut radio, &mut client, &[Command::Close(key)]).unwrap();
        }
    }
    s.run(
        client
            .session(&mut radio, &s, id, |_| panic!())
            .with_bss(u32::from(made.bss))
            .remove_interface(),
    )
    .unwrap();
    let notice = Event::parse(&event(&s, &mut radio))
        .unwrap()
        .interface_change()
        .unwrap();
    assert_eq!(
        (notice.interface, notice.role, notice.operation),
        (id, 9, 2)
    );
    exchange(
        &s,
        &mut radio,
        &mut client,
        &[Command::Enable(false), Command::Init(false)],
    )
    .unwrap();
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn interrupted_batch_is_consumed_once_and_partial_application_is_visible() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = station(&s);
    let cmd = [
        Command::Init(true),
        Command::Address(ADDRESS),
        Command::Cluster(CLUSTER),
    ];
    let batch = Batch::new(&cmd).unwrap();
    let mut output = [0xaa; 256];
    let mut exchange = {
        let mut client = control.session(&mut radio, &s, 0, |_| panic!());
        s.with_device(|m, _| {
            m.station.as_mut().unwrap().nan.as_mut().unwrap().reject = Some((1, -90_000));
            m.inject(Inject::Pause);
        });
        let mut x = client.begin_nan(batch, &mut output).unwrap();
        assert!(matches!(
            s.run(client.finish_nan(&mut x, &mut [])),
            Err(Error::Invalid(Invalid::Command))
        ));
        assert!(
            s.run_within(us(1), client.finish_nan(&mut x, &mut output))
                .is_none()
        );
        assert!(matches!(
            client.begin_nan(batch, &mut output),
            Err(Error::Invalid(Invalid::Busy))
        ));
        x
    };
    let mut other = control.session(&mut radio, &s, 1, |_| panic!());
    assert!(matches!(
        s.run(other.finish_nan(&mut exchange, &mut output)),
        Err(Error::Invalid(Invalid::State))
    ));
    assert!(exchange.pending());
    s.with_device(|m, cx| {
        m.inject(Inject::None);
        m.work(cx);
    });
    let mut client = control.session(&mut radio, &s, 0, |_| panic!());
    assert!(matches!(
        s.run(client.finish_nan(&mut exchange, &mut output)),
        Err(Error::Device(Fault::Nan {
            index: 1,
            id: 0x010d,
            status: -90_000
        }))
    ));
    assert!(!exchange.pending());
    s.with_device(|m, _| {
        let nan = m.station.as_ref().unwrap().nan.as_ref().unwrap();
        assert_eq!(nan.commands, [0x0101, 0x010d]);
        assert!(nan.initialized);
        assert_eq!(nan.address, None);
    });
    let mut cleanup = client
        .begin_nan(Batch::new(&[Command::Init(false)]).unwrap(), &mut output)
        .unwrap();
    s.run(client.finish_nan(&mut cleanup, &mut output))
        .unwrap()
        .for_each(drop);
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn firmware_restart_disowns_the_old_batch_even_with_the_same_transaction() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut radio, pci) = active(&mut flows, &mut slots);
    let mut control = station(&s);
    let batch = Batch::new(&[Command::Init(true)]).unwrap();
    let mut work = [0; 64];
    let mut lost = control
        .session(&mut radio, &s, 0, |_| panic!())
        .begin_nan(batch, &mut work)
        .unwrap();
    s.run(radio.stop(&s, &pci)).unwrap();
    control.reset_stopped(&radio).unwrap();
    radio.drain_stopped(|_, _| {}).unwrap();
    s.run(radio.reload(&s, &pci, &image())).unwrap();
    radio.start(&s, DEPTHS, Wake::InBand).unwrap();
    let mut client = control.session(&mut radio, &s, 0, |_| panic!());
    let mut current = client.begin_nan(batch, &mut work).unwrap();
    assert!(matches!(
        s.run(client.finish_nan(&mut lost, &mut work)),
        Err(Error::Invalid(Invalid::State))
    ));
    assert_eq!(
        s.run(client.finish_nan(&mut current, &mut work))
            .unwrap()
            .next(),
        Some(Reply::Accepted(0x0101))
    );
    s.run(radio.stop(&s, &pci)).unwrap();
}

#[test]
fn surprise_removal_at_every_access() {
    let n = control::sweep(station, &async |s, radio, control| {
        let mut client = control.session(radio, s, 0, |_| panic!());
        client.up(true).await?;
        let mut work = [0; 256];
        for group in [
            &[
                Command::Init(true),
                Command::Address(ADDRESS),
                Command::Enable(true),
            ][..],
            &[Command::Version, Command::Control(None)],
            &[
                Command::Service(SUB),
                FOLLOW,
                Command::Cancel(Instance::Subscribe, 3),
            ],
            &[Command::Enable(false), Command::Init(false)],
        ] {
            let mut x = client.begin_nan(Batch::new(group)?, &mut work)?;
            assert_eq!(
                client.finish_nan(&mut x, &mut work).await?.len(),
                group.len()
            );
        }
        Ok(())
    });
    println!("NAN {n} accesses");
    assert!(n > 0);
}
