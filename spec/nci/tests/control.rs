//! Control-plane boundaries, version-specific fields and RF routing.
use nci::{
    Command, Error, Fragments, Response, Tag,
    connection::{Connection, Destination, Links},
    ee::{self, Action, Environment},
    init::Init,
    op,
    params::{self, List, Tlv},
    rf::{
        self, Activation, Boundary, Deactivate, Direction, Discovery, Map, Mode, Parameters, Scan,
        Technology, interface, protocol,
    },
    routing::{self, Entry, Key, Table},
};
use proptest::prelude::*;
#[test]
fn init_and_vendor_extensions() {
    let a = [0, 1, 0, 0, 0, 2, 1, 2, 4, 0, 4, 64, 16, 1, 2, 1, 2, 3, 4];
    let i = Init::parse(0x11, 0, &a).unwrap();
    assert_eq!(i.large, Some(272));
    assert_eq!(i.vendor, Some([1, 2, 3, 4]));
    assert_eq!(i.interfaces.len(), 2);
    assert_eq!(i.hci, None);
    let mut b = [
        0, 9, 0, 0, 0, 4, 0, 4, 64, 48, 4, 0, 1, 2, 2, 0, 0x81, 2, 4, 5,
    ];
    let i = Init::parse(0x20, 7, &b).unwrap();
    assert_eq!(i.hci, Some(Connection::new(1, 48, 4).unwrap()));
    assert_eq!(i.nfc_v, Some(256));
    assert_eq!(i.info.manufacturer, 7);
    assert_eq!(i.info.interfaces, 4);
    let i = i.interfaces.last().unwrap();
    assert_eq!(i.id, 0x81);
    assert_eq!(i.extensions, [4, 5]);
    b[17] = 3;
    assert!(Init::parse(0x20, 7, &b).is_err());
    b[17] = 2;
    b[9] = 0;
    assert!(Init::parse(0x20, 7, &b).is_err());
}
#[test]
fn configuration() {
    let mut out = [0; 260];
    let items = [
        Tlv {
            tag: 0x32,
            value: &[0x20],
        },
        Tlv {
            tag: 0x61,
            value: &[1, 4],
        },
    ];
    let c = params::set(&mut out, &items).unwrap();
    assert_eq!(c.payload, [2, 0x32, 1, 0x20, 0x61, 2, 1, 4]);
    let list = List::counted(c.payload).unwrap();
    assert_eq!(list.len(), 2);
    assert_eq!(list.clone().lookup(0x61), Some(&[1, 4][..]));
    assert_eq!(list.collect::<Vec<_>>(), items);
    let p: Vec<_> = c.packets(3).unwrap().collect();
    assert_eq!(
        p.iter().map(|v| v.more).collect::<Vec<_>>(),
        [true, true, false]
    );
    assert_eq!(p[2].payload, [1, 4]);
    assert_eq!(p[1].tag, Tag::Command(op::SET_CONFIG));
    let c = params::get(&mut out, &[1, 2]).unwrap();
    assert_eq!(c.opcode, op::GET_CONFIG);
    assert_eq!(c.payload, [2, 1, 2]);
    let mut small = [0x2a; 4];
    assert_eq!(params::set(&mut small, &items), Err(Error::Space));
    assert_eq!(small, [0x2a; 4]);
    assert_eq!(List::counted(&[1, 0, 0, 0]), Err(Error::Length));
    assert_eq!(List::counted(&[2, 1, 2, 3]), Err(Error::Length));
    assert_eq!(params::get(&mut out, &[0; 256]), Err(Error::Length));
    assert_eq!(Command::new(0x140, &[]), Err(Error::Header));
    assert_eq!(Response::parse(&[9, 1]).unwrap().parameters, [1]);
    assert_eq!(Response::parse(&[]), Err(Error::Length));
}
#[test]
fn discover_select() {
    let mut out = [0; 64];
    let m = Map {
        protocol: protocol::ISO_DEP,
        direction: Direction::Both,
        interface: interface::ISO_DEP,
    };
    assert_eq!(rf::map(&mut out, &[m]).unwrap().payload, [1, 4, 3, 2]);
    assert_eq!(
        rf::discover(
            &mut out,
            &[
                Scan {
                    mode: Mode::POLL_A,
                    frequency: 2
                },
                Scan {
                    mode: Mode::LISTEN_F,
                    frequency: 1
                }
            ]
        )
        .unwrap()
        .payload,
        [2, 0, 2, 0x82, 1]
    );
    assert_eq!(rf::poll_t3t(0x12ab, 2, 3), [0x12, 0xab, 2, 3]);
    let notice = [7, 4, 0, 9, 1, 2, 4, 3, 4, 5, 6, 1, 0x20, 2];
    let d = Discovery::parse(&notice).unwrap();
    assert_eq!(d.boundary, Boundary::More);
    assert_eq!(d.select(interface::ISO_DEP), [7, 4, 2]);
    assert!(matches!(
        d.technology.decode(),
        Ok(Parameters::PollA {
            sense: [1, 2],
            id: [3, 4, 5, 6],
            select: Some(0x20),
            hr: None
        })
    ));
    let a = [
        7, 2, 4, 0, 40, 1, 9, 1, 2, 4, 3, 4, 5, 6, 1, 0x20, 0, 1, 1, 3, 2, 9, 10,
    ];
    let active = Activation::parse(&a).unwrap();
    assert_eq!(active.technology, d.technology);
    assert_eq!(active.parameters, [2, 9, 10]);
    assert_eq!(active.connection, Some(Connection::new(0, 40, 1).unwrap()));
    for n in 0..a.len() {
        assert!(Activation::parse(&a[..n]).is_err());
    }
    assert_eq!(Deactivate::parse(&[3, 2]), Ok((Deactivate::Discovery, 2)));
    assert!(Deactivate::parse(&[4, 2]).is_err());
}
#[test]
fn technology() {
    let t = |mode, bytes| Technology { mode, bytes };
    assert!(
        matches!(t(Mode::POLL_B,&[11,1,2,3,4,5,6,7,8,9,10,11]).decode(),Ok(Parameters::PollB(b)) if b.len()==11)
    );
    assert!(matches!(
        t(Mode::POLL_V, &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10]).decode(),
        Ok(Parameters::PollV {
            flags: 1,
            dsfid: 2,
            uid: [3, 4, 5, 6, 7, 8, 9, 10]
        })
    ));
    assert!(t(Mode::POLL_F, &[1, 15, 0]).decode().is_err());
    assert!(matches!(
        t(Mode::LISTEN_F, &[0]).decode(),
        Ok(Parameters::ListenF([]))
    ));
    assert!(t(Mode::POLL_A, &[0; 3]).decode().is_err());
    assert!(matches!(
        t(Mode::POLL_A, &[0, 1, 0, 0, 2, 5, 6]).decode(),
        Ok(Parameters::PollA {
            hr: Some([5, 6]),
            ..
        })
    ));
}
#[test]
fn nfcee() {
    assert_eq!(ee::discover(0x10, true).unwrap().payload, [1]);
    assert_eq!(ee::discover(0x20, true).unwrap().payload.len(), 0);
    assert!(ee::discover(0x20, false).is_err());
    assert_eq!(ee::mode(3, true), [3, 1]);
    let env = [3, 1, 2, 0, 1, 2, 1, 3, 0x3b, 0x80, 1, 0xa0, 1, 10];
    let ee = Environment::parse(&env).unwrap();
    assert_eq!(ee.atr(), Some(&[0x3b, 0x80, 1][..]));
    assert_eq!(ee.host_id(), Ok(Some(10)));
    assert_eq!(ee.interfaces, [0, 1]);
    for n in 0..env.len() {
        assert!(Environment::parse(&env[..n]).is_err());
    }
    assert_eq!(Action::parse(&[3, 2, 1, 4]).unwrap().data, [4]);
    assert!(Action::parse(&[3, 2, 2, 4]).is_err());
}
#[test]
fn table() {
    let first = Entry {
        target: 2,
        power: 3,
        block: false,
        key: Key::Protocol(4),
    };
    let entries = [
        first,
        Entry {
            key: Key::Technology(1),
            ..first
        },
        Entry {
            key: Key::Application {
                aid: &[1, 2, 3, 4, 5],
                longer: true,
                shorter: false,
            },
            block: true,
            ..first
        },
        Entry {
            key: Key::System(0xabcd),
            ..first
        },
    ];
    let mut out = [0; 16];
    let table = Table::new(&entries, 25, 12).unwrap();
    let mut seen = 0;
    let mut next = Some(table);
    let mut commands = 0;
    while let Some(t) = next.take() {
        let (c, tail) = t.command(&mut out).unwrap();
        assert_eq!(c.opcode, op::SET_ROUTING);
        assert!(c.payload.len() <= 12);
        let (more, list) = routing::routes(c.payload).unwrap();
        assert_eq!(tail.is_some(), more);
        for item in list {
            assert!(entries[seen] == Entry::parse(item).unwrap());
            seen += 1;
        }
        next = tail;
        commands += 1;
    }
    assert_eq!(commands, 3);
    assert_eq!(seen, entries.len());
    assert!(Table::new(&entries, 24, 12).is_err());
    assert!(Table::new(&entries, 25, 10).is_err());
    assert_eq!(
        Table::new(&[], 0, 2)
            .unwrap()
            .command(&mut out)
            .unwrap()
            .0
            .payload,
        [0, 0]
    );
    assert!(routing::routes(&[1, 0]).is_err());
}
#[test]
fn links() {
    let mut links = Links::EMPTY;
    let d = Destination::Environment {
        id: 8,
        interface: 1,
    };
    assert_eq!(d.create(), [3, 1, 1, 2, 8, 1]);
    assert_eq!(
        Destination::Remote { id: 4, protocol: 3 }.create(),
        [2, 1, 0, 2, 4, 3]
    );
    let a = Connection::created(&[2, 1, 2]).unwrap();
    links.open(a).unwrap();
    links.open(Connection::new(3, 1, 250).unwrap()).unwrap();
    assert_eq!(links.open(a), Err(Error::Sequence));
    links.take(2).unwrap();
    assert_eq!(links.take(2), Err(Error::Credit));
    assert_eq!(links.replenish(&[2, 2, 1, 3, 10]), Err(Error::Credit));
    assert_eq!(links.get(2).unwrap().available(), Some(0));
    assert_eq!(links.replenish(&[2, 2, 1, 16, 1]), Err(Error::Header));
    assert_eq!(links.get(2).unwrap().available(), Some(0));
    links.replenish(&[2, 2, 1, 2, 2]).unwrap();
    assert_eq!(links.close(2).unwrap().available(), Some(3));
    assert_eq!(links.take(2), Err(Error::Sequence));
    assert!(Connection::created(&[10, 3, 0]).is_err());
}
proptest! {
    #[test]
    fn messages(data in proptest::collection::vec(any::<u8>(),0..512),limit in 1u8..=255){
        let mut parts=Fragments::new(Tag::Data(0),&data,limit).unwrap();
        prop_assert_eq!(parts.len(),data.len().div_ceil(usize::from(limit)).max(1));
        let mut at=0;
        while let Some(packet)=parts.next(){
            let end=at+packet.payload.len();
            prop_assert_eq!(packet.payload,&data[at..end]);
            prop_assert!(packet.payload.len()<=usize::from(limit));
            prop_assert_eq!(packet.more,parts.len()!=0);
            at=end;
        }
        prop_assert_eq!(at,data.len());
    }
    #[test]
    fn arbitrary(bytes in proptest::collection::vec(any::<u8>(),0..258),mode in any::<u8>()){
        if let Ok(d)=Discovery::parse(&bytes){prop_assert_eq!(d.technology.bytes.len()+5,bytes.len());}
        if let Ok(a)=Activation::parse(&bytes){prop_assert_eq!(a.technology.bytes.len()+a.parameters.len()+11,bytes.len());}
        if let Ok(list)=List::counted(&bytes){
            let mut buf=vec![0;bytes.len()];
            prop_assert_eq!(List::encode(&mut buf,&list.collect::<Vec<_>>()).unwrap(),&bytes);
        }
        let _parameters=Technology{mode:Mode(mode),bytes:&bytes}.decode();
        let _environment=Environment::parse(&bytes);
    }
}
