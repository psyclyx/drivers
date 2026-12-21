//! Link-local mappings and merged channel order.
use proptest::prelude::*;
use soundwire::{Frame, Invalid, Mapping, Number, Path, Port, Protocol, Request, Schedule, Timing};

fn map(channels: u8) -> Mapping {
    Mapping {
        port: Port::new(8).unwrap(),
        target: 3,
        channels,
    }
}

fn path(manager: u8, peripheral: u8) -> Path {
    let req = Request {
        channels: peripheral,
        target: 3,
        ..Request::EMPTY
    };
    let t = Timing::new(8, 0);
    req.connect(map(manager), Protocol::Pdm, t, t).unwrap()
}
fn plan(p: &[Path]) -> Result<Schedule<'_>, Invalid> {
    Schedule::new(9_600_000, Frame::new(50, 16).unwrap(), p)
}

#[test]
fn missing_ambiguous_or_wrong_width() {
    let q = Request {
        channels: 3,
        target: 3,
        ..Request::EMPTY
    };
    let first = map(9);
    assert_eq!(q.resolve(&[]), Err(Invalid::Manager));
    assert_eq!(q.resolve(&[first, first]), Err(Invalid::Manager));
    assert_eq!(q.resolve(&[map(1)]), Err(Invalid::Channels));
    let other = Mapping { target: 4, ..first };
    assert_eq!(q.resolve(&[other, first]), Ok(first));
    let t = Timing::new(2, 0);
    assert_eq!(q.connect(other, Protocol::Pcm, t, t), Err(Invalid::Manager));
    assert_eq!(
        q.connect(first, Protocol::Pcm, t, Timing::new(0, 0)),
        Err(Invalid::Timing)
    );
    assert_eq!(
        q.connect(map(1), Protocol::Pcm, t, t),
        Err(Invalid::Channels)
    );
    assert_eq!(plan(&[Path::EMPTY]), Err(Invalid::Channels));
}

#[test]
fn same_ports_keep_the_same_order() {
    let paths = [path(0x84, 0x22), path(1, 1), path(8, 4)];
    let s = plan(&paths).unwrap();
    let peer = |bit| s.peer(Number::FIRST, Port::FIRST, bit).map(|(_, i)| i);
    assert_eq!(
        (peer(0), peer(1), peer(2), peer(5)),
        (Some(0), Some(2), Some(3), Some(7))
    );
    assert_eq!(peer(4), None);
    assert_eq!(s.peer(Number::FIRST, port(2), 0), None);
    assert_eq!(s.peer(Number::new(2).unwrap(), Port::FIRST, 0), None);
    assert_eq!(
        plan(&[path(0x84, 0x22), path(2, 4)]),
        Err(Invalid::Channels)
    );
    assert_eq!(plan(&[path(1, 4), path(2, 2)]), Err(Invalid::Channels));
}
fn port(i: u8) -> Port {
    Port::new(i).unwrap()
}

#[test]
fn independent_port_pairs_do_not_constrain_channel_order() {
    let p = path(1, 4);
    let mut q = path(2, 2);
    q.peripheral.port = port(2);
    assert!(plan(&[p, q]).is_ok());
    q.peripheral.port = Port::FIRST;
    q.device = Number::new(3).unwrap();
    assert!(plan(&[p, q]).is_ok());
    q.device = Number::FIRST;
    q.manager.port = port(4);
    assert!(plan(&[p, q]).is_ok());
}

fn bits(mask: u8) -> impl Iterator<Item = u8> {
    (0..8).filter(move |n| mask & (1 << n) != 0)
}

proptest! {
    #[test]
    fn all_peers_and_subsets(manager in 1u8..=255, peripheral in 1u8..=255, partition in any::<u8>()) {
        let n=manager.count_ones().min(peripheral.count_ones()) as usize;
        let a=bits(manager).take(n);
        let b=bits(peripheral).take(n);
        let mut groups=[[0u8;2];2];
        for (i,j) in a.zip(b) {
            let group=&mut groups[usize::from((partition>>i)&1)];
            group[0]|=1<<i;
            group[1]|=1<<j;
        }
        let paths: Vec<_> = groups.into_iter().filter(|g|g[0]!=0).map(|[m,p]|path(m,p)).collect();
        let s=plan(&paths).unwrap();
        for (i,j) in bits(manager).zip(bits(peripheral)) {
            prop_assert_eq!(s.peer(Number::FIRST,Port::FIRST,j),Some((port(8),i)));
        }
    }
}
