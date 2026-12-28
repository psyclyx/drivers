//! Doorbells, queues, the version check and the mem-buf service.
mod common;
use common::{run, world};
use gunyah::{
    Bell, Code, Error, Fault, Hypervisor, Invalid, Membuf, Receiver, Sender, Unsupported, Wait,
    identify,
};
use gunyah_model::{
    BELL_RECEIVE, BELL_SEND, MEM_RECEIVE, MEM_SEND, PEER, Port, RM_RECEIVE, RM_SEND,
};
use gunyah_rm::{
    mem::Transfer,
    membuf::{Request, Source},
};
use hw::{
    Bound,
    time::{ms, us},
};

const ROOM: Bound = Bound::new(ms(10), us(50));

struct Fixed(u64);
impl Hypervisor for Fixed {
    fn call(&self, _: u16, _: [u64; 4]) -> [u64; 4] {
        [self.0, 1, 2, 3]
    }
    fn send(&self, _: u16, _: u64, _: &[u8], _: u64) -> [u64; 2] {
        [self.0, 0]
    }
    fn receive(&self, _: u16, _: u64, _: &mut [u8]) -> [u64; 3] {
        [self.0, 241, 0]
    }
}
#[test]
fn versions() {
    let sim = world();
    let api = identify(&Port::new(&sim)).unwrap();
    assert_eq!((api.info, api.features), (0x1000_8001, [0xff, 0, 0]));
    let r = identify(&Fixed(0xc002));
    assert_eq!(r, Err(Unsupported::Version(2).into()));
}
#[test]
fn doorbell() {
    let sim = world();
    let port = Port::new(&sim);
    let ours = Bell::new(&port, BELL_SEND);
    let theirs = Bell::new(&port, BELL_RECEIVE);
    assert_eq!(ours.ring(1), Ok(0));
    theirs.mask(2, 2).unwrap();
    assert_eq!(ours.ring(4), Ok(1));
    assert_eq!(ours.ring(2), Ok(5));
    // Masked flags stay quiet, acknowledged ones clear themselves.
    assert_eq!(sim.with_device(|m, _| m.rings), 2);
    assert_eq!(theirs.take(1), Ok(5));
    assert_eq!(theirs.take(0), Ok(4));
    theirs.reset().unwrap();
    assert_eq!(theirs.take(0), Ok(0));
    let wrong = Err(Fault::Hypervisor(Code::Capability).into());
    assert_eq!(ours.take(0), wrong);
    assert_eq!(Bell::new(&port, 0).ring(1), wrong);
}
#[test]
fn queue() {
    let sim = world();
    sim.with_device(|m, _| m.stuck = true);
    let port = Port::new(&sim);
    let tx = Sender::new(&port, RM_SEND);
    let rx = Receiver::new(&port, RM_RECEIVE);
    for _ in 0..8 {
        assert_eq!(tx.send(&[0x21; 9], false), Ok(true));
    }
    assert_eq!(tx.send(&[0x21; 9], false), Ok(false));
    tx.flush().unwrap();
    assert_eq!(tx.send(&[0x21; 9], true), Ok(true));
    assert_eq!(tx.send(&[], true), Err(Invalid::Message(0).into()));
    assert_eq!(tx.send(&[0; 241], true), Err(Invalid::Message(241).into()));
    let mut b = [0; 240];
    assert_eq!(rx.receive(&mut b), Ok(None));
    sim.with_device(|m, _| m.raw(&[1, 2, 3]));
    assert_eq!(rx.receive(&mut b), Ok(Some(3)));
    assert_eq!(b[..4], [1, 2, 3, 0]);
    tx.configure(Some(4), None).unwrap();
    rx.configure(None, Some(1)).unwrap();
    let limits = sim.with_device(|m, _| m.limits.clone());
    assert_eq!(limits[&0x601f], [RM_SEND, 4, u64::MAX, 0]);
    assert_eq!(limits[&0x6020], [RM_RECEIVE, u64::MAX, 1, 0]);
}
#[test]
fn error_codes() {
    let code = |v: i32| Bell::new(Fixed(u64::from(v.cast_unsigned())), 0).reset();
    assert_eq!(code(0), Ok(()));
    assert_eq!(code(-1), Err(Unsupported::Call.into()));
    assert_eq!(code(51), Err(Error::Gone));
    let known = [
        (-2, Code::Retry),
        (1, Code::Argument),
        (2, Code::Size),
        (3, Code::Alignment),
        (10, Code::Memory),
        (21, Code::Address),
        (30, Code::Denied),
        (31, Code::Busy),
        (32, Code::Idle),
        (41, Code::Interrupt),
        (50, Code::Capability),
        (54, Code::Capability),
        (60, Code::Empty),
        (61, Code::Full),
        (99, Code::Other(99)),
    ];
    for (v, c) in known {
        let e = Error::from(Fault::Hypervisor(c));
        assert_eq!(code(v), Err(e), "{e}");
    }
    // A length over the size of the buffer.
    let r = Receiver::new(Fixed(0), 0).receive(&mut [0; 240]);
    assert_eq!(r, Err(Fault::Hypervisor(Code::Size).into()));
}
#[test]
fn give_memory_on_request() {
    let sim = world();
    let port = Port::new(&sim);
    let (tx, rx) = (
        Sender::new(&port, MEM_SEND),
        Receiver::new(&port, MEM_RECEIVE),
    );
    let zero = Bound::new(ms(1), us(0));
    let r = Membuf::new(Sender::new(&port, 0), Receiver::new(&port, 0), zero);
    assert_eq!(r.err(), Some(Invalid::Timing.into()));
    let mut service = Membuf::new(tx, rx, ROOM).unwrap();
    assert_eq!(service.receive(), Ok(None));
    let ask = [5, 0, 36, 0x1000, 0, 2, 1, 1, 0x6_0000 | u32::from(PEER)];
    let ask: Vec<u8> = ask.iter().flat_map(|w| w.to_le_bytes()).collect();
    sim.with_device(|m, _| {
        m.asks.push_back(ask[..35].to_vec());
        m.asks.push_back(ask.clone());
    });
    assert_eq!(service.receive(), Err(Fault::Request.into()));
    let Ok(Some(Request::Allocate {
        transaction,
        size,
        source,
        transfer,
        access,
    })) = service.receive()
    else {
        panic!("no request");
    };
    assert_eq!((size, source), (0x1000, Source::Pages));
    assert_eq!((transfer, access.iter().count()), (Transfer::Lend, 1));
    run(&sim, async {
        service.allocated(&sim, transaction, Ok((7, 9))).await?;
        service.relinquished(&sim, 6).await?;
        sim.with_device(|m, _| m.reads = false);
        let r = service.allocated(&sim, 8, Err(-12)).await;
        let late = matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Room,
                ..
            })
        );
        assert!(late, "{r:?}");
        Ok::<(), Error>(())
    })
    .unwrap();
    let answers = sim.with_device(|m, _| m.answers.clone());
    assert_eq!(answers.len(), 2);
    assert_eq!((answers[0].len(), answers[1].len()), (24, 20));
    assert_eq!((answers[0][16], answers[0][20]), (7, 9));
}
