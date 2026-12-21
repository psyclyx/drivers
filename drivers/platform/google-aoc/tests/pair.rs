//! Two independent firmware services under one memory lease.
mod common;
use common::{running, update};
use google_aoc::{Error, Invalid, Kind, Route, Unsupported};
use google_aoc_model::{Layout, duplex, mailbox};
use gs_mailbox::{Config, Mailbox};
use ipc::{Occupancy, Packet, Stream};

#[test]
fn two_queue_routes_and_backpressure() {
    let mut input = duplex("in", Kind::Queue, 16, 1);
    let mut output = duplex("out", Kind::Queue, 24, 2);
    input.down = (0, 0);
    output.up = (0, 0);
    let table = Layout::new(&[input, output]);
    let (s, mut ctrl) = running(&table);
    let incoming = mailbox();
    let outgoing = mailbox();
    let in_box = Mailbox::new(incoming.mmio(), Config::AOC).unwrap();
    let out_box = Mailbox::new(outgoing.mmio(), Config::AOC).unwrap();
    let rx = Route::new(ctrl.find(b"in").unwrap().index, &in_box, 3);
    let tx = Route::new(ctrl.find(b"out").unwrap().index, &out_box, 5);
    assert!(matches!(
        ctrl.pair(tx, rx, &s),
        Err(Error::Unsupported(Unsupported::Direction))
    ));
    assert!(matches!(
        ctrl.pair(rx, Route::new(1, &out_box, 16), &s),
        Err(Error::Invalid(Invalid::Channel))
    ));
    let mut link = ctrl.pair(rx, tx, &s).unwrap();
    assert_eq!(Packet::generation(&&mut link), Some(1));
    assert_eq!(Packet::generation(&link.reader()), Some(1));
    assert_eq!(Packet::generation(&link.writer()), Some(1));
    assert!(link.try_send(&[1; 16]).unwrap());
    assert!(link.try_send(b"last").unwrap());
    assert!(!link.try_send(b"blocked").unwrap());
    assert_eq!(link.writer().output().unwrap().pending(), 2);
    assert_eq!(outgoing.with_device(|m, _| m.drain()), 1 << 5);
    assert_eq!(incoming.with_device(|m, _| m.drain()), 0);
    update(&s, |bytes| {
        assert_eq!(table.services[1].down.recv(bytes).unwrap(), [1; 16]);
        assert_eq!(table.services[1].down.recv(bytes).unwrap(), b"last");
        assert!(table.services[0].up.send(bytes, b"response"));
    });
    assert_eq!(
        link.try_recv(&mut [0; 7]),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(link.reader().input().unwrap().pending(), 1);
    let mut response = [0; 8];
    assert_eq!(link.try_recv(&mut response), Ok(Some(8)));
    assert_eq!(&response, b"response");
    assert_eq!(incoming.with_device(|m, _| m.drain()), 1 << 3);
    assert_eq!(outgoing.with_device(|m, _| m.drain()), 0);
}
#[test]
fn ring_direction_and_loss() {
    let mut out = duplex("out", Kind::Ring, 9, 1);
    out.push = true;
    let table = Layout::new(&[
        duplex("in", Kind::Ring, 5, 1),
        out,
        duplex("queue", Kind::Queue, 16, 2),
        duplex("buffer", Kind::Buffer, 32, 1),
    ]);
    let (s, mut ctrl) = running(&table);
    let irqs = mailbox();
    let mb = Mailbox::new(irqs.mmio(), Config::AOC).unwrap();
    let route = |i| Route::new(i, &mb, i as u8);
    for (read, write) in [(1, 2), (2, 0), (3, 3)] {
        assert!(matches!(
            ctrl.pair(route(read), route(write), &s),
            Err(Error::Unsupported(Unsupported::Protocol))
        ));
    }
    let mut link = ctrl.pair(route(0), route(1), &s).unwrap();
    assert_eq!(Stream::generation(&&mut link), Some(1));
    assert_eq!(Stream::generation(&link.reader()), Some(1));
    assert_eq!(Stream::generation(&link.writer()), Some(1));
    assert_eq!(
        link.writer().input(),
        Err(Error::Unsupported(Unsupported::Direction))
    );
    assert_eq!(
        link.reader().output(),
        Err(Error::Unsupported(Unsupported::Direction))
    );
    assert_eq!(link.try_write(b"abcdef"), Ok(6));
    assert_eq!(irqs.with_device(|m, _| m.drain()), 1 << 1);
    update(&s, |bytes| {
        assert!(table.services[0].up.send(bytes, b"abcdefg"));
        assert!(table.services[1].up.send(bytes, b"X"));
    });
    assert_eq!(
        link.occupancy(),
        Ok(Occupancy {
            lost: 2,
            readable: 5,
            writable: 3
        })
    );
    let mut dst = [0; 8];
    assert_eq!(link.try_read(&mut dst), Ok(5));
    assert_eq!(&dst[..5], b"cdefg");
    update(&s, |bytes| {
        assert_eq!(table.services[1].up.counts(bytes), (1, 0));
        assert_eq!(table.services[0].down.counts(bytes), (0, 0));
        assert_eq!(table.services[1].down.recv(bytes).unwrap(), b"abcdef");
    });
    assert_eq!(
        link.occupancy(),
        Ok(Occupancy {
            lost: 0,
            readable: 0,
            writable: 9
        })
    );
}
