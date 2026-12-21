//! STC exchange sequencing and negative cases.
mod common;
use common::*;
use hw::Kind;
use proptest::prelude::*;
use qm35::{
    Error, Fault, Invalid, Layer, Offer, State,
    wire::{Header, Host, Target},
};
use qm35_model::Fault as Inject;

#[test]
fn write_prepare_and_two_reads() {
    let (s, mut l, mut c) = up();
    l.deliver(4, &[0, 0, 1, 0, 0xfe]);
    l.deliver(3, &[1, 2, 3]);
    s.run(c.send(&mut l, &s, Layer::Test, &[0, 1])).unwrap();
    assert_eq!(l.messages[0], [0xc0, 5, 2, 0, 0, 1]);
    assert_eq!(c.pending(), Some(Offer { id: 4, len: 5 }));
    assert_eq!(
        s.run(c.send(&mut l, &s, Layer::Test, &[3])),
        Err(Invalid::Pending.into())
    );
    assert_eq!(
        s.run(c.read(&mut l, &s, &mut [0; 4])),
        Err(Invalid::Buffer.into())
    );
    let mut dst = [0; 8];
    let r = s.run(c.poll(&mut l, &s, &mut dst)).unwrap().unwrap();
    assert_eq!(r.layer(), Some(Layer::Log));
    assert_eq!(r.bytes, [0, 0, 1, 0, 0xfe]);
    assert_eq!(l.messages[1], [32, 4, 5, 0, 0, 0, 0, 0, 0]);
    assert!(c.draining());
    assert!(c.pending().is_none());
    let r = s.run(c.poll(&mut l, &s, &mut dst)).unwrap().unwrap();
    assert_eq!(r.bytes, [1, 2, 3]);
    assert_eq!(l.messages[2], [64, 0, 0, 0]);
    assert!(!c.draining());
    assert_eq!(l.errors, 0);
    assert!(s.run(c.poll(&mut l, &s, &mut dst)).unwrap().is_none());
    assert_eq!(l.messages.len(), 4);
}
#[test]
fn discard_unknown_and_zero_length() {
    let (s, mut l, mut c) = up();
    l.deliver(90, &[0; 18]);
    l.deliver(0, &[]);
    let offer = s.run(c.prepare(&mut l, &s)).unwrap().unwrap();
    assert_eq!(offer.layer(), None);
    assert_eq!(offer.len, 18);
    assert_eq!(s.run(c.discard(&mut l, &s)), Ok(offer));
    assert_eq!(l.messages[1], [32, 90, 18, 0]);
    let b = s.run(c.poll(&mut l, &s, &mut [])).unwrap().unwrap();
    assert_eq!(b.bytes.len(), 0);
    assert_eq!(b.id, 0);
    assert_eq!(l.errors, 0);
    assert_eq!(
        s.run(c.send(&mut l, &s, Layer::Uci, &[])),
        Err(Invalid::Length.into())
    );
}
#[test]
fn malformed_echo_and_missing_radio() {
    for status in [
        [0x21, 0, 0, 0],
        [0x30, 0, 0, 0],
        [0x60, 0, 0, 0],
        [0x80, 0, 0, 0],
    ] {
        let (s, mut l, mut c) = up();
        l.inject(Inject::Status(status));
        let r = s.run(c.send(&mut l, &s, Layer::Test, &[7]));
        assert_eq!(r, Err(Fault::Header(u32::from_le_bytes(status)).into()));
        assert_eq!(l.messages.len(), 1);
    }
    let (s, mut l, mut c) = up();
    l.deliver(5, &[0, 1]);
    s.run(c.prepare(&mut l, &s)).unwrap();
    l.inject(Inject::Status([0x60, 5, 3, 0]));
    let mut buf = [0; 2];
    let r = s.run(c.read(&mut l, &s, &mut buf));
    assert!(matches!(r, Err(Error::Device(Fault::Header(_)))));
    assert!(c.pending().is_none());
    s.run(c.reset(&mut l, &s)).unwrap();
    l.inject(Inject::Status([255; 4]));
    assert_eq!(
        s.run(c.send(&mut l, &s, Layer::Test, &[1])),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn announcements_do_not_replenish_read_failure_budget() {
    let (s, mut l, mut c) = up();
    for expected in [State::Running, State::Failed] {
        l.deliver(5, &[0]);
        s.run(c.prepare(&mut l, &s)).unwrap().unwrap();
        l.inject(Inject::Corrupt([0x60, 5, 0, 0]));
        let mut buf = [0];
        let r = s.run(c.read(&mut l, &s, &mut buf));
        assert!(matches!(r, Err(Error::Device(Fault::Header(_)))));
        assert_eq!(c.state(), expected);
    }
}
#[test]
fn no_ambiguous_write_replay() {
    for k in 0..9 {
        for kind in [Kind::Gone, Kind::Device, Kind::Timeout] {
            let (s, mut l, mut c) = up();
            l.inject(Inject::Fail(k, kind));
            let r = s.run(c.send(&mut l, &s, Layer::Test, &[0; 5]));
            let expected = if kind == Kind::Gone {
                Error::Gone
            } else {
                Fault::Spi(kind).into()
            };
            assert_eq!(r, Err(expected));
            assert_eq!(l.messages.len(), 1);
            assert_eq!(l.messages[0].len(), k);
            assert!(!l.selected());
            assert_eq!(c.state(), State::Failed);
        }
    }
}

proptest! {
    #[test]
    fn stc_roundtrip(bytes:[u8;4]){
        prop_assert_eq!(Header::parse(bytes).bytes(),bytes);
        let reply=Header::parse(bytes);
        if let Ok(Some(offer))=reply.check(Header::PREPARE){
            prop_assert_eq!(reply.flags,Target::READY.0|Target::WAITING.0);
            prop_assert_eq!(offer.id,reply.id);
            prop_assert_eq!(offer.len,reply.len);
            prop_assert_eq!(offer.read().flags,Host::READ.0);
        }
    }
    #[test]
    fn arbitrary_payload(payload in prop::collection::vec(any::<u8>(),0..1024),id:u8){
        let (s,mut l,mut c)=up();l.deliver(id,&payload);
        let mut dst=[0;1024];
        let b=s.run(c.poll(&mut l,&s,&mut dst)).unwrap().unwrap();
        prop_assert_eq!(b.id,id);
        prop_assert_eq!(b.bytes,payload);
        prop_assert_eq!(l.queued(),0);
    }
}
