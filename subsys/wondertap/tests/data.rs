//! Authorized IBSS data, aggregation and split completion ownership.
mod common;
use common::{mac, profile};
use eth::{MacAddr, crc};
use hw::time::ms;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use wlan::{
    frame::{AggregateBuilder, Data, Msdu},
    radiotap::Packet,
};
use wondertap::{
    Batch, Config, Controller, Error, Fault, Features, Fragment, Invalid, Receiver, data,
};
use wondertap_model::Model;

fn up(id: u8) -> (Controller, Model) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::default();
    let mut tap = Controller::new(Config::linux(profile(id))).unwrap();
    s.run(tap.start(&mut model, &s)).unwrap();
    (tap, model)
}
fn packet() -> Vec<u8> {
    let (mut tap, peer) = up(1);
    peer.on_air(&tap.transmit(mac(2), 5, b"hello", false).unwrap(), 101, -57)
        .unwrap()
}
#[test]
fn qos_addresses_and_per_tid_sequences() {
    let (mut tap, _) = up(1);
    for (tid, seq) in [(1, 0), (2, 0), (1, 1), (2, 1), (15, 0), (1, 2)] {
        let tx = tap.transmit(mac(2), tid, b"hello", false).unwrap();
        assert_eq!(tx.tid(), tid);
        assert_eq!(tx.metadata(), [1, 8, tid, 0]);
        let bytes = [&tx.prefix()[..], tx.body()].concat();
        let rx = Packet::parse(&bytes).unwrap();
        assert_eq!(rx.frame.sequence(), Some((seq, 0)));
        assert_eq!(rx.frame.qos(), Some(u16::from(tid)));
        assert_eq!(rx.frame.addresses(), Some((mac(2).0, mac(1).0)));
        assert_eq!(rx.frame.bssid(), Some(profile(1).bssid.0));
        assert_eq!(rx.frame.payload(), b"hello");
    }
    let tx = tap.transmit(MacAddr::BROADCAST, 0, b"data", false).unwrap();
    assert_eq!(tx.metadata(), [0, 8, 0, 0]);
    assert_eq!(
        tap.transmit(mac(2), 16, b"x", false).unwrap_err(),
        Invalid::Tid.into()
    );
    assert_eq!(
        tap.transmit(mac(2), 0, &[0; data::MSDU + 1], false)
            .unwrap_err(),
        Invalid::Length.into()
    );
    assert!(tap.transmit(mac(1), 0, b"x", false).is_err());
    assert!(tap.transmit(MacAddr::ZERO, 0, b"x", false).is_err());
}
#[test]
fn single_zero_copy_with_and_without_fcs_flag() {
    let (tap, _) = up(2);
    let id = tap.binding().unwrap();
    let mut bytes = packet();
    let mut rx = Receiver::new(&mut []);
    let got = rx
        .push(&tap, id, Fragment::Single, &bytes)
        .unwrap()
        .unwrap();
    assert_eq!(got.source(), mac(1));
    assert_eq!(got.destination(), mac(2));
    assert_eq!(got.packet().status.tsf, Some(101));
    assert_eq!(got.packet().status.signal, Some(-57));
    let Data::Single(msdu) = got.clear().unwrap() else {
        panic!("expected single")
    };
    assert_eq!(msdu.body.as_ptr(), bytes[49..].as_ptr());
    bytes[16] = 0;
    let mut forced = rx.with_fcs();
    let got = forced
        .push(&tap, id, Fragment::Single, &bytes)
        .unwrap()
        .unwrap();
    assert_eq!(got.packet().frame.payload(), b"hello");
    bytes[49] ^= 0x10;
    assert_eq!(
        forced.push(&tap, id, Fragment::Single, &bytes).unwrap_err(),
        Fault::Integrity.into()
    );
}
#[test]
fn padding_excluded_from_crc() {
    let (tap, _) = up(2);
    let mut bytes = packet();
    bytes.splice(49..49, [0xa5, 0x5a]);
    bytes[16] |= 32;
    let mut rx = Receiver::new(&mut []);
    let got = rx
        .push(&tap, tap.binding().unwrap(), Fragment::Single, &bytes)
        .unwrap()
        .unwrap();
    assert_eq!(got.packet().frame.payload(), b"hello");
}
#[test]
fn every_aggregate_subframe_is_checked() {
    let (mut a, peer) = up(1);
    let (b, _) = up(2);
    let payload = |source: MacAddr| Msdu {
        source: source.0,
        destination: mac(2).0,
        body: b"hello",
    };
    let mut scratch = [0; 128];
    let mut aggregate = AggregateBuilder::new(&mut scratch);
    aggregate.push(payload(mac(1))).unwrap();
    aggregate.push(payload(mac(1))).unwrap();
    let tx = a.transmit(mac(2), 1, aggregate.bytes(), true).unwrap();
    assert!(tx.aggregated());
    let mut bytes = peer.on_air(&tx, 0, -10).unwrap();
    let mut rx = Receiver::new(&mut []);
    let got = rx
        .push(&b, b.binding().unwrap(), Fragment::Single, &bytes)
        .unwrap()
        .unwrap();
    let Data::Aggregate(parts) = got.clear().unwrap() else {
        panic!("expected aggregate")
    };
    assert_eq!(parts.count(), 2);
    bytes[49 + 20 + 11] ^= 4;
    repair(&mut bytes);
    assert_eq!(
        rx.push(&b, b.binding().unwrap(), Fragment::Single, &bytes)
            .unwrap_err(),
        Fault::Packet.into()
    );
    aggregate.push(payload(mac(4))).unwrap();
    assert_eq!(
        a.transmit(mac(2), 2, aggregate.bytes(), true).unwrap_err(),
        Invalid::Aggregate.into()
    );
}
fn repair(bytes: &mut [u8]) {
    let n = bytes.len() - 4;
    let fcs = crc::fcs(&bytes[23..n]);
    bytes[n..].copy_from_slice(&fcs.to_le_bytes());
}
#[test]
fn channel_bssid_and_destination_filters_and_invalid_controls() {
    let (tap, _) = up(2);
    let mut rx = Receiver::new(&mut []);
    let id = tap.binding().unwrap();
    for (index, mask, expected) in [
        (16, 64, Fault::Integrity),
        (18, 4, Fault::Filtered),
        (23, 8, Fault::Filtered),
        (24, 1, Fault::Filtered),
        (24, 4, Fault::Packet),
        (27 + 5, 4, Fault::Filtered),
        (33, 1, Fault::Filtered),
        (39 + 5, 4, Fault::Filtered),
        (45, 4, Fault::Packet),
    ] {
        let mut bytes = packet();
        bytes[index] ^= mask;
        repair(&mut bytes);
        assert_eq!(
            rx.push(&tap, id, Fragment::Single, &bytes).unwrap_err(),
            Error::Device(expected)
        );
    }
    let bytes = packet();
    for n in 0..bytes.len() {
        assert!(rx.push(&tap, id, Fragment::Single, &bytes[..n]).is_err());
    }
}
#[test]
fn protected_payload_requires_an_explicit_verification_handoff() {
    let (tap, _) = up(2);
    let mut rx = Receiver::new(&mut []);
    let mut bytes = packet();
    bytes[24] |= 0x40;
    repair(&mut bytes);
    let got = rx
        .push(&tap, tap.binding().unwrap(), Fragment::Single, &bytes)
        .unwrap()
        .unwrap();
    assert_eq!(got.clear().unwrap_err(), Fault::Integrity.into());
    let Data::Single(part) = got.authenticated(b"verified").unwrap() else {
        panic!("expected data")
    };
    assert_eq!(part.body, b"verified");
}
#[test]
fn split_completion_chain_bounds_loss_and_epoch() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut tap, mut radio) = up(2);
    let old = tap.binding().unwrap();
    let mut scratch = [0; 64];
    let mut rx = Receiver::new(&mut scratch);
    let bytes = packet();
    assert!(rx.push(&tap, old, Fragment::Middle, &bytes).is_err());
    rx.push(&tap, old, Fragment::First, &bytes[..8]).unwrap();
    assert_eq!(
        rx.push(&tap, old, Fragment::Middle, &bytes).unwrap_err(),
        Invalid::Length.into()
    );
    assert_eq!(rx.buffered(), 0);
    rx.push(&tap, old, Fragment::First, &bytes[..8]).unwrap();
    s.run(tap.stop(&mut radio, &s)).unwrap();
    s.run(tap.start(&mut radio, &s)).unwrap();
    let new = tap.binding().unwrap();
    assert_ne!(old, new);
    assert_eq!(
        rx.push(&tap, old, Fragment::Last, &bytes[8..]).unwrap_err(),
        Invalid::Binding.into()
    );
    assert_eq!(
        rx.push(&tap, new, Fragment::Last, &bytes[8..]).unwrap_err(),
        Fault::Fragment.into()
    );
    rx.push(&tap, new, Fragment::First, &bytes[..4]).unwrap();
    rx.push(&tap, new, Fragment::First, &bytes[..8]).unwrap();
    rx.push(&tap, new, Fragment::Middle, &bytes[8..30]).unwrap();
    let got = rx
        .push(&tap, new, Fragment::Last, &bytes[30..])
        .unwrap()
        .unwrap();
    assert_eq!(got.packet().frame.payload(), b"hello");
    assert_eq!(rx.buffered(), 0);
}
#[test]
fn batch_deadline_from_first_packet() {
    let mut p = profile(1);
    assert_eq!(Batch::LINUX.remaining(p, 8000, ms(1)), ms(2));
    assert_eq!(Batch::LINUX.remaining(p, 8001, ms(1)), ms(0));
    assert_eq!(Batch::LINUX.remaining(p, 1, ms(4)), ms(0));
    p.features = Features::NONE;
    assert_eq!(Batch::LINUX.remaining(p, 500, ms(0)), ms(0));
}
proptest! {
    #[test]
    fn arbitrary_input_is_bounded(bytes in proptest::collection::vec(any::<u8>(),0..128)){
        let (tap,_)=up(2);
        let mut rx=Receiver::new(&mut []);
        if let Ok(Some(frame))=rx.push(&tap,tap.binding().unwrap(),Fragment::Single,&bytes){
            prop_assert_eq!(frame.packet().frame.bssid(),Some(profile(2).bssid.0));
            prop_assert!(frame.destination()==mac(2)||frame.destination().is_multicast());
        }
    }
    #[test]
    fn any_split_reassembles(cut in 1usize..58){
        let (tap,_)=up(2);
        let id=tap.binding().unwrap();
        let mut scratch=[0;64];
        let mut rx=Receiver::new(&mut scratch);
        let bytes=packet();
        prop_assert_eq!(bytes.len(),58);
        prop_assert!(rx.push(&tap,id,Fragment::First,&bytes[..cut]).unwrap().is_none());
        let got=rx.push(&tap,id,Fragment::Last,&bytes[cut..]).unwrap().unwrap();
        prop_assert_eq!(got.packet().frame.payload(),b"hello");
    }
}
