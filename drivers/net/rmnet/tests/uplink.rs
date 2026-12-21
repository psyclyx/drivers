//! Uplink framing, aggregate publication and credit reservation.
mod common;
use common::{Banks, KEY, MUX, config, format, ip, udp, world};
use hw::{
    Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use qmap::{Metadata, Mode};
use raw_ip::{Headers, Status};
use rmnet::{Checksum, Config, Control, Error, Inbound, Invalid, Route, State};
use rmnet_model::{Model, ModelConfig};

#[test]
fn all_framing_modes_complete_tcp_and_udp() {
    let s = world();
    for mode in [Mode::Plain, Mode::UplinkV4, Mode::V5] {
        let link = format(mode);
        let mut peer = Model::new(ModelConfig {
            format: link,
            loopback: true,
            ..ModelConfig::default()
        });
        let mut banks = Banks::default();
        let mut c = banks.start(&s, Config::LINUX, link);
        let mut buf = [0; 512];
        let mut expected = Vec::new();
        let mut batch = c.batch(&mut buf).unwrap();
        for v6 in [false, true] {
            for tcp in [false, true] {
                let mut b = ip(v6, tcp, b"four!");
                let headers = Headers::parse(b.as_slice()).unwrap();
                expected.push(b.clone());
                b[headers.checksum()..headers.checksum() + 2].fill(0xcc);
                if !v6 {
                    b[10] = 0;
                }
                let route = Route {
                    checksum: Checksum::Offload,
                    ..Route::new(MUX)
                };
                batch.push(s.now(), route, b.as_slice()).unwrap();
            }
        }
        assert_eq!(batch.count(), 4);
        for item in link.up.mode.frames(batch.wire()) {
            let frame = item.unwrap();
            match frame.metadata() {
                Metadata::None => assert_eq!(mode, Mode::Plain),
                Metadata::Insert(i) => assert!(i.enabled),
                Metadata::Check(v) => assert!(v.valid),
                _ => panic!(),
            }
        }
        assert!(batch.try_send(&s, &mut peer).unwrap());
        assert_eq!(batch.try_send(&s, &mut peer), Err(Invalid::State.into()));
        drop(batch);
        assert_eq!(peer.history.len(), 1);
        assert_eq!(peer.packets.len(), 4);
        let response = peer.queue.pop_front().unwrap();
        let mut rx = c.receive(response.as_slice()).unwrap();
        for bytes in expected {
            let completed = peer.packets.pop_front().unwrap();
            assert_eq!(completed.mux, MUX);
            assert_eq!(completed.bytes, bytes);
            assert_eq!(completed.offloaded, mode != Mode::Plain);
            let Some(Inbound::Packet(frame)) = rx.next(&mut c, s.now()).unwrap() else {
                panic!()
            };
            assert_eq!(raw_ip::verify(&frame.bytes), Ok(Status::Valid));
            let mut got = vec![0; bytes.len()];
            frame.bytes.copy(&mut got).unwrap();
            assert_eq!(got, bytes);
        }
        assert!(rx.next(&mut c, s.now()).unwrap().is_none());
        assert_eq!(rx.consumed(), response.len());
    }
}
#[test]
fn publish_or_drop_is_atomic_for_credit() {
    let s = world();
    let mut banks = Banks::default();
    let cfg = Config {
        initial: 80,
        ..config(Control::Qmi)
    };
    let mut c = banks.bearer(&s, cfg);
    let mut bytes = [0; 256];
    let mut peer = Model::default();
    peer.busy = 1;
    let data = udp(&[0; 20]);
    let route = Route::new(MUX);
    {
        let mut tx = c.batch(&mut bytes).unwrap();
        tx.push(s.now(), route, data.as_slice()).unwrap();
        tx.push(s.now(), route, data.as_slice()).unwrap();
        assert_eq!(
            tx.push(s.now(), route, data.as_slice()),
            Err(Invalid::Blocked.into())
        );
        assert!(!tx.try_send(&s, &mut peer).unwrap());
        assert_eq!(peer.history.len(), 0);
    }
    assert_eq!(c.credit(KEY).unwrap().remaining, 80);
    assert!(!c.has_feedback());
    let mut tx = c.batch(&mut bytes).unwrap();
    tx.push(s.now(), route, data.as_slice()).unwrap();
    assert!(tx.try_send(&s, &mut peer).unwrap());
    drop(tx);
    let credit = c.credit(KEY).unwrap();
    assert_eq!((credit.remaining, credit.in_flight), (32, 48));
    assert!(!c.has_feedback());
    let mut tx = c.batch(&mut bytes).unwrap();
    tx.push(s.now(), route, data.as_slice()).unwrap();
    tx.commit(s.now()).unwrap();
    assert_eq!(c.credit(KEY).unwrap().remaining, 0);
    assert!(c.has_feedback());
    assert!(matches!(
        c.batch(&mut bytes),
        Err(Error::Invalid(Invalid::Pending))
    ));
}
#[test]
fn aggregate_threshold_deadline_and_sparse_traffic() {
    let s = world();
    let mut f = format(Mode::Plain);
    f.up.datagrams = 2;
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, f);
    let mut buf = [0; 128];
    let now = s.now();
    let route = Route::new(MUX);
    let b = udp(b"abc");
    let mut tx = c.batch(&mut buf).unwrap();
    assert_eq!(tx.push(now, route, b.as_slice()).unwrap(), 36);
    assert!(!tx.ready(now + us(999)));
    assert!(tx.ready(now + ms(1)));
    assert_eq!(
        tx.push(now + ms(1), route, b.as_slice()),
        Err(Invalid::Flush.into())
    );
    tx.push(now, route, b.as_slice()).unwrap();
    assert!(tx.ready(now));
    assert_eq!(tx.remaining(), 56);
    tx.commit(now).unwrap();
    let mut tx = c.batch(&mut buf).unwrap();
    tx.push(now + ms(11), route, b.as_slice()).unwrap();
    assert!(tx.ready(now + ms(11)));
}
#[test]
fn standalone_priority_and_ack_bypass() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(
        &s,
        Config {
            priority_ack: true,
            ..Config::LINUX
        },
        format(Mode::V5),
    );
    let mut buf = [0; 256];
    let normal = Route::new(MUX);
    let data = udp(b"data");
    let ack = ip(false, true, &[]);
    let mut tx = c.batch(&mut buf).unwrap();
    tx.push(s.now(), normal, data.as_slice()).unwrap();
    assert_eq!(
        tx.push(s.now(), normal, ack.as_slice()),
        Err(Invalid::Flush.into())
    );
    tx.commit(s.now()).unwrap();
    let mut tx = c.batch(&mut buf).unwrap();
    tx.push(s.now(), normal, ack.as_slice()).unwrap();
    assert!(tx.ready(s.now()));
    let frame = Mode::V5.parse(tx.wire()).unwrap();
    assert_eq!(
        frame.metadata(),
        Metadata::Check(qmap::Checksum {
            valid: false,
            priority: true
        })
    );
    assert_eq!(
        tx.push(s.now(), normal, data.as_slice()),
        Err(Invalid::Flush.into())
    );
}
#[test]
fn append_rejects_unknown_interfaces_bad_ip_and_overflow() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.start(&s, Config::LINUX, format(Mode::Plain));
    let mut buf = [0; 76];
    let route = Route::new(MUX);
    let data = udp(b"hello");
    assert!(matches!(
        c.batch(&mut buf[..2]),
        Err(Error::Invalid(Invalid::Space))
    ));
    let mut tx = c.batch(&mut buf).unwrap();
    assert!(tx.push(s.now(), Route::new(9), data.as_slice()).is_err());
    assert_eq!(
        tx.push(s.now(), route, &[0; 1501]),
        Err(Invalid::Length.into())
    );
    assert!(tx.push(s.now(), route, &[0; 40]).is_err());
    let mut wrong = data.clone();
    wrong.push(2);
    assert_eq!(
        tx.push(s.now(), route, wrong.as_slice()),
        Err(Invalid::Length.into())
    );
    let size = tx.push(s.now(), route, data.as_slice()).unwrap();
    let original = tx.wire().to_vec();
    assert_eq!(size, 40);
    assert_eq!(
        tx.push(s.now(), route, data.as_slice()),
        Err(Invalid::Flush.into())
    );
    let mut fragment = data.clone();
    fragment[6] = 0x20;
    assert_eq!(
        tx.push(
            s.now(),
            Route {
                checksum: Checksum::Offload,
                ..route
            },
            fragment.as_slice()
        ),
        Err(Invalid::Packet(raw_ip::Error::Fragment).into())
    );
    assert_eq!(tx.wire(), original);
    assert_eq!(tx.count(), 1);
}
#[test]
fn removal_does_not_leave_an_active_link() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    let mut peer = Model::default();
    peer.vanish_at(1);
    let mut buf = [0; 128];
    let mut tx = c.batch(&mut buf).unwrap();
    tx.push(s.now(), Route::new(MUX), udp(b"test").as_slice())
        .unwrap();
    assert_eq!(tx.try_send(&s, &mut peer).unwrap_err().kind(), Kind::Gone);
    drop(tx);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.credit(KEY), None);
}
proptest! {
 #[test]
 fn software_repair_and_precise_size(v6 in any::<bool>(),tcp in any::<bool>(),n in 0..240usize,alignment in 0..=6u8){
 let s=world();let mut banks=Banks::default();let mut f=format(Mode::V5);f.alignment=1<<alignment;
 let mut c=banks.start(&s,Config::LINUX,f);let mut buf=[0;512];let mut data=ip(v6,tcp,&vec![0x38;n]);let h=Headers::parse(data.as_slice()).unwrap();let expected=data.clone();data[h.checksum()..h.checksum()+2].fill(0x55);
 let mut tx=c.batch(&mut buf).unwrap();let size=tx.push(s.now(),Route{checksum:Checksum::Software,..Route::new(MUX)},data.as_slice()).unwrap();
 prop_assert_eq!(size,8+data.len().next_multiple_of(1<<alignment));
 let frame=Mode::V5.parse(tx.wire()).unwrap();let mut received=vec![0;expected.len()];frame.payload().copy(&mut received).unwrap();prop_assert_eq!(expected,received);
 }
}
