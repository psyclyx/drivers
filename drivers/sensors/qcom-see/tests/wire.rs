//! Client encoders against protoc 36.2 and malformed firmware messages.
use proptest::prelude::*;
use protobuf::{Message, Writer};
use qcom_see::{
    Binary32, Command, Data, Effect, Error, Invalid, Protocol, Rate, Request, Suid, Unsupported,
    event::{Accuracy, Schema, nanoseconds},
    request::{
        Batching, Custom, Delivery, Policy, RateType, Resample, Technology, Threshold,
        ThresholdType,
    },
    wire::{self, Incoming},
};
const ID: Suid = Suid {
    low: 1001,
    high: 2002,
};
// Synthetic sns_client_request_msg with all optional policy structures,
// then sns_client_glink_msg request and indication from upstream schemas.
const CLIENT:&[u8]=b"\x0a\x12\x09\xe9\x03\x00\x00\x00\x00\x00\x00\x11\xd2\x07\x00\x00\x00\x00\x00\x00\x15\x01\x02\x00\x00\x1a\x0e\x08\x01\x10\x01\x1d\x80\x00\x00\x00\x1d\x81\x00\x00\x00\x22\x1d\x0a\x0c\x08\xd0\x86\x03\x10\xa0\xc2\x1e\x18\x01\x20\x01\x12\x05\x0d\x00\x00\xc8\x42\x18\x01\x22\x04\x08\x01\x08\x02\x2a\x04\x08\x00\x10\x01\x32\x0c\x08\x02\x15\x00\x00\x80\x3f\x15\x00\x00\x00\x40\x38\x01";
const GLINK:&[u8]=b"\x1a\x65\x0d\x00\x80\x00\x00\x12\x5e\x0a\x12\x09\xe9\x03\x00\x00\x00\x00\x00\x00\x11\xd2\x07\x00\x00\x00\x00\x00\x00\x15\x01\x02\x00\x00\x1a\x0e\x08\x01\x10\x01\x1d\x80\x00\x00\x00\x1d\x81\x00\x00\x00\x22\x1d\x0a\x0c\x08\xd0\x86\x03\x10\xa0\xc2\x1e\x18\x01\x20\x01\x12\x05\x0d\x00\x00\xc8\x42\x18\x01\x22\x04\x08\x01\x08\x02\x2a\x04\x08\x00\x10\x01\x32\x0c\x08\x02\x15\x00\x00\x80\x3f\x15\x00\x00\x00\x40\x38\x01";
const IND:&[u8]=b"\x92\x04\x50\x0d\x00\x80\x00\x00\x12\x49\x0a\x12\x09\xe9\x03\x00\x00\x00\x00\x00\x00\x11\xd2\x07\x00\x00\x00\x00\x00\x00\x12\x21\x0d\x01\x04\x00\x00\x11\x3d\x1c\xdc\xdf\x02\x00\x00\x00\x1a\x11\x0d\x00\x00\xa0\x3f\x0d\x00\x00\x00\xc0\x0d\x00\x00\x60\x40\x10\x03\x12\x10\x0d\x81\x00\x00\x00\x11\x3e\x1c\xdc\xdf\x02\x00\x00\x00\x1a\x00";
const QMI: Protocol = Protocol::Qmi { jumbo: true };
fn stream() -> Request<'static> {
    const VALUES: &[Binary32] = &[
        Binary32::from_bits(0x3f80_0000),
        Binary32::from_bits(0x4000_0000),
    ];
    let mut req = Request::new(ID, Command::Stream(Rate::millihertz(100_000).unwrap()));
    req.policy = Policy {
        delivery: Delivery::Defer,
        defer: &[128, 129],
        batching: Some(Batching {
            period: 50_000,
            flush: Some(500_000),
            flush_only: true,
            maximum: true,
        }),
        passive: true,
        permissions: &[Technology::Sensors, Technology::Audio],
        resample: Some(Resample {
            rate: RateType::Fixed,
            filter: true,
        }),
        threshold: Some(Threshold {
            kind: ThresholdType::Absolute,
            values: VALUES,
        }),
        technology: Some(Technology::Sensors),
        ..Policy::APPS
    };
    req
}
#[test]
fn protoc_full_request() {
    let mut raw = [0; 256];
    let req = stream();
    let n = req.encode(&mut raw).unwrap();
    assert_eq!(&raw[..n], CLIENT);
    for protocol in [Protocol::Glink, Protocol::Ipc] {
        let n = protocol.request(&mut raw, 0, 32768, req).unwrap();
        assert_eq!(&raw[..n], GLINK);
    }
    let n = QMI.request(&mut raw, 0xab12, 0, req).unwrap();
    let prefix = [0, 0x12, 0xab, 0x20, 0, 103, 0, 1, 96, 0, 94, 0];
    assert_eq!(&raw[..prefix.len()], prefix);
    assert_eq!(&raw[12..n - 4], CLIENT);
    assert_eq!(&raw[n - 4..n], &[0x10, 1, 0, 1]);
    for len in 0..n {
        assert!(QMI.request(&mut raw[..len], 1, 0, req).is_err());
    }
}
#[test]
fn protoc_indication() {
    for p in [Protocol::Ipc, Protocol::Glink] {
        let Incoming::Report(report) = p.parse(IND).unwrap() else {
            panic!()
        };
        assert_eq!(report.client, 32768);
        assert_eq!(report.batch.suid, ID);
        let mut it = report.batch.events();
        let sample = it.next().unwrap();
        assert_eq!(sample.timestamp, 12_345_678_909);
        let Data::Sample(s) = sample.decode(Schema::Standard).unwrap() else {
            panic!()
        };
        assert_eq!(s.accuracy, Accuracy::High);
        assert_eq!(s.data.scaled::<3>(1000), Ok([1250, -2000, 3500]));
        assert!(s.data.read::<2>().is_err());
        assert!(s.data.read::<4>().is_err());
        assert_eq!(
            it.next().unwrap().decode(Schema::Standard),
            Ok(Data::Flushed)
        );
        assert!(it.next().is_none());
        for n in 0..IND.len() {
            assert!(p.parse(&IND[..n]).is_err());
        }
    }
}
#[test]
fn envelope_limits_and_identifiers() {
    assert_eq!(wire::service(7).unwrap().qmi_parts(), (1, 7));
    assert_eq!(wire::service(7).unwrap().id, 400);
    assert!(wire::service(1 << 24).is_none());
    let mut raw = [0; 1200];
    assert!(Protocol::Glink.request(&mut raw, 0, 0, stream()).is_err());
    assert!(Protocol::Ipc.connection(&mut raw, Some(0)).is_err());
    assert!(QMI.connection(&mut raw, None).is_err());
    assert_eq!(
        Protocol::Glink.version(&mut raw, 1),
        Err(Error::Unsupported(Unsupported::Version))
    );
    let v = QMI.version(&mut raw, 22).unwrap();
    assert_eq!(&raw[..v], &[0, 22, 0, 36, 0, 5, 0, 16, 2, 0, 0, 0]);
    let large = Request::new(
        ID,
        Command::Custom(Custom {
            id: 700,
            payload: &[44; 1000],
            effect: Effect::Query,
        }),
    );
    assert_eq!(
        QMI.request(&mut raw, 1, 0, large),
        Err(Error::Invalid(Invalid::Length))
    );
    let mut n = 0;
    for k in 900..1000 {
        let rq = Request::new(
            ID,
            Command::Custom(Custom {
                id: 700,
                payload: &[44; 1000][..k],
                effect: Effect::Query,
            }),
        );
        if let Ok(len) = QMI.request(&mut raw, 1, 0, rq) {
            n = len;
        }
    }
    assert_eq!(n, wire::REQUEST_BYTES);
}
#[test]
fn reject_invalid_policy_before_encoding() {
    for bits in [0, 0x8000_0000, 0x7fc0_1234, 0x7f80_0000, 0xbf80_0000] {
        assert!(Rate::new(Binary32::from_bits(bits)).is_none());
    }
    assert!(Request::lookup("x\0").validate().is_err());
    assert!(
        Request::new(ID, Request::lookup("x").command)
            .validate()
            .is_err()
    );
    assert!(
        Request::new(Suid::DIRECTORY, Command::OnChange)
            .validate()
            .is_err()
    );
    for id in [0, 2, 10, 128, 255, 256, 511, 768, u32::MAX] {
        let command = Command::Custom(Custom {
            id,
            payload: &[],
            effect: Effect::Subscribe,
        });
        assert!(Request::new(ID, command).validate().is_err());
    }
    let mut q = stream();
    q.policy.batching.as_mut().unwrap().flush = Some(1);
    assert!(q.validate().is_err());
    q.policy.batching = None;
    q.policy.threshold.as_mut().unwrap().values = &[];
    assert!(q.validate().is_err());
    let values = [Binary32::from_bits(0xff80_0000)];
    q.policy.threshold.as_mut().unwrap().values = &values;
    assert!(q.validate().is_err());
}
#[test]
fn qmi_rejects_lengths_unknown_fields_and_wrong_directions() {
    let mut raw = [0; 100];
    for body in [&[][..], &[1], &[1, 0], &[0, 0, 0], &[0, 0]] {
        let mut w = qmi::Builder::new(&mut raw, qmi::Header::indication(wire::REPORT)).unwrap();
        w.u64(1, 3).unwrap();
        w.bytes(2, body).unwrap();
        let n = w.finish().unwrap();
        assert!(QMI.parse(&raw[..n]).is_err());
    }
    for tag in [1, 2, 0x10, 0x11] {
        let mut w =
            qmi::Builder::new(&mut raw, qmi::Header::request(3, wire::COMMAND).response()).unwrap();
        w.status(qmi::Status::OK).unwrap();
        w.u8(tag, 42).unwrap();
        let n = w.finish().unwrap();
        assert!(QMI.parse(&raw[..n]).is_err());
    }
    let n = QMI
        .request(&mut raw, 3, 0, Request::lookup("accel"))
        .unwrap();
    assert!(QMI.parse(&raw[..n]).is_err());
    let mut d = IND.to_vec();
    d.extend_from_slice(&[0x0a, 0]);
    assert!(Protocol::Glink.parse(&d).is_err());
}
proptest! {
 #[test]
 fn all_rates_and_ticks(bits in any::<u32>(),ticks in any::<u64>(),hz in any::<u64>()){
 let valid=bits>0&&bits<0x7f80_0000;
 let rate=Rate::new(Binary32::from_bits(bits));
 prop_assert_eq!(rate.is_some(),valid);
 if let Some(rate)=rate{prop_assert_eq!(rate.hertz().to_bits(),bits);}
 let expected=if let Some(seconds)=ticks.checked_div(hz){
 let rem=ticks%hz;
 seconds.checked_mul(1_000_000_000).and_then(|base|base.checked_add((u128::from(rem)*1_000_000_000/u128::from(hz)) as u64))
 }else{None};
 prop_assert_eq!(nanoseconds(ticks,hz),expected);
 }
 #[test]
 fn request_round_trip(low in any::<u64>(),high in any::<u64>(),id in 512u32..768,payload in prop::collection::vec(any::<u8>(),0..315),jumbo in any::<bool>(),txn in any::<u16>()){
 let suid=Suid{low,high};
 let r=Request::new(suid,Command::Custom(Custom{id,payload:&payload,effect:Effect::Query}));
 let mut out=[0;512];
 let n=Protocol::Qmi{jumbo}.request(&mut out,txn,0,r).unwrap();
 let q=qmi::Message::parse(&out[..n]).unwrap();
 prop_assert_eq!(q.header,qmi::Header::request(txn,wire::COMMAND));
 prop_assert_eq!(q.u8(0x10),Ok(u8::from(jumbo)));
 let field=q.bytes(1).unwrap();
 prop_assert_eq!(u16::from_le_bytes([field[0],field[1]]) as usize,field.len()-2);
 let m=Message::parse(&field[2..]).unwrap();
 prop_assert_eq!(Suid::parse(m.required(1).unwrap().message().unwrap()),Ok(suid));
 prop_assert_eq!(m.required(2).unwrap().fixed32().unwrap(),id);
 let req=m.required(4).unwrap().message().unwrap();
 prop_assert_eq!(req.required(2).unwrap().bytes().unwrap(),payload);
 }
 #[test]
 fn arbitrary_datagrams(data in prop::collection::vec(any::<u8>(),0..255)){
 for protocol in [QMI,Protocol::Glink,Protocol::Ipc]{
 if let Ok(Incoming::Report(report))=protocol.parse(&data){
 for e in report.batch.events(){if e.decode(Schema::Standard).is_ok(){prop_assert!(e.payload.len()<=data.len());}}
 }
 }
 let mut buf=[0;512];
 let mut w=Writer::new(&mut buf);
 w.message(0x42,|w|{w.fixed32(1,12)?;w.bytes(2,&data)}).unwrap();
 if let Ok(Incoming::Report(r))=Protocol::Glink.parse(w.finish()){
 prop_assert!(r.batch.events().count()<=data.len());
 }
 }
}

#[test]
fn device_context_and_optional_threshold() {
    use qcom_see::{
        Event,
        event::{ContextData, DeviceContext},
    };
    let event = Event {
        suid: ID,
        id: 777,
        timestamp: 12,
        payload: &[8, 2, 18, 7, 13, 32, 3, 0, 0, 18, 0],
    };
    assert_eq!(
        event.decode(Schema::DeviceContext),
        Ok(Data::Context(DeviceContext {
            state: Some(2),
            data: Some(ContextData {
                id: Some(800),
                payload: Some(&[])
            }),
        }))
    );
    assert_eq!(
        event.decode(Schema::Standard),
        Ok(Data::Opaque(event.payload))
    );
    assert!(
        Event {
            payload: &[18, 1, 13],
            ..event
        }
        .decode(Schema::DeviceContext)
        .is_err()
    );
    let mut dst = [0; 96];
    for value in [0xbf80_0000, 0x7f80_0000, 0x7fc0_0000] {
        let command = Command::HumanPresence(Some(Binary32::from_bits(value)));
        assert_eq!(
            Request::new(ID, command).encode(&mut dst),
            Err(Error::Invalid(Invalid::Request))
        );
    }
    for (command, bytes) in [
        (Command::HumanPresence(None), &[][..]),
        (
            Command::HumanPresence(Binary32::from_scaled(1500, 1000)),
            &[13, 0, 0, 192, 63],
        ),
        (Command::Hinge([3, 7]), &[8, 3, 8, 7]),
    ] {
        let n = Request::new(ID, command).encode(&mut dst).unwrap();
        let m = Message::parse(&dst[..n]).unwrap();
        assert_eq!(m.required(2).unwrap().fixed32(), Ok(512));
        let standard = m.required(4).unwrap().message().unwrap();
        assert_eq!(standard.required(2).unwrap().bytes(), Ok(bytes));
    }
}
