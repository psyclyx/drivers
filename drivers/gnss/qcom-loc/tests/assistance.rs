//! Assistance source negotiation, transfer sequencing and user decisions.
mod common;
use common::{ignore, pair, ready, subscription};
use proptest::prelude::*;
use qcom_loc::{Assistance, Coordinates, Error, Event, Fault, Fix, Invalid, Step, Upload};
use qcom_loc_model::Order;
use qmi::{
    Message,
    loc::{self, assist, fix, ni},
    radio::{Empty, Method, Notice, Octets},
};

#[test]
fn uploaded_parts_are_acknowledged_in_order() {
    let (s, mut c, mut p) = ready();
    p.peer.service.limits = assist::Limits {
        file: 4096,
        part: 640,
    };
    let info = s
        .run(c.execute(&mut p, &s, loc::Source, Empty, &mut ignore))
        .unwrap();
    let limits = info.limits.unwrap();
    assert_eq!(c.device().limits(), Some(limits));
    let content = [0x77; 1666];
    let file = Upload::new(Assistance::Orbits, &content, Some(0), limits).unwrap();
    assert_eq!(file.parts(), 3);
    assert_eq!(file.part(3).unwrap().bytes.0.len(), 386);
    p.order = Order::Early;
    s.run(c.upload(&mut p, &s, file, &mut ignore)).unwrap();
    assert_eq!(p.peer.service.parts, [1, 2, 3]);
    assert_eq!(p.peer.service.uploaded, content);
    let sent = c.device().progress().unwrap();
    assert!(sent.complete());
    assert_eq!(sent.offset, 1666);
    let excess = assist::Fragment {
        size: 641,
        parts: 1,
        part: 1,
        bytes: Octets(&[1; 641]),
        format: None,
    };
    assert_eq!(
        c.begin(&s, loc::Orbits, excess),
        Err(Error::Invalid(Invalid::Config))
    );
}
#[test]
fn held_reply_resumes_transfer_without_replay() {
    let (s, mut c, mut p) = pair();
    let bytes = [2; 2049];
    let file = Upload::new(Assistance::Xtra, &bytes, None, p.peer.service.limits).unwrap();
    p.order = Order::Hold;
    let err = s.run(c.upload(&mut p, &s, file, &mut ignore));
    assert!(matches!(err, Err(Error::Timeout { .. })));
    assert_eq!(p.peer.service.parts, [1]);
    assert_eq!(c.device().progress(), None);
    let other = Upload::new(
        Assistance::Xtra,
        &bytes[..2048],
        None,
        p.peer.service.limits,
    )
    .unwrap();
    assert_eq!(
        s.run(c.upload(&mut p, &s, other, &mut ignore)),
        Err(Error::Invalid(Invalid::Transfer))
    );
    p.release();
    s.run(c.upload(&mut p, &s, file, &mut ignore)).unwrap();
    assert_eq!(p.peer.service.parts, [1, 2, 3]);
    assert_eq!(c.device().progress().unwrap().offset, 2049);
}
#[test]
fn gaps_and_crossed_part_receipts() {
    let (s, mut c, mut p) = pair();
    let bytes = [1; 1025];
    let file = Upload::new(Assistance::Xtra, &bytes, None, p.peer.service.limits).unwrap();
    let first = file.part(1).unwrap();
    let second = file.part(2).unwrap();
    assert!(c.begin(&s, loc::Xtra, second).is_err());
    p.post(
        loc::Done(loc::Xtra),
        assist::Receipt {
            status: 0,
            part: Some(2),
        },
    )
    .unwrap();
    let mut unrelated = 0;
    s.run(c.execute(&mut p, &s, loc::Xtra, first, &mut |e| {
        if matches!(e, Event::Other(_)) {
            unrelated += 1;
        }
    }))
    .unwrap();
    assert_eq!(unrelated, 1);
    assert!(c.begin(&s, loc::Xtra, first).is_err());
    assert!(c.begin(&s, loc::Orbits, second).is_err());
    p.peer.service.failure = Some(10);
    let result = s.run(c.execute(&mut p, &s, loc::Xtra, second, &mut ignore));
    assert_eq!(result, Err(Error::Device(Fault::Completion(10))));
    assert_eq!(c.device().progress().unwrap().offset, 1024);
    s.run(c.upload(&mut p, &s, file, &mut ignore)).unwrap();
    assert_eq!(p.peer.service.parts, [1, 2]);
}
#[test]
fn empty_files_and_impossible_part_shapes() {
    let (s, mut c, p) = pair();
    let limits = p.peer.service.limits;
    assert!(Upload::new(Assistance::Xtra, &[], None, limits).is_err());
    assert!(
        Upload::new(
            Assistance::Xtra,
            &[1; 4],
            None,
            assist::Limits { file: 10, part: 0 }
        )
        .is_err()
    );
    assert!(
        Upload::new(
            Assistance::Xtra,
            &[1; 4],
            None,
            assist::Limits { file: 3, part: 1 }
        )
        .is_err()
    );
    let request = |size, parts, part| assist::Fragment {
        size,
        parts,
        part,
        bytes: Octets(&[1; 4]),
        format: None,
    };
    for fields in [
        request(4, 1, 0),
        request(4, 0, 1),
        request(3, 1, 1),
        request(4, 2, 1),
        request(2000, 2, 1),
    ] {
        assert_eq!(
            c.begin(&s, loc::Xtra, fields),
            Err(Error::Invalid(Invalid::Transfer))
        );
    }
    assert_eq!(p.peer.history, []);
}
#[test]
fn injected_reference_and_later_query() {
    let (s, mut c, mut p) = ready();
    let point = Coordinates::new(1_000_000_001, -3_000_000_000).unwrap();
    let fields = point.assistance(40_000, Some(700)).unwrap();
    s.run(c.execute(&mut p, &s, loc::InjectPosition, fields, &mut ignore))
        .unwrap();
    let bad = fix::Injected {
        longitude: Some(f64::INFINITY.to_bits()),
        ..fields
    };
    assert!(c.begin(&s, loc::InjectPosition, bad).is_err());
    s.run(c.execute(
        &mut p,
        &s,
        loc::InjectUtc,
        assist::Utc {
            millis: 700,
            error: 2,
            source: None,
        },
        &mut ignore,
    ))
    .unwrap();
    p.post(
        loc::Done(loc::Best),
        fix::Best {
            token: Some(54),
            ..Default::default()
        },
    )
    .unwrap();
    let best = s
        .run(c.execute(&mut p, &s, loc::Best, loc::Word { value: 42 }, &mut ignore))
        .unwrap();
    assert_eq!(best.token, Some(42));
    let output = Fix::from_best(&best).unwrap().unwrap();
    assert!(output.coordinates == point);
    assert_eq!(output.utc, Some(700));
}
#[test]
fn assistance_servers_and_link_decision() {
    let (s, mut c, mut p) = pair();
    let mask = loc::event::LINK | loc::event::ORBITS;
    s.run(c.execute(
        &mut p,
        &s,
        loc::Register,
        loc::Registration {
            mask,
            ..Default::default()
        },
        &mut ignore,
    ))
    .unwrap();
    let server = assist::Server {
        kind: 3,
        url: Some(b"test.invalid"),
        ..Default::default()
    };
    s.run(c.execute(&mut p, &s, loc::SetServer, server, &mut ignore))
        .unwrap();
    let query = assist::ServerQuery {
        kind: 3,
        mask: Some(4),
    };
    let reply = s
        .run(c.execute(&mut p, &s, loc::GetServer, query, &mut ignore))
        .unwrap();
    assert_eq!(reply.url, server.url);
    p.post(
        loc::NeedConnection,
        assist::LinkRequest {
            handle: 19,
            action: 1,
            network: 2,
        },
    )
    .unwrap();
    let mut requested = None;
    c.step(&mut p, &s, &mut |e| {
        if let Event::Connection(link) = e {
            requested = Some(link);
        }
    })
    .unwrap();
    let link = requested.unwrap();
    assert_eq!(p.peer.service.connection, None);
    let outcome = assist::LinkStatus {
        handle: link.handle,
        action: link.action,
        outcome: 2,
        profile: None,
    };
    s.run(c.execute(&mut p, &s, loc::Connection, outcome, &mut ignore))
        .unwrap();
    assert_eq!(p.peer.service.connection, Some((19, 1, 2)));
    p.post(
        loc::NeedOrbits,
        assist::OrbitRequest {
            limits: assist::Limits {
                file: 5000,
                part: 120,
            },
            ..Default::default()
        },
    )
    .unwrap();
    c.step(&mut p, &s, &mut ignore).unwrap();
    assert_eq!(c.device().limits().unwrap().part, 120);
}
#[test]
fn network_verification_requires_an_explicit_decision() {
    let (s, mut c, mut p) = ready();
    let opts = loc::Registration {
        mask: subscription().mask | loc::event::VERIFY,
        ..Default::default()
    };
    s.run(c.execute(&mut p, &s, loc::Register, opts, &mut ignore))
        .unwrap();
    p.post(
        loc::Verification,
        ni::Verify {
            kind: 4,
            vx: Some(ni::Vx {
                requester: Octets(b"synthetic"),
                ..Default::default()
            }),
            supl: None,
            umts: None,
            interaction: None,
            extension: None,
            emergency: None,
        },
    )
    .unwrap();
    let mut request = [0; 99];
    let mut len = 0;
    assert_eq!(
        c.step(&mut p, &s, &mut |event| {
            if let Event::Verify(fields) = event {
                len = loc::Verification.write(&mut request, 0, *fields).unwrap();
            }
        }),
        Ok(Step::Notice)
    );
    assert_eq!(p.peer.service.verification, None);
    let query = loc::Verification
        .read(Message::parse(&request[..len]).unwrap())
        .unwrap();
    assert_eq!(query.vx.unwrap().requester.0, b"synthetic");
    assert!(c.begin(&s, loc::Respond, query.answer(0)).is_err());
    s.run(c.execute(&mut p, &s, loc::Respond, query.answer(2), &mut ignore))
        .unwrap();
    assert_eq!(p.peer.service.verification, Some(2));
    assert_eq!(p.peer.history.last().unwrap().id, loc::Respond::ID);
}
proptest! {
#[test] fn parts_cover_input_once(size in 1usize..5200,chunk in 1u32..1800){
 let bytes=(0..size).map(|n|n as u8).collect::<Vec<_>>();
 let limits=assist::Limits{file:size as u32,part:chunk};
 let upload=Upload::new(Assistance::Orbits,&bytes,None,limits).unwrap();
 let mut offset=0;
 for i in 1..=upload.parts(){
   let part=upload.part(i).unwrap();
   prop_assert_eq!(part.part,i);
   prop_assert!(part.bytes.0.len()<=chunk.min(1024) as usize);
   let end=offset+part.bytes.0.len();
   prop_assert_eq!(part.bytes.0,&bytes[offset..end]);
   offset=end;
 }
 prop_assert!(upload.part(0).is_none());
 prop_assert_eq!(offset,bytes.len());
}
}
