//! Requests, responses, lost ones and the measurement table.
mod common;
use common::world;
use hw::{Kind, Mmio, time::ms};
use proptest::prelude::*;
use qcom_spcom::{
    Buffer, Error, Fault, Image, Invalid, Measurements, Role, State, Wait, utils, wire,
};
use qcom_spcom_model::{self as model, Fault as Inject, Model, frame, measured};

const T: core::time::Duration = ms(1);
#[test]
fn request_and_response() {
    let (s, mut c) = world();
    let mut app = Model::default();
    let mut reply = [0; 16];
    let n = s
        .run(c.request(&mut app, &s, b"abc", &[], &mut reply, T))
        .unwrap();
    assert_eq!(&reply[..n], b"cba");
    assert_eq!(app.received[0], frame(0x1234_5679, b"abc"));
    s.run(c.request(&mut app, &s, b"d", &[], &mut reply, T))
        .unwrap();
    assert_eq!(app.received[1], frame(0x1234_567a, b"d"));
    assert_eq!((c.role(), c.late()), (Some(Role::Client), 0));
    // A client never gets requests.
    assert_eq!(
        c.next(&mut app, &s, &mut reply),
        Err(Error::Invalid(Invalid::Role))
    );
    assert_eq!(
        s.run(c.respond(&mut app, &s, b"x", &[])),
        Err(Error::Invalid(Invalid::Role))
    );
}
#[test]
fn addresses_of_buffers() {
    let (s, mut c) = world();
    let mut app = Model::default();
    let mut reply = [0; 32];
    let buffers = [
        Buffer {
            offset: 4,
            address: 0x1_8000_0000,
        },
        Buffer {
            offset: 16,
            address: 0xa000,
        },
    ];
    s.run(c.request(&mut app, &s, &[0xff; 24], &buffers, &mut reply, T))
        .unwrap();
    let sent = &app.received[0][wire::HEADER..];
    assert_eq!(sent[..4], [0xff; 4]);
    assert_eq!(sent[4..12], 0x1_8000_0000u64.to_le_bytes());
    assert_eq!(sent[12..16], [0xff; 4]);
    assert_eq!(sent[16..], 0xa000u64.to_le_bytes());
    let bad = [Buffer {
        offset: 17,
        address: 0,
    }];
    assert_eq!(
        s.run(c.request(&mut app, &s, &[0; 24], &bad, &mut reply, T)),
        Err(Error::Invalid(Invalid::Offset))
    );
    for body in [&[][..], &[0; 269]] {
        assert_eq!(
            s.run(c.request(&mut app, &s, body, &[], &mut reply, T)),
            Err(Error::Invalid(Invalid::Length))
        );
    }
    assert_eq!(app.received.len(), 1);
}
/// A response that comes after the timeout must not answer the next request.
#[test]
fn late_response() {
    let (s, mut c) = world();
    let mut app = Model::default();
    let mut reply = [0; 16];
    app.inject(Inject::Hold);
    assert!(matches!(
        s.run(c.request(&mut app, &s, b"one", &[], &mut reply, T)),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    app.release();
    let n = s
        .run(c.request(&mut app, &s, b"two", &[], &mut reply, T))
        .unwrap();
    assert_eq!(&reply[..n], b"owt");
    assert_eq!(c.late(), 1);
}
#[test]
fn cancelled_request() {
    let (s, mut c) = world();
    let mut app = Model::default();
    let mut reply = [0; 16];
    app.inject(Inject::Hold);
    assert!(
        s.run_within(
            ms(1),
            c.request(&mut app, &s, b"one", &[], &mut reply, ms(50))
        )
        .is_none()
    );
    app.release();
    let n = s
        .run(c.request(&mut app, &s, b"two", &[], &mut reply, T))
        .unwrap();
    assert_eq!((&reply[..n], c.late()), (&b"owt"[..], 1));
}
#[test]
fn full_link() {
    let (s, mut c) = world();
    let mut app = Model::default();
    app.busy = 3;
    let mut reply = [0; 16];
    s.run(c.request(&mut app, &s, b"a", &[], &mut reply, T))
        .unwrap();
    app.busy = usize::MAX;
    assert!(matches!(
        s.run(c.request(&mut app, &s, b"b", &[], &mut reply, T)),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    app.busy = 0;
    s.run(c.request(&mut app, &s, b"c", &[], &mut reply, T))
        .unwrap();
}
#[test]
fn server() {
    let (s, mut c) = world();
    let mut app = Model::default();
    let mut request = [0; 16];
    assert_eq!(c.next(&mut app, &s, &mut request), Ok(None));
    app.post(frame(42, b"get"));
    app.post(frame(43, b"put"));
    assert_eq!(c.next(&mut app, &s, &mut request), Ok(Some(3)));
    assert_eq!((&request[..3], c.role()), (&b"get"[..], Some(Role::Server)));
    // One at a time, and never a request from this side.
    assert_eq!(
        c.next(&mut app, &s, &mut request),
        Err(Error::Invalid(Invalid::State))
    );
    let mut reply = [0; 16];
    assert_eq!(
        s.run(c.request(&mut app, &s, b"x", &[], &mut reply, T)),
        Err(Error::Invalid(Invalid::Role))
    );
    s.run(c.respond(&mut app, &s, b"yes", &[])).unwrap();
    assert_eq!(app.received, [frame(42, b"yes")]);
    assert!(!c.owed());
    assert_eq!(c.next(&mut app, &s, &mut request), Ok(Some(3)));
    s.run(c.respond(&mut app, &s, b"no", &[])).unwrap();
    assert_eq!(app.received[1], frame(43, b"no"));
}
#[test]
fn bad_frames_and_link_errors() {
    let (s, mut c) = world();
    let mut app = Model::default();
    let mut reply = [0; 2];
    app.inject(Inject::Empty);
    assert_eq!(
        s.run(c.request(&mut app, &s, b"a", &[], &mut reply, T)),
        Err(Error::Device(Fault::Wire))
    );
    // Too long for the caller, but the channel goes on.
    assert_eq!(
        s.run(c.request(&mut app, &s, b"abc", &[], &mut reply, T)),
        Err(Error::Invalid(Invalid::Space))
    );
    s.run(c.request(&mut app, &s, b"ab", &[], &mut reply, T))
        .unwrap();
    app.inject(Inject::Link(Kind::Device));
    assert_eq!(
        s.run(c.request(&mut app, &s, b"ab", &[], &mut reply, T)),
        Err(Error::Device(Fault::Transport(Kind::Device)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.open(&s), Err(Error::Invalid(Invalid::State)));
}
/// The processor restarted. The channel starts over, with a free role.
#[test]
fn restart() {
    let (s, mut c) = world();
    let mut app = Model::default();
    app.generation = Some(1);
    let mut reply = [0; 8];
    s.run(c.request(&mut app, &s, b"a", &[], &mut reply, T))
        .unwrap();
    app.generation = Some(2);
    assert_eq!(
        s.run(c.request(&mut app, &s, b"a", &[], &mut reply, T)),
        Err(Error::Gone)
    );
    c.close(&s);
    assert_eq!(
        c.next(&mut app, &s, &mut reply),
        Err(Error::Invalid(Invalid::State))
    );
    c.open(&s).unwrap();
    assert_eq!(c.role(), None);
    s.run(c.request(&mut app, &s, b"a", &[], &mut reply, T))
        .unwrap();
    assert_eq!(app.received[1], frame(wire::FIRST + 1, b"a"));
}
#[test]
fn image_choice() {
    use Image::{None, Production, Test};
    for (fuses, emulation, image) in [
        ([false, false], 0, Production),
        ([true, true], 0, Production),
        ([true, false], 0, Test),
        ([false, true], 0, Test),
        ([true, true], 1, Test),
        ([true, true], 2, None),
        ([false, false], 0x10, Production),
    ] {
        assert_eq!(Image::choose(fuses, emulation), image);
    }
}
#[test]
fn measurements() {
    let (s, _) = world();
    let m = s.mmio();
    let t = Measurements::new(&m);
    assert_eq!(t.firmware(), None);
    let fw = [1, 2, 3, 4];
    let apps = [[5, 6, 7, 8], [9, 10, 11, 12]];
    t.save(fw, &apps).unwrap();
    assert_eq!(t.save(fw, &[fw; 8]), Err(Invalid::Applications.into()));
    assert_eq!(m.read32(0), 1);
    assert_eq!([m.read32(0x20), m.read32(0x2c), m.read32(0x40)], [5, 8, 9]);
    assert_eq!(t.applications(), [None; 7]);
    for (at, v) in measured(0, fw).into_iter().chain(measured(2, apps[1])) {
        m.write32(at, v);
    }
    assert_eq!(t.firmware(), Some(fw));
    // The first application was not measured, so the list ends there.
    assert_eq!(t.applications(), [None; 7]);
    for (at, v) in measured(1, apps[0]) {
        m.write32(at, v);
    }
    assert_eq!(t.applications()[..3], [Some(apps[0]), Some(apps[1]), None]);
    assert_eq!(utils::debug(&m), [1, 2]);
    let _ = t.into_inner();
}
#[test]
fn futures_are_send() {
    fn send<T: Send>(t: T) -> T {
        t
    }
    let (s, mut c) = (hw::NopHal::new(), world().1);
    let mut app = Model::default();
    let mut reply = [0; 8];
    let f = send(c.request(&mut app, &s, b"a", &[], &mut reply, T));
    println!("request {}", size_of_val(&f));
    drop(f);
    let f = send(c.respond(&mut app, &s, b"a", &[]));
    println!("respond {}", size_of_val(&f));
    drop(f);
}
proptest! {
    #[test]
    fn frames(number: u32, body in prop::collection::vec(any::<u8>(), 1..=wire::BODY)) {
        let mut dst = [0xff; wire::TX];
        let n = wire::frame(&mut dst, number, &body, &[]).unwrap();
        prop_assert_eq!(&dst[..n], &frame(number, &body)[..]);
        prop_assert_eq!(wire::parse(&dst[..n]), Some((number, &body[..])));
        prop_assert!(model::answer(&dst[..n]).is_some());
    }
}
