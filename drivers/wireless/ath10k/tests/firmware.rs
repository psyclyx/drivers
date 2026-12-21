//! Host service negotiation and retained ownership.
mod common;
use ath10k::{
    Error, Fault, Invalid, State, Unsupported, Wait, htt,
    wmi::{Advertisement, Feature, Message, Ready, Services, init},
};
use ath10k_model::Fault as Inject;
use common::*;
use hw::{BusAddr, DmaBuffer, time::us};
use qca_fw::wmi::Writer;

#[test]
fn service_ready_and_resources() {
    let (s, mut c, _, mut plane) = full_world();
    let mut arena = s.alloc(1024, 64);
    let base = arena.bus_addr();
    arena.write_bytes(0, &[255; 1024]);
    let mut fw = Fw::new(arena, htt::Format::Ethernet);
    let mut scratch = Scratch::new();
    let startup = s
        .run(c.start(
            &s,
            &mut fw,
            &mut plane,
            &mut scratch.workspace(),
            |_| Ok(()),
        ))
        .unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(fw.ready(), Some(startup.ready));
    assert_eq!(plane.version(), Some(startup.version));
    assert_eq!(startup.ready.mac.0, [2, 1, 2, 3, 4, 5]);
    let a = fw.advertisement().unwrap();
    assert!(a.services.has(Feature::WideAddress));
    assert!(a.services.has(Feature::AckRssi));
    assert!(a.services.has(Feature::Reorder));
    assert!(a.services.has(Feature::ConfirmAssociation));
    assert!(!a.services.has(Feature::Roam));
    assert_eq!(a.bytes(), 740);
    assert_eq!(a.chunks()[2].offset, 196);
    assert_eq!(a.power, [-3, 28]);
    assert_eq!(a.regulatory.high_band, [5180, 5825]);
    s.with_device(|model, _| {
        assert_eq!(model.radio().commands, [1]);
        assert_eq!(
            model.radio().chunks,
            [
                (7, base, 36),
                (2, base.offset(36), 160),
                (5, base.offset(196), 544)
            ]
        );
        assert_eq!(model.radio().resources[28], u32::from(SETTINGS.tx));
        assert_eq!(model.radio().resources[13], 2);
    });
    let mut bytes = [0; init::INIT_BYTES];
    assert_eq!(
        a.init(
            &mut bytes,
            BusAddr((1 << 35) - 740),
            SETTINGS,
            htt::Format::Native
        ),
        Ok(280)
    );
    assert_eq!(
        a.init(
            &mut bytes,
            BusAddr((1 << 35) - 736),
            SETTINGS,
            htt::Format::Native
        ),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert!(
        a.init(&mut bytes[..279], base, SETTINGS, htt::Format::Native)
            .is_err()
    );
    c.quiesce(&s).unwrap();
    s.with_device(|model, _| model.reset());
    c.after_reset(&s);
    plane.after_reset(|_| panic!());
    fw.after_reset();
    assert_eq!(fw.ready(), None);
    assert_eq!(fw.advertisement(), None);
    let arena = fw.into_buffer();
    arena.sync_for_cpu(0, 1024);
    assert_eq!(arena.read_u32_le(736), 0);
    assert_eq!(arena.read_u32_le(740), u32::MAX);
    assert_clean(&s);
}

#[test]
fn host_managed_reorder() {
    let (s, mut c, mut fw, _) = full_world();
    s.with_device(|model, _| model.inject(Inject::HostReorder));
    let mut cfg = SETTINGS;
    cfg.rx.reorder = htt::Reorder::Host;
    let mut plane = data(&s, cfg);
    s.run(c.start(
        &s,
        &mut fw,
        &mut plane,
        &mut Scratch::new().workspace(),
        |_| Ok(()),
    ))
    .unwrap();
    assert!(!fw.advertisement().unwrap().services.has(Feature::Reorder));
    s.with_device(|model, _| assert_eq!(model.radio().resources[2], 0));
    assert_clean(&s);
}

#[test]
fn rejection_or_missing_confirmation() {
    for fault in [
        Inject::Narrow,
        Inject::BadAbi,
        Inject::HostReorder,
        Inject::InitStatus(12),
        Inject::DropEvent(1),
        Inject::DropEvent(2),
    ] {
        let (s, mut c, mut fw, mut plane) = full_world();
        s.with_device(|model, _| model.inject(fault));
        let error = s
            .run_within(
                us(700),
                c.start(
                    &s,
                    &mut fw,
                    &mut plane,
                    &mut Scratch::new().workspace(),
                    |_| Ok(()),
                ),
            )
            .unwrap()
            .unwrap_err();
        match fault {
            Inject::Narrow => assert_eq!(error, Error::Unsupported(Unsupported::Service(179))),
            Inject::BadAbi => assert_eq!(error, Error::Unsupported(Unsupported::Version)),
            Inject::HostReorder => assert_eq!(error, Error::Unsupported(Unsupported::Service(65))),
            Inject::InitStatus(n) => assert_eq!(error, Error::Device(Fault::Rejected(2, n))),
            Inject::DropEvent(n) => {
                assert!(matches!(error,Error::Timeout{waiting_for:Wait::Wmi(i),..} if i==n));
            }
            _ => unreachable!(),
        }
        assert_eq!(c.state(), State::Failed);
        assert_eq!(fw.ready(), None);
        assert!(!plane.active());
        assert_clean(&s);
    }
}

#[test]
fn arena_must_cover_every_request() {
    let (s, mut c, _, mut plane) = full_world();
    let mut fw = Fw::new(s.alloc(739, 4), htt::Format::Native);
    let mut bytes = Scratch::new();
    assert_eq!(
        s.run(c.start(&s, &mut fw, &mut plane, &mut bytes.workspace(), |_| Ok(()))),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert_eq!(fw.advertisement().unwrap().bytes(), 740);
    s.with_device(|model, _| assert_eq!(model.radio().commands, [] as [u32; 0]));
    assert_clean(&s);
}

#[test]
fn cancellation_does_not_repeat_init() {
    let (s, mut c, mut fw, mut plane) = full_world();
    bring_up(&s, &mut c);
    s.with_device(|model, _| model.inject(Inject::DropEvent(2)));
    let mut scratch = Scratch::new();
    assert!(
        s.run_within(
            us(25),
            c.start(
                &s,
                &mut fw,
                &mut plane,
                &mut scratch.workspace(),
                |_| Ok(())
            )
        )
        .is_none()
    );
    assert_eq!(c.state(), State::Starting);
    s.with_device(|model, cx| {
        assert_eq!(model.radio().commands, [1]);
        model.inject(Inject::None);
        let mut bytes = [0; 44];
        let mut w = Writer::command(&mut bytes, 2).unwrap();
        let mut ready = [0; 9];
        ready[..6].copy_from_slice(&init::ABI);
        ready[6] = 2;
        w.words(35, &ready).unwrap();
        model.event(cx, &bytes);
    });
    s.run(c.start(
        &s,
        &mut fw,
        &mut plane,
        &mut scratch.workspace(),
        |_| Ok(()),
    ))
    .unwrap();
    s.with_device(|model, _| assert_eq!(model.radio().commands, [1]));
    assert_eq!(c.state(), State::Running);
    assert_clean(&s);
}

#[test]
fn malformed_service_memory_and_ready() {
    fn response(count: u32, second_tag: u16, second: [u32; 4]) -> ath10k::Result<Advertisement> {
        let mut bytes = [0; 300];
        let mut w = Writer::command(&mut bytes, 1).unwrap();
        let mut hdr = [0; 26];
        hdr[1..7].copy_from_slice(&init::ABI);
        hdr[9] = 2;
        hdr[18] = count;
        w.words(32, &hdr).unwrap();
        w.words(33, &[0; 9]).unwrap();
        w.words(16, &[0]).unwrap();
        let mut inner = Writer::array(w.reserve(18, 40).unwrap());
        inner.words(34, &[7, 4, 4, 0]).unwrap();
        inner.words(second_tag, &second).unwrap();
        let n = w.finish();
        Advertisement::parse(Message::parse(&bytes[..n])?, Services::default())
    }
    let normal = [6, 1, 0, 1];
    let a = response(2, 34, normal).unwrap();
    assert_eq!(a.bytes(), 140);
    for (flags, units, words) in [(8, 3, 3), (9, 0, 5), (10, 0, 34), (12, 0, 34)] {
        let advert = response(2, 34, [6, 5, flags, units]).unwrap();
        assert_eq!(advert.chunks().len(), 2);
        assert_eq!(advert.chunks()[1].id, 6);
        assert_eq!(advert.chunks()[1].offset, 136);
        assert_eq!(advert.chunks()[1].bytes, 8 * words);
        assert_eq!(advert.bytes(), 136 + 8 * words as usize);
    }
    for (count, tag, request) in [
        (17, 34, normal),
        (1, 34, normal),
        (2, 35, normal),
        (2, 34, [7, 1, 0, 1]),
        (2, 34, [4, 1, 7, 0]),
        (2, 34, [4, 1, 8, 0]),
        (2, 34, [4, 1, 11, 0]),
        (2, 34, [4, 1, 0x18, 1]),
        (2, 34, [4, u32::MAX, 8, 1]),
        (2, 34, [4, u32::MAX, 0, 1]),
        (2, 34, [4, 0x8000_0000, 2, 0]),
    ] {
        assert_eq!(
            response(count, tag, request),
            Err(Error::Device(Fault::Protocol))
        );
    }
    let mut bytes = [0; 44];
    let mut w = Writer::command(&mut bytes, 2).unwrap();
    let mut ready = [0; 9];
    ready[..6].copy_from_slice(&init::ABI);
    w.words(35, &ready).unwrap();
    assert_eq!(
        Ready::parse(Message::parse(&bytes).unwrap()),
        Err(Error::Device(Fault::Protocol))
    );
}
