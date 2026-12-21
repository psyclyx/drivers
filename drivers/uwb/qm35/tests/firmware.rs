//! Firmware structures, signed-loader transcripts and error paths.
//! Test fixtures contain only lengths and patterns. No real image is used.
mod common;
use common::*;
use hw::{Kind, time::ms};
use proptest::prelude::*;
use qm35::{
    Error, Fault, Invalid, State, Unsupported, Wait,
    image::{Format, Image, checksum},
    rom::{Options, Protocol, Revision},
};
use qm35_model::{
    Fault as Inject,
    boot::{Boot, Config, Fault as Event},
};

#[test]
fn components_and_transfer_boundaries() {
    for (raw, kind) in [
        (stitched(4096), Format::Stitched),
        (package(4096), Format::Package),
        (two_stage(4096, 7056), Format::Macro),
    ] {
        let image = Image::parse(&raw).unwrap();
        assert_eq!(image.format(), kind);
        assert_eq!(image.lengths(), [840, 840, 868, 4096]);
        for i in [
            0,
            1,
            2,
            3,
            4,
            7,
            8,
            11,
            12,
            15,
            16,
            19,
            20,
            22,
            26,
            27,
            28,
            59,
            60,
            64,
            140,
            144,
            220,
            224,
            225,
            2771,
            2772,
            raw.len() - 1,
        ] {
            assert!(Image::parse(&raw[..i]).is_err(), "{kind:?} prefix {i}");
        }
        if kind == Format::Macro {
            let n: Vec<_> = image.chunks().map(<[u8]>::len).collect();
            assert_eq!(n, [144, 80, 2548, 3072, 3072, 912]);
            assert_eq!(image.updater_len(), Some(n.iter().sum()));
        } else {
            assert!(image.updater_len().is_none());
            assert_eq!(image.chunks().count(), 0);
        }
    }
    assert_eq!(checksum(&[255, 255, 255, 255, 1, 0, 0, 0]), Ok(0));
    assert_eq!(checksum(&[0, 1, 2, 3]), Ok(0x0302_0100));
    assert_eq!(checksum(&[1, 2, 3]), Err(Invalid::Length.into()));
}
#[test]
fn reject_wrapped_descriptors_overlap_and_trailing_data() {
    let mut raw = stitched(256);
    raw.push(0);
    assert!(Image::parse(&raw).is_err());
    for i in [12, 16, 20, 24] {
        let mut raw = two_stage(256, 1024);
        word(&mut raw, i, u32::MAX as usize);
        assert!(Image::parse(&raw).is_err());
    }
    for (i, v) in [
        (8, 3),
        (12, 4),
        (20, 61),
        (60 + 124, 0),
        (60 + 144 + 8, 79),
        (60 + 144 + 16, 100),
        (60 + 144 + 20, 0),
    ] {
        let mut raw = two_stage(256, 1024);
        word(&mut raw, i, v);
        assert!(Image::parse(&raw).is_err());
    }
}

#[test]
fn read_only_probe_both_command_widths() {
    for revision in [Revision::B0, Revision::C0, Revision::C2] {
        let (s, mut l, mut c) = up();
        l.boot.config.revision = revision;
        let id = s.run(c.identify(&mut l, &s, &options())).unwrap();
        assert_eq!(id.revision, revision);
        assert_eq!(id.device, 0x3570);
        assert_eq!(id.lifecycle, 5);
        assert_eq!(id.soc[0], 31);
        assert_eq!(id.soc[31], 0);
        assert_eq!(id.uuid[0], 47);
        assert_eq!(id.uuid[15], 32);
        assert_eq!(l.boot.commands, [2, 3]);
        assert_eq!(l.boot.received, [0; 4]);
        assert_eq!(l.boot.errors, 0);
        assert_eq!(l.errors, 0);
        assert_eq!(c.state(), State::Running);
        assert!(!l.selected());
        let width = if revision == Revision::B0 { 1 } else { 4 };
        assert!(
            l.messages
                .iter()
                .any(|b| b.len() == 4 + width && b[..5] == [128, 1, width as u8, 0, 2])
        );
    }
}

#[test]
fn direct_program_exact_chunk_sizes() {
    for revision in [Revision::B0, Revision::C0, Revision::C2] {
        let (s, mut l, mut c) = up();
        l.boot.config.revision = revision;
        let raw = stitched(4096);
        let image = Image::parse(&raw).unwrap();
        let r = s.run(c.program(&mut l, &s, &options(), image)).unwrap();
        assert_eq!(r.identity.revision, revision);
        assert!(r.updater.is_none());
        assert_eq!(l.boot.received, image.lengths());
        assert_eq!(l.boot.commands.contains(&6), revision == Revision::C0);
        assert_eq!(l.boot.errors, 0);
        let mut sizes: Vec<_> = l
            .messages
            .iter()
            .filter(|b| b.len() > 8 && b[0] == 128)
            .map(Vec::len)
            .collect();
        sizes.drain(..3);
        if revision == Revision::B0 {
            assert_eq!(sizes, [1013, 1013, 1013, 1013, 69]);
        } else {
            assert_eq!(sizes, [2048, 2048, 24]);
        }
    }
}
#[test]
fn two_stage_and_status_fallback() {
    let (s, mut l, mut c) = up();
    let mut opts = options();
    opts.protocol = Protocol::C;
    let raw = two_stage(4096, 7056);
    let image = Image::parse(&raw).unwrap();
    l.boot.config.updater = true;
    l.boot.inject(Event::Magic(1));
    l.boot.inject(Event::Resend(1));
    l.boot.inject(Event::Chunk(2));
    let r = s.run(c.program(&mut l, &s, &opts, image)).unwrap();
    let status = r.updater.unwrap();
    assert_eq!((status.code, status.spi), (0, 1));
    assert_eq!(l.boot.chunks, [144, 80, 2548, 3072, 3072, 912]);
    assert_eq!(l.boot.received, image.lengths());
    assert_eq!(l.boot.errors, 0);
    assert!(l.rates.contains(&5_000_000));
    assert!(l.rates.contains(&20_000_000));
    assert!(l.rates.contains(&1_000_000));
    assert_eq!(
        l.messages
            .iter()
            .filter(|b| b.len() == 152 && b[0] == 128)
            .count(),
        3
    );
    assert_eq!(c.state(), State::Running);
}
#[test]
fn small_second_stage_sent_once() {
    let (s, mut l, mut c) = up();
    l.boot = Boot::new(Config {
        lengths: [840, 840, 868, 128],
        updater: true,
        ..Config::default()
    });
    let raw = two_stage(128, 64);
    let r = s
        .run(c.program(&mut l, &s, &options(), Image::parse(&raw).unwrap()))
        .unwrap();
    assert_eq!(r.updater.unwrap().code, 0);
    assert_eq!(l.boot.chunks, [144, 80, 2548, 64]);
}
#[test]
fn rejection_is_terminal_without_fallback() {
    for (state, expected) in [
        (0, Invalid::Image.into()),
        (17, Unsupported::Lifecycle(17).into()),
        (5, Fault::Rejected(0x15).into()),
    ] {
        let (s, mut l, mut c) = up();
        l.boot.config.lifecycle = state;
        l.boot.inject(Event::Reject(0x15));
        let raw = stitched(4096);
        let result = s
            .run(c.program(&mut l, &s, &options(), Image::parse(&raw).unwrap()))
            .err();
        assert_eq!(result, Some(expected));
        assert_eq!(c.state(), State::Failed);
        let commands: &[u8] = if state == 5 {
            &[2, 3, 1, 0x13]
        } else {
            &[2, 3]
        };
        assert_eq!(l.boot.commands, commands);
        assert_eq!(l.boot.received, [0; 4]);
        assert!(!l.selected());
        s.run(c.reset(&mut l, &s)).unwrap();
    }
}
#[test]
fn update_error_checksum_and_status_limits() {
    for fault in [Event::Status(14), Event::Chunk(4), Event::Magic(3)] {
        let (s, mut l, mut c) = up();
        l.boot.config.updater = true;
        l.boot.inject(fault);
        let raw = two_stage(4096, 8192);
        let failed = s.run(c.program(&mut l, &s, &options(), Image::parse(&raw).unwrap()));
        match fault {
            Event::Status(code) => assert!(
                matches!(failed, Err(Error::Device(Fault::Status(status))) if code==status.code)
            ),
            _ => assert!(
                matches!(failed, Err(Error::Device(Fault::Update(_)))),
                "{fault:?}"
            ),
        }
        assert_eq!(c.state(), State::Failed);
        assert_eq!(l.boot.errors, 0);
    }
}
#[test]
fn missing_response_no_startup_and_removal() {
    let (s, mut l, mut c) = up();
    l.boot.inject(Event::Silent(2));
    let r = s
        .run_within(ms(5), c.identify(&mut l, &s, &options()))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Rom,
            ..
        } | Error::Device(Fault::Rom(_)))
    ));
    s.run(c.reset(&mut l, &s)).unwrap();
    l.boot = Boot::default();
    l.boot.inject(Event::Startup);
    let raw = stitched(4096);
    let image = Image::parse(&raw).unwrap();
    let r = s
        .run_within(ms(10), c.program(&mut l, &s, &options(), image))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Output,
            ..
        })
    ));
    s.run(c.reset(&mut l, &s)).unwrap();
    l.inject(Inject::Fail(3, Kind::Gone));
    assert!(matches!(
        s.run(c.identify(&mut l, &s, &options())),
        Err(Error::Gone)
    ));
}
#[test]
fn cancelled_boot_strap_is_explicitly_released() {
    let (s, mut l, mut c) = up();
    assert!(
        s.run_within(ms(1), c.identify(&mut l, &s, &Options::LINUX))
            .is_none()
    );
    assert!(l.selected());
    assert_eq!(c.state(), State::Updating);
    assert_eq!(
        s.run(c.stop(&mut l, &s, &mut async |_, _| true)),
        Err(Invalid::Pending.into())
    );
    c.abort_rom(&mut l, &s).unwrap();
    assert!(!l.selected());
    s.run(c.stop(&mut l, &s, &mut async |_, _| true)).unwrap();
}
proptest! {
    #[test]
    fn descriptor_window(begin:u32,n:u32){
        let mut raw=two_stage(128,128);
        word(&mut raw,12,begin as usize);word(&mut raw,16,n as usize);
        if let Ok(image)=Image::parse(&raw){
            prop_assert!(begin>=60);
            prop_assert!(u64::from(begin)+u64::from(n)<=raw.len() as u64);
            prop_assert_eq!(image.lengths(),[840,840,868,128]);
        }
    }
}

#[test]
fn packaged_application_manifest() {
    let mut raw = two_stage(4096, 7056);
    let second = 60 + package(4096).len();
    raw[60 + 92..60 + 124].fill(1);
    raw[second + 92..second + 124].fill(2);
    let app = Image::parse(&raw).unwrap().manifest().unwrap();
    assert_eq!(app.version, [2; 32]);
    assert_eq!(app.package_type, 2);
    assert!(app.encrypted);
    assert_eq!(app.payload_len, 80 + 2548 + 7056);
    assert!(
        !Image::parse(&package(16))
            .unwrap()
            .manifest()
            .unwrap()
            .encrypted
    );
    assert!(Image::parse(&stitched(16)).unwrap().manifest().is_none());
}
#[test]
fn authorized_identity_precedes_writes() {
    let (h, mut radio, mut c) = up();
    let target = h.run(c.identify(&mut radio, &h, &options())).unwrap();
    let raw = stitched(4096);
    let image = Image::parse(&raw).unwrap();
    for i in 0..5 {
        let mut other = target;
        match i {
            0 => other.device ^= 1,
            1 => other.revision = Revision::C0,
            2 => other.uuid[15] ^= 1,
            3 => other.soc[0] ^= 1,
            _ => other.lifecycle = 1,
        }
        let failed = h.run(c.program_for(&mut radio, &h, &options(), image, &other));
        assert!(matches!(failed, Err(Error::Invalid(Invalid::Target))));
        assert_eq!(radio.boot.commands, [2, 3]);
        assert_eq!(radio.boot.received, [0; 4]);
        assert_eq!(c.state(), State::Failed);
        c.abort_rom(&mut radio, &h).unwrap();
        h.run(c.reset(&mut radio, &h)).unwrap();
    }
    let result = h
        .run(c.program_for(&mut radio, &h, &options(), image, &target))
        .unwrap();
    assert!(result.identity == target);
    assert_eq!(radio.boot.received, image.lengths());
}
