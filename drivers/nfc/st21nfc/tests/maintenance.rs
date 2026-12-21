//! Hardware boot, update metadata, status checking and recovery.
mod firmware;
use firmware::*;
use hw::{Bound, time::ms};
use i2c_model::{SimI2c, TargetBus};
use nci::{Tag, op};
use nfc::{Domains, Endpoint, Package};
use sim::{DMA_BASE, FlatRegs, Sim};
use st21nfc::{
    ADDRESS, Config, Controller, Error, Fault, Invalid, Port, State, Wait,
    firmware::{
        APDU, Boot, Chip, Customer, Format, Image, Loader, PROPERTY, Parameters, Patch, Stage,
        Transitions, Uwb,
    },
};
use st21nfc_model::{ModelConfig, Script, St21, pins::Pads};

fn fixture() -> (Sim<FlatRegs>, SimI2c, Controller, Pads) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let bus = SimI2c::new(TargetBus::new().with(ADDRESS, St21::new(ModelConfig::default())));
    let mut cfg = Config::new(ADDRESS);
    cfg.timeouts.loader = Bound::new(ms(12), ms(2));
    (h, bus, Controller::new(cfg), Pads::default())
}
fn peer(bus: &mut SimI2c) -> &mut St21 {
    bus.bus.target_mut::<St21>(ADDRESS).unwrap()
}
fn package() -> Package {
    let mut p = Package::new(Domains::Shared);
    p.claim(Endpoint::Controller).unwrap();
    p
}
fn legacy(marker: u8) -> Vec<u8> {
    let mut bytes = vec![3, 2, 1, 0x11, 0x2f, 4, 21, 0, 0, 0, 0, 16];
    bytes.extend([0; 15]);
    bytes.push(marker);
    bytes.extend([0x2f, 4, 4, 0, 8, 0, 0]);
    bytes
}
#[test]
fn parse_profiles() {
    let mut r = router(Chip::ST54L, VERSION, 0x1234, 0x4567);
    for n in 0..r.len() {
        assert_eq!(Boot::parse(&r[..n]), None);
    }
    let Some(Boot::Router(active)) = Boot::parse(&r) else {
        panic!()
    };
    assert_eq!(active.chip, Chip::ST54L);
    assert_eq!(active.loader, 0x0001_0305);
    assert_eq!(active.uwb, 0x4567);
    assert_eq!(active.customer, 0x1234);
    assert!(Image::parse(Chip::ST54L, RAW).unwrap().current(active));
    r[4] = 24;
    assert_eq!(Boot::parse(&r), None);
    let mut bytes = [0; 57];
    bytes[0] = 0xa1;
    for (factory, chip) in [(1, Chip::ST54J), (2, Chip::NFCD_4), (3, Chip::NFCD_3)] {
        bytes[13] = factory;
        bytes[5..9].copy_from_slice(&[3, 1, 5, 0xa0]);
        assert_eq!(
            Boot::parse(&bytes),
            Some(Boot::Loader(Loader {
                chip,
                format: Format::Legacy,
                revision: Some(0x03_0105)
            }))
        );
    }
    bytes[12] = 0xa0;
    assert_eq!(Boot::parse(&bytes), None);
    assert_eq!(Boot::parse(&loader()[..64]), None);
}
#[test]
fn complete_image_preflight() {
    assert_eq!(Image::parse(Chip::ST54L, RAW).unwrap().count(), 2);
    for n in 0..RAW.len() {
        // A complete leading record is itself a structurally valid file.
        assert_eq!(Image::parse(Chip::ST54L, &RAW[..n]).is_ok(), n == 11);
    }
    let mut raw = RAW.to_vec();
    raw[11] = 0x3f;
    assert!(Image::parse(Chip::ST54L, &raw).is_err());
    assert!(Image::parse(Chip::ST54J, RAW).is_err());
    assert!(Image::parse(Chip::NFCD_4, &legacy(0x43)).is_ok());
    assert!(Image::parse(Chip::NFCD_3, &legacy(0xc7)).is_ok());
    assert!(Image::parse(Chip::ST54J, &legacy(0xc7)).is_err());
    assert!(Image::parse(Chip::ST54J, &legacy(0xe9)[..28]).is_err());
    let image = Image::parse(Chip::ST54L, RAW).unwrap();
    assert!(
        Patch::new(
            image,
            Transitions::Legacy {
                prepare: AUTH,
                activate: ACTIVATE
            }
        )
        .is_err()
    );
    assert!(
        Patch::new(
            image,
            Transitions::V3 {
                authorize: AUTH,
                prepare: PREPARE,
                configure: FINAL,
                activate: &[1, 2]
            }
        )
        .is_err()
    );
    for bad in [
        &[0, 1][..],
        &[0, 1, 0x2f, 2, 6, 4, 0, 2, 1, 0, 4],
        &[0, 1, 0x2f, 4, 4, 0, 0, 0, 0],
    ] {
        assert!(Customer::parse(bad).is_err());
    }
    assert!(Uwb::parse(&[1; 101]).is_err());
    assert!(Uwb::parse(&[0, 0]).is_err());
}
#[test]
fn verified_patch_and_return() {
    let (h, mut bus, mut ctrl, mut pins) = fixture();
    normal_install(peer(&mut bus));
    let mut package = package();
    h.run_within(ms(400), async {
        let mut scratch = [0; 258];
        let mut io = Port::new(&mut bus, &h, &mut scratch);
        let mut task = ctrl.maintenance(&mut pins, RESET).shared(&mut package);
        assert_eq!(
            task.install(&mut io, v3(), |_| {}).await,
            Err(Invalid::State.into())
        );
        assert!(matches!(
            task.inspect(&mut io, |_| {}).await.unwrap(),
            Boot::Router(_)
        ));
        let r = task.install(&mut io, v3(), |_| {}).await.unwrap();
        assert_eq!(r.firmware, VERSION);
        assert_eq!(task.progress().stage, Stage::Complete);
        assert_eq!(task.progress().confirmed, 2);
    })
    .unwrap();
    assert_eq!(package.resetting(), None);
    assert_eq!(ctrl.state(), State::Reset);
    assert!(!ctrl.must_reset());
    assert_eq!(peer(&mut bus).remaining(), 0);
    assert_eq!(peer(&mut bus).invalid, 0);
    h.run(ctrl.start(&mut bus, &h, &mut [0; 258], |_| {}))
        .unwrap();
}
#[test]
fn loader_handoff_legacy() {
    let (h, mut bus, mut ctrl, mut pins) = fixture();
    let mut package = package();
    let raw = legacy(0xe9);
    let image = Image::parse(Chip::ST54J, &raw).unwrap();
    let patch = Patch::new(
        image,
        Transitions::Legacy {
            prepare: PREPARE[0],
            activate: ACTIVATE,
        },
    )
    .unwrap();
    let mut loader = [0; 57];
    loader[0] = 0xa1;
    loader[13] = 1;
    loader[16] = 0xa0;
    let p = peer(&mut bus);
    boot(p, &loader);
    boot(p, &loader);
    p.script(Script::expect(APDU, &[0x80, 0x8a, 0, 0, 4]).reply(&[1, 2, 3, 4, 0x90, 0]));
    p.script(Script::expect(APDU, &raw[7..28]).reply(OK));
    p.script(Script::expect(APDU, PREPARE[0]).reply(OK));
    p.script(Script::expect(APDU, &[0, 8, 0, 0]).reply(OK));
    p.script(
        Script::expect(APDU, ACTIVATE)
            .reply(OK)
            .notify(op::RESET, &router(Chip::ST54J, VERSION, 0, 0)),
    );
    let mut buf = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut buf);
    {
        let mut task = ctrl.maintenance(&mut pins, RESET).shared(&mut package);
        assert!(matches!(
            h.run(task.inspect(&mut io, |_| {})).unwrap(),
            Boot::Loader(_)
        ));
        assert_eq!(
            h.run(task.install(&mut io, v3(), |_| {})),
            Err(Invalid::Target.into())
        );
    }
    assert_eq!(ctrl.state(), State::Loader);
    assert_eq!(
        h.run(ctrl.start_on(&mut io, |_| {})),
        Err(Invalid::State.into())
    );
    assert_eq!(package.resetting(), Some(Endpoint::Controller));
    assert!(package.claim(Endpoint::Element).is_err());
    let mut task = ctrl.maintenance(&mut pins, RESET).shared(&mut package);
    h.run(task.inspect(&mut io, |_| {})).unwrap();
    let r = h.run(task.install(&mut io, patch, |_| {})).unwrap();
    assert_eq!(r.chip, Chip::ST54J);
    assert_eq!(task.progress().confirmed, 1);
    assert_eq!(package.resetting(), None);
    assert_eq!(peer(&mut bus).invalid, 0);
}
#[test]
fn no_replay_and_failed_verification() {
    for fail in 0..3 {
        let (h, mut bus, mut ctrl, mut pins) = fixture();
        let mut package = package();
        let p = peer(&mut bus);
        boot(p, &loader());
        let (fault, stage, count) = match fail {
            0 => {
                p.script(Script::expect(APDU, AUTH).reply(&[0x69, 0x82]));
                (Fault::Loader(0x6982), Stage::Authorize, 0)
            }
            1 => {
                authorize(p);
                p.script(Script::expect(APDU, &[0, 0x35, 0, 1]).reply(OK));
                p.script(Script::expect(APDU, &[0, 0x35, 0, 2]).reply(&[0x69, 0x85]));
                (Fault::Loader(0x6985), Stage::Transfer, 1)
            }
            _ => {
                authorize(p);
                transfer(p, &router(Chip::ST54L, VERSION + 1, 0, 0));
                (Fault::Verify, Stage::Verify, 2)
            }
        };
        let mut buf = [0; 258];
        let mut io = Port::new(&mut bus, &h, &mut buf);
        let mut task = ctrl.maintenance(&mut pins, RESET).shared(&mut package);
        h.run(task.inspect(&mut io, |_| {})).unwrap();
        assert_eq!(
            h.run(task.install(&mut io, v3(), |_| {})),
            Err(fault.into())
        );
        assert_eq!(task.progress().stage, stage);
        assert_eq!(task.progress().confirmed, count);
        assert_eq!(
            h.run(task.install(&mut io, v3(), |_| {})),
            Err(Invalid::State.into())
        );
        assert_eq!(task.boot(), None);
        assert_eq!(ctrl.state(), State::Failed);
        assert!(ctrl.must_reset());
        assert_eq!(package.resetting(), Some(Endpoint::Controller));
        assert_eq!(peer(&mut bus).remaining(), 0);
        assert_eq!(peer(&mut bus).invalid, 0);
        assert_eq!(peer(&mut bus).commands.len(), [1, 6, 8][fail]);
    }
}
#[test]
fn timeout_and_cancel_require_physical_recovery() {
    for cancel in [true, false] {
        let (h, mut bus, mut ctrl, mut pins) = fixture();
        let mut package = package();
        let p = peer(&mut bus);
        boot(p, &loader());
        p.script(Script::expect(APDU, AUTH));
        let mut buf = [0; 258];
        let mut io = Port::new(&mut bus, &h, &mut buf);
        let mut task = ctrl.maintenance(&mut pins, RESET).shared(&mut package);
        h.run(task.inspect(&mut io, |_| {})).unwrap();
        let result = h.run_within(
            ms(if cancel { 3 } else { 20 }),
            task.install(&mut io, v3(), |_| {}),
        );
        if cancel {
            assert!(result.is_none());
        } else {
            assert!(matches!(
                result,
                Some(Err(Error::Timeout {
                    waiting_for: Wait::Loader,
                    ..
                }))
            ));
        }
        assert_eq!(task.progress().stage, Stage::Authorize);
        assert_eq!(task.boot(), None);
        assert!(ctrl.must_reset());
        assert_eq!(package.resetting(), Some(Endpoint::Controller));
        boot(peer(&mut bus), &router(Chip::ST54L, 1, 2, 3));
        let mut task = ctrl.maintenance(&mut pins, RESET).shared(&mut package);
        h.run(task.inspect(&mut Port::new(&mut bus, &h, &mut buf), |_| {}))
            .unwrap();
        assert_eq!(package.resetting(), None);
        assert!(!ctrl.must_reset());
    }
}
#[test]
fn preserve_customer_fields() {
    let (h, mut bus, mut ctrl, mut pins) = fixture();
    let chip = Chip::ST54L;
    let p = peer(&mut bus);
    boot(p, &router(chip, VERSION, 1, 2));
    let custom = [4, 0, 0x14, 1, 0, 2, 0xaa, 0xbb];
    let mut file = vec![0, 3, 0x2f, 2, 8];
    file.extend(custom);
    let image = Customer::parse(&file).unwrap();
    assert_eq!(image.count(), 1);
    awake(p);
    p.script(Script::expect(PROPERTY, &custom).reply(&[0]));
    p.script(
        Script::expect(PROPERTY, &[3, 0, 6, 1, 0]).reply(&[0, 0, 0, 8, 7, 6, 5, 4, 3, 2, 0, 3]),
    );
    p.script(
        Script::expect(PROPERTY, &[4, 0, 6, 1, 0, 8, 7, 6, 5, 4, 0, 2, 0, 3])
            .reply(&[0])
            .notify(op::RESET, &router(chip, VERSION, 3, 2)),
    );
    awake(p);
    p.script(Script::expect(PROPERTY, &[4, 0, 0x16, 1, 0, 3, 0, 5, 7]).reply(&[0]));
    p.script(
        Script::expect(PROPERTY, &[3, 0, 6, 1, 0]).reply(&[0, 0, 0, 8, 7, 6, 5, 4, 0, 2, 0, 3]),
    );
    p.script(
        Script::expect(PROPERTY, &[4, 0, 6, 1, 0, 8, 7, 6, 5, 4, 0, 5, 0, 3])
            .reply(&[0])
            .notify(op::RESET, &router(chip, VERSION, 3, 5)),
    );
    let mut buf = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut buf);
    let mut task = ctrl.maintenance(&mut pins, RESET);
    h.run(task.inspect(&mut io, |_| {})).unwrap();
    let c = h
        .run(task.configure(
            &mut io,
            Parameters::Customer {
                chip,
                image,
                preserve_uwb: true,
            },
            |_| {},
        ))
        .unwrap();
    assert_eq!((c.firmware, c.customer, c.uwb), (VERSION, 3, 2));
    let data = Uwb::parse(&[0, 5, 7]).unwrap();
    let r = h
        .run(task.configure(&mut io, Parameters::Uwb { chip, data }, |_| {}))
        .unwrap();
    assert_eq!((r.firmware, r.customer, r.uwb), (VERSION, 3, 5));
    assert_eq!(peer(&mut bus).remaining(), 0);
    assert_eq!(peer(&mut bus).invalid, 0);
}
#[test]
fn malformed_configuration_reply() {
    let (h, mut bus, mut ctrl, mut pins) = fixture();
    let p = peer(&mut bus);
    let chip = Chip::ST54L;
    boot(p, &router(chip, VERSION, 1, 2));
    awake(p);
    p.script(Script::expect(PROPERTY, &[4, 0, 0x16, 1, 0, 3, 0, 5, 7]).reply(&[0]));
    p.script(Script::expect(PROPERTY, &[3, 0, 6, 1, 0]).packet(
        Tag::Response(PROPERTY),
        false,
        &[0, 0, 0, 250, 0, 1],
    ));
    let mut scratch = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    let mut task = ctrl.maintenance(&mut pins, RESET);
    h.run(task.inspect(&mut io, |_| {})).unwrap();
    let data = Uwb::parse(&[0, 5, 7]).unwrap();
    assert_eq!(
        h.run(task.configure(&mut io, Parameters::Uwb { chip, data }, |_| {})),
        Err(Fault::Response.into())
    );
    assert_eq!(task.progress().stage, Stage::Customer);
    assert_eq!(peer(&mut bus).commands.len(), 6);
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut ctrl = Controller::new(Config::new(ADDRESS));
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut pins = Pads::default();
    let mut task = ctrl.maintenance(&mut pins, RESET);
    let mut scratch = [0; 258];
    let mut io = Port::new(&mut bus, &h, &mut scratch);
    {
        let f = task.inspect(&mut io, |_| {});
        hw::testing::assert_send(&f);
        println!("inspect {}", size_of_val(&f));
    }
    {
        let f = task.install(&mut io, v3(), |_| {});
        hw::testing::assert_send(&f);
        println!("install {}", size_of_val(&f));
    }
    {
        let data = Uwb::parse(&[0, 5, 7]).unwrap();
        let f = task.configure(
            &mut io,
            Parameters::Uwb {
                chip: Chip::ST54L,
                data,
            },
            |_| {},
        );
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
}

#[test]
fn unexpected_hibernate_reset() {
    let (h, mut bus, mut ctrl, _) = fixture();
    let mut buf = [0; 258];
    h.run(ctrl.start(&mut bus, &h, &mut buf, |_| panic!()))
        .unwrap();
    peer(&mut bus).script(
        Script::expect(PROPERTY, &[2, 1])
            .reply(&[0])
            .notify(op::RESET, &[1, 0, 0x20, 2, 0]),
    );
    let mut io = Port::new(&mut bus, &h, &mut buf);
    assert_eq!(
        h.run(ctrl.wake(&mut io, |_| panic!())),
        Err(Fault::Reset.into())
    );
    assert!(ctrl.must_reset());
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(
        h.run(ctrl.start_on(&mut io, |_| panic!())),
        Err(Invalid::Interrupted.into())
    );
}
