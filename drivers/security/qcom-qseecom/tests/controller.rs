//! Application startup, lifetimes, protection, command layout and recovery.
mod common;
use common::{CONFIG, L, PROFILE, ready};
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma};
use qcom_qseecom::{
    Application, Config, Controller, Error, Event, Fault, Invalid, ListenerMode, Ownership,
    Profile, Server, SignedImage, State,
};
use qcom_qseecom_model::{Image, Model, Step};
use qtee::app::{Details, Width};
use scm::{Reply, memory::Region};
use sim::{DMA_BASE, FlatRegs, Sim};
const IMAGE: SignedImage = SignedImage {
    region: Region {
        base: 0x6000,
        size: 1024,
    },
    metadata: 128,
};
const AUTH: Profile<'static> = Profile {
    ownership: Ownership::Authenticate(IMAGE),
    ..PROFILE
};
const DENIED: Step = Step::Return(Reply([0xffff_ffff, 0, 0]));
fn descriptor() -> Image {
    Image {
        base: IMAGE.region.base,
        bytes: IMAGE.region.size as u32,
        metadata: IMAGE.metadata,
        name: AUTH.name.to_vec(),
        id: 73,
    }
}
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
#[test]
fn authenticated_start_rechecks_identity_before_issuing_a_handle() {
    let s = world();
    let mut apps = [Application::new(AUTH)];
    let mut c = Controller::new(s.alloc(512, 64), &mut apps, &mut [], CONFIG).unwrap();
    let mut f = Model::new(&s);
    f.firmware.images.push(descriptor());
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.config(), CONFIG);
    assert_eq!(c.features(), None);
    assert_eq!(c.capacity(), 384);
    assert!(s.run(c.open(&mut f, &s, AUTH.name)).is_err());
    assert_eq!(
        s.run(c.start(&mut f, &s)),
        Ok(Event::Ready(f.firmware.features))
    );
    assert_eq!(c.features(), Some(f.firmware.features));
    assert_eq!(c.listener_mode(), Some(ListenerMode::Application));
    let Event::Opened(app) = s.run(c.open(&mut f, &s, AUTH.name)).unwrap() else {
        panic!()
    };
    assert_eq!(f.firmware.lookups, [AUTH.name, AUTH.name]);
    assert_eq!(f.firmware.authenticated, [73]);
    assert_eq!(
        f.calls.iter().map(|r| r.command.id()).collect::<Vec<_>>(),
        [
            0x0200_0603,
            0x0200_0603,
            0x3200_0103,
            0x3200_0101,
            0x3200_0103
        ]
    );
    assert!(c.application(app).unwrap().managed());
    assert_eq!(c.application(app).unwrap().profile(), AUTH);
    assert_eq!(s.run(c.open(&mut f, &s, AUTH.name)), Ok(Event::Opened(app)));
    assert_eq!(c.application(app).unwrap().references(), 2);
    assert_eq!(f.calls.len(), 5);
    assert_eq!(s.run(c.close(&mut f, &s, app)), Ok(Event::Closed));
    assert_eq!(f.calls.len(), 5);
    assert_eq!(c.application(app).unwrap().references(), 1);
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Active)));
    assert_eq!(s.run(c.close(&mut f, &s, app)), Ok(Event::Closed));
    assert!(c.application(app).is_err());
    assert_eq!(f.firmware.shutdowns, [73]);
    assert_eq!(
        s.run(c.close(&mut f, &s, app)),
        Err(Error::Invalid(Invalid::Handle))
    );
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    let mem = c.into_buffers();
    s.with_bus(|bus| assert!(bus.region(mem.bus_addr()).iter().all(|b| *b == 0)));
}
#[test]
fn denied_image_never_grants_a_handle() {
    let s = world();
    let mut apps = [Application::new(AUTH)];
    let mut c = Controller::new(s.alloc(512, 64), &mut apps, &mut [], CONFIG).unwrap();
    let mut f = Model::new(&s);
    s.run(c.start(&mut f, &s)).unwrap();
    assert_eq!(
        s.run(c.open(&mut f, &s, AUTH.name)),
        Ok(Event::Rejected {
            code: -1,
            details: Details { kind: 0, data: 0 }
        })
    );
    assert_eq!(f.firmware.lookups, [AUTH.name]);
    assert_eq!(f.firmware.authenticated.len(), 0);
    c.stop(&s).unwrap();
}
#[test]
fn signed_package_must_match_the_requested_name() {
    let s = world();
    let mut apps = [Application::new(AUTH)];
    let mut c = Controller::new(s.alloc(512, 64), &mut apps, &mut [], CONFIG).unwrap();
    let mut f = Model::new(&s);
    f.firmware.images.push(Image {
        name: b"wrong".to_vec(),
        ..descriptor()
    });
    s.run(c.start(&mut f, &s)).unwrap();
    assert_eq!(
        s.run(c.open(&mut f, &s, AUTH.name)),
        Err(Error::Device(Fault::Identity))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(c.stop(&s).is_err());
    assert_eq!(f.firmware.commands.len(), 0);
    c.after_reset(&s);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn borrowed_apps_survive_final_close() {
    for ownership in [Ownership::Resident, Ownership::Authenticate(IMAGE)] {
        let s = world();
        let mut apps = [Application::new(Profile {
            ownership,
            ..PROFILE
        })];
        let (mut c, mut f, handle) = ready(&s, &mut apps, &mut []);
        assert!(!c.application(handle).unwrap().managed());
        assert_eq!(f.firmware.authenticated.len(), 0);
        let before = f.calls.len();
        assert_eq!(s.run(c.close(&mut f, &s, handle)), Ok(Event::Closed));
        assert_eq!(f.calls.len(), before);
        assert_eq!(f.firmware.apps.get(PROFILE.name), Some(&42));
        c.stop(&s).unwrap();
        let mem = c.into_buffers();
        let mut c = Controller::new(mem, &mut apps, &mut [], CONFIG).unwrap();
        s.run(c.start(&mut f, &s)).unwrap();
        let Event::Opened(replacement) = s.run(c.open(&mut f, &s, PROFILE.name)).unwrap() else {
            panic!()
        };
        assert_ne!(handle, replacement);
        assert!(c.application(handle).is_err());
    }
}
#[test]
fn lookup_rejection_and_sharing_are_explicit() {
    let s = world();
    let mut apps = [
        Application::new(PROFILE),
        Application::new(Profile {
            name: b"other",
            ..PROFILE
        }),
    ];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    assert_eq!(s.run(c.open(&mut f, &s, b"other")), Ok(Event::Absent));
    f.firmware.script.push_back(DENIED);
    assert!(matches!(
        s.run(c.close(&mut f, &s, h)),
        Ok(Event::Rejected { .. })
    ));
    assert_eq!(c.application(h).unwrap().references(), 1);
    assert_eq!(f.firmware.shutdowns.len(), 0);
    f.firmware.apps.insert(b"other".to_vec(), 42);
    assert_eq!(
        s.run(c.open(&mut f, &s, b"other")),
        Err(Error::Device(Fault::Identity))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn invalid_method_and_short_caller_output_do_not_consume_the_previous_result() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.firmware.script.push_back(Step::Output(b"reply".to_vec()));
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"ok")),
        Ok(Event::Response(5))
    );
    let cmd = &f.firmware.commands[0];
    assert_eq!(&cmd.request[..6], &[7, 0, 0, 0, b'o', b'k']);
    assert!(cmd.request[6..].iter().all(|&b| b == 0));
    assert_eq!(cmd.request.len(), 64);
    assert_eq!(cmd.capacity, 64);
    assert!(cmd.table.is_some());
    let before = f.calls.len();
    assert_eq!(
        s.run(c.open(&mut f, &s, b"unauthorized")),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 9, b"ok")),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, &[])),
        Err(Error::Invalid(Invalid::Length))
    );
    assert_eq!(f.calls.len(), before);
    assert!(c.response(&mut [0; 4]).is_err());
    let mut out = [0x7e; 6];
    assert_eq!(c.response(&mut out), Ok(5));
    assert_eq!(out, *b"reply~");
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 12, &[0x63; 64])),
        Ok(Event::Response(12))
    );
    let cmd = &f.firmware.commands[1];
    assert_eq!(cmd.request.len(), 68);
    assert_eq!(cmd.capacity, 12);
    assert_eq!(s.run(c.close(&mut f, &s, h)), Ok(Event::Closed));
    assert!(c.response(&mut [0; 16]).is_err());
}
#[test]
fn legacy_firmware_rejects_wide_regions_and_honors_required_tables() {
    for (base, policy, expected) in [
        (0x1_0000_0000, false, Some(Invalid::Region)),
        (0x1000, true, Some(Invalid::Policy)),
        (0x1000, false, None),
    ] {
        let s = Sim::new(FlatRegs::new(4), BusAddr(base));
        let mut apps = [Application::new(PROFILE)];
        let mut c = Controller::new(
            s.alloc(512, 64),
            &mut apps,
            &mut [],
            Config {
                require_tables: policy,
                ..CONFIG
            },
        )
        .unwrap();
        let mut f = Model::new(&s);
        f.firmware.features.os = 0x00ff_ffff;
        f.firmware.features.allowlist = 0;
        let result = s.run(c.start(&mut f, &s));
        if let Some(e) = expected {
            assert_eq!(result, Err(Error::Invalid(e)));
            assert_eq!(c.state(), State::Failed);
        } else {
            assert_eq!(result, Ok(Event::Ready(f.firmware.features)));
            f.firmware.apps.insert(PROFILE.name.to_vec(), 73);
            let Event::Opened(h) = s.run(c.open(&mut f, &s, PROFILE.name)).unwrap() else {
                panic!()
            };
            assert_eq!(
                s.run(c.send(&mut f, &s, h, 7, b"ok")),
                Ok(Event::Response(5))
            );
            assert_eq!(f.firmware.commands[0].table, None);
        }
    }
}
#[test]
fn no_alias_or_incomplete_policy_attaches() {
    fn fail(profile: Profile<'_>, addr: u64, size: usize, servers: &mut [Server]) -> bool {
        Controller::new(
            HostDma::new(vec![0; size], BusAddr(addr)),
            &mut [Application::new(profile)],
            servers,
            CONFIG,
        )
        .is_err()
    }
    for server in [
        Server::new(0, 64),
        Server::new(L.id, 0),
        Server::new(L.id, 65),
        Server::new(L.id, 512),
    ] {
        assert!(fail(PROFILE, 0x1000, 512, &mut [server]));
    }
    assert!(fail(PROFILE, 0x1000, 512, &mut [Server::new(L.id, 64); 2]));
    for (base, size) in [
        (0, 512),
        (1, 512),
        (0x1000, 64),
        (0x1000, 511),
        (IMAGE.region.base, 512),
        (u64::MAX - 63, 512),
    ] {
        assert!(fail(AUTH, base, size, &mut []));
    }
    for name in [&b""[..], &[1; 64], b"prefix\0more"] {
        assert!(fail(Profile { name, ..PROFILE }, 0x1000, 512, &mut []));
    }
    let duplicate = [PROFILE.methods[0]; 2];
    assert!(fail(
        Profile {
            methods: &duplicate,
            ..PROFILE
        },
        0x1000,
        512,
        &mut []
    ));
    assert!(fail(
        Profile {
            width: Width::Bits32,
            ..PROFILE
        },
        0x1_0000_0000,
        512,
        &mut []
    ));
    let mem = HostDma::new([0; 1024], BusAddr(0x1000));
    assert!(Controller::new(mem, &mut [Application::new(PROFILE); 2], &mut [], CONFIG).is_err());
}
#[test]
fn futures_are_send() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (_c, _f, h) = ready(&s, &mut apps, &mut []);
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(L.id, 64)];
    let mut c = Controller::new(
        HostDma::new([0; 512], BusAddr(0x1000)),
        &mut apps,
        &mut servers,
        CONFIG,
    )
    .unwrap();
    let mut f = scm_model::Model::default();
    {
        let f = c.start(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.open(&mut f, &NopHal, PROFILE.name);
        hw::testing::assert_send(&f);
        println!("open {}", size_of_val(&f));
    }
    {
        let f = c.send(&mut f, &NopHal, h, 7, b"ok");
        hw::testing::assert_send(&f);
        println!("send {}", size_of_val(&f));
    }
    {
        let f = c.answer(&mut f, &NopHal, Some(b"ok"));
        hw::testing::assert_send(&f);
        println!("answer {}", size_of_val(&f));
    }
    {
        let f = c.close(&mut f, &NopHal, h);
        hw::testing::assert_send(&f);
        println!("close {}", size_of_val(&f));
    }
    {
        let f = c.drive(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("drive {}", size_of_val(&f));
    }
}
proptest::proptest! {
    #[test]
    fn borrowed_output_obeys_exact_policy(bytes in proptest::array::uniform5(proptest::num::u8::ANY)){
        let s=world();
        let mut apps=[Application::new(PROFILE)];
        let (mut c,mut f,h)=ready(&s,&mut apps,&mut []);
        f.firmware.script.push_back(Step::Output(bytes.into()));
        let result=s.run(c.send(&mut f,&s,h,7,b"ok"));
        proptest::prop_assert_eq!(result,Ok(Event::Response(5)));
        let mut out=[0;5];
        proptest::prop_assert_eq!(c.response(&mut out),Ok(5));
        proptest::prop_assert_eq!(out,bytes);
    }
}

#[test]
fn listener_continued_authentication_still_requires_identity_check() {
    let s = world();
    let mut apps = [Application::new(AUTH)];
    let mut servers = [Server::new(L.id, 64)];
    let mut c = Controller::new(s.alloc(512, 64), &mut apps, &mut servers, CONFIG).unwrap();
    let mut f = Model::new(&s);
    f.firmware.images.push(descriptor());
    s.run(c.start(&mut f, &s)).unwrap();
    s.run(c.register(&mut f, &s, L.id)).unwrap();
    f.firmware
        .script
        .extend([Step::Automatic, Step::Listener(L, b"get".to_vec())]);
    assert_eq!(s.run(c.open(&mut f, &s, AUTH.name)), Ok(Event::Listener(L)));
    f.failures
        .push_back(qcom_qseecom_model::Failure::Lost(hw::Kind::Timeout));
    assert!(s.run(c.answer(&mut f, &s, Some(b"ok"))).is_err());
    assert_eq!(c.resolve(&s, f.last), Ok(None));
    assert_eq!(c.state(), State::Prepared);
    assert!(c.cancel(&s).is_err());
    assert_eq!(f.firmware.lookups, [AUTH.name]);
    let Event::Opened(h) = s.run(c.drive(&mut f, &s)).unwrap() else {
        panic!()
    };
    assert_eq!(f.firmware.lookups, [AUTH.name, AUTH.name]);
    assert_eq!(f.firmware.authenticated, [73]);
    assert!(c.application(h).unwrap().managed());
}
