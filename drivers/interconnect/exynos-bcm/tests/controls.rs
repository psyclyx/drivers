//! Exercising the BCM client through DBGC, the mailbox and real DMA traffic.
use exynos_bcm::{
    Config, Controller, Error, Event, Events, Fault, Field, Filter, Group, Invalid, Mode, Other,
    Others, Profile, State, Target, Value, ctrl::Version,
};
use exynos_bcm_model::{BCM, Injection, Model, ModelConfig, firmware};
use exynos_dbgc::{Channel, Controller as Dbgc};
use exynos_dbgc_model::{CONFIG, Firmware, Injection as Delay};
use hw::{
    BusAddr, NopHal,
    dma::HostDma,
    time::{ms, us},
};
use sim::{DMA_BASE, Sim, SimMmio};
type World = Sim<Firmware<Model>>;
type Host = Dbgc<SimMmio<Firmware<Model>>>;
fn world(monitors: u8) -> (World, Host, Channel) {
    let s = Sim::new(
        firmware(ModelConfig {
            monitors,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut fw = Dbgc::new(s.mmio(), CONFIG).unwrap();
    s.run(fw.start(&s)).unwrap();
    let ch = s.run(fw.open(&s, BCM)).unwrap();
    (s, fw, ch)
}
#[test]
fn program() {
    let (s, mut fw, ch) = world(102);
    let mut port = fw.port(&s, ch).unwrap();
    let filter = Filter {
        mask: 0xffff_00ff,
        value: 0x0001_0012,
        active: 0xb1,
    };
    let others = Others {
        filters: [
            Other {
                kind: 3,
                mask: 31,
                value: 9,
            },
            Other {
                kind: 31,
                mask: 16,
                value: 2,
            },
        ],
        active: 0xbf,
    };
    let events = Events {
        index: 3,
        codes: [4, 2, 0x26, 0x24, 5, 3, 0x27, 0x25],
    };
    let profile = Profile {
        events,
        ids: filter,
        others,
        peaks: Filter {
            active: 0x44,
            ..Filter::NONE
        },
    };
    let cfg = Config {
        profile,
        mode: Mode::Interval,
        enabled: 1u128 << 101,
        period: 400,
        ..Config::perf(102)
    };
    let mut c = Controller::new(s.alloc(cfg.required(), 8), cfg).unwrap();
    assert_eq!(
        s.run(c.version(&s, &mut port, 101)),
        Ok(Some(Version {
            major: 3,
            minor: 1,
            patch: 2,
            rtl: 0
        }))
    );
    s.run(c.configure(&s, &mut port)).unwrap();
    assert_eq!(c.enabled(), 1u128 << 101);
    let actual = s.run(c.status(&s, &mut port)).unwrap();
    assert_eq!((actual.mode, actual.period), (Mode::Interval, 400));
    for v in [
        Value::Ids(filter),
        Value::Others(others),
        Value::Peaks(profile.peaks),
        Value::Preset(events),
        Value::Enabled(true),
    ] {
        assert_eq!(s.run(c.get(&s, &mut port, 101, v.field())), Ok(v));
    }
    s.run(c.start(&s, &mut port)).unwrap();
    let target = Target::Ip(101);
    assert_eq!(
        s.run(c.set(&s, &mut port, target, Value::Others(others))),
        Err(Error::Invalid(Invalid::State))
    );
    let user = Value::User(u32::MAX, 0xab12_0145);
    s.run(c.set(&s, &mut port, target, user)).unwrap();
    assert_eq!(s.run(c.get(&s, &mut port, 101, Field::User)), Ok(user));
    s.run(c.power(&s, &mut port, 31, true)).unwrap();
    s.run(c.suspend(&s, &mut port)).unwrap();
    s.with_device(|d, cx| {
        assert_eq!(d.service.domains, 1 << 31);
        d.service.add(101, 100, 10, [21; 8]);
        d.service.sample(cx);
    });
    s.run(c.resume(&s, &mut port)).unwrap();
    s.with_device(|d, cx| {
        d.service.add(101, 20, 30, [50; 8]);
        d.service.sample(cx);
    });
    s.advance(ms(5000));
    assert!(c.trace().is_err());
    s.run(c.stop(&s, &mut port)).unwrap();
    let view = c.trace().unwrap();
    assert_eq!(view.timestamp(), s.now().as_nanos());
    let sample = view.row(0).unwrap().unwrap();
    assert_eq!(
        (sample.ip, sample.preset, sample.cycles, sample.time),
        (101, 3, 30, 20)
    );
    assert_eq!(view.row(1), Ok(None));
    assert_eq!(view.row(102), Err(Error::Invalid(Invalid::Sample)));
}
#[test]
fn totals() {
    let (s, mut fw, ch) = world(2);
    let mut port = fw.port(&s, ch).unwrap();
    let mut c = Controller::new(s.alloc(184, 8), Config::perf(2)).unwrap();
    let mut group = Group::EMPTY;
    let [cycles, rd, peak] = group
        .extend([Event::CYCLES, Event::RD_REQ, Event::MAX_RD_LAT])
        .unwrap();
    s.run(c.configure(&s, &mut port)).unwrap();
    s.run(c.start(&s, &mut port)).unwrap();
    s.run(c.group(&s, &mut port, 1, &group)).unwrap();
    s.with_device(|d, _| d.service.add(1, 10, u64::MAX, [20, 0, 98, 0, 0, 0, 0, 0]));
    let view = s.run(c.snapshot(&s, &mut port)).unwrap();
    assert_eq!(view.row(0), Ok(None));
    let first = view.row(1).unwrap().unwrap();
    s.with_device(|d, _| d.service.add(1, 11, 42, [7, 0, 24, 0, 0, 0, 0, 0]));
    let second = s
        .run(c.snapshot(&s, &mut port))
        .unwrap()
        .row(1)
        .unwrap()
        .unwrap();
    assert_eq!(cycles.delta(&first, &second), 42);
    assert_eq!(rd.delta(&first, &second), 7);
    assert_eq!(peak.read(&second), 98);
    assert_eq!(second.time, 21);
    s.with_device(|d, _| d.service.inject(Injection::Row(1)));
    assert_eq!(
        s.run(c.snapshot(&s, &mut port)).unwrap().row(1),
        Err(Error::Device(Fault::Row))
    );
    s.run(c.group(&s, &mut port, 1, &Group::EMPTY)).unwrap();
    assert_eq!(c.enabled(), 0);
}
#[test]
fn ring_and_once() {
    let (s, mut fw, ch) = world(1);
    let mut port = fw.port(&s, ch).unwrap();
    let mut cfg = Config {
        mode: Mode::Once,
        enabled: 1,
        ..Config::perf(1)
    };
    let mut c = Controller::new(s.alloc(105, 8), cfg).unwrap();
    for mode in [Mode::Once, Mode::Manual, Mode::Interval] {
        cfg.mode = mode;
        c.replace(&s, cfg).unwrap();
        s.run(c.configure(&s, &mut port)).unwrap();
        s.run(c.start(&s, &mut port)).unwrap();
        for n in 1..=3 {
            s.with_device(|d, cx| {
                d.service.add(0, n, 100 + n, [0; 8]);
                d.service.sample(cx);
            });
        }
        assert_eq!(
            s.run(c.status(&s, &mut port)).unwrap().running,
            mode != Mode::Once
        );
        s.run(c.stop(&s, &mut port)).unwrap();
        let v = c.trace().unwrap();
        assert_eq!(v.capacity(), 2);
        let first = v.row(0).unwrap().unwrap().cycles;
        let next = v.row(1).unwrap().map(|r| r.cycles);
        assert_eq!(
            (first, next),
            if mode == Mode::Once {
                (101, None)
            } else {
                (103, Some(102))
            }
        );
    }
}
#[test]
fn cancellation() {
    let (s, mut fw, ch) = world(4);
    let mut c = Controller::new(s.alloc(512, 64), Config::perf(4)).unwrap();
    s.run(c.configure(&s, &mut fw.port(&s, ch).unwrap()))
        .unwrap();
    s.with_device(|d, _| d.inject(Delay::Delay(us(60))));
    assert_eq!(
        s.run_within(us(10), c.start(&s, &mut fw.port(&s, ch).unwrap())),
        None
    );
    assert!(c.pending().is_some());
    assert_eq!(
        s.run(c.start(&s, &mut fw.port(&s, ch).unwrap())),
        Err(Error::Invalid(Invalid::State))
    );
    let ticket = fw.pending(ch).unwrap().unwrap();
    s.run(fw.finish(&s, ticket)).unwrap();
    s.with_device(|d, _| assert!(d.service.running));
    s.run(c.recover(&s, &mut fw.port(&s, ch).unwrap())).unwrap();
    assert_eq!(c.state(), State::Attached);
    s.with_device(|d, _| assert!(!d.service.running));
}
#[test]
fn faults() {
    let (s, mut fw, ch) = world(4);
    let mut c = Controller::new(s.alloc(512, 64), Config::perf(4)).unwrap();
    let mut port = fw.port(&s, ch).unwrap();
    s.with_device(|d, _| d.service.inject(Injection::Control(6)));
    assert_eq!(
        s.run(c.configure(&s, &mut port)),
        Err(Error::Device(Fault::Service(2)))
    );
    assert_eq!(c.state(), State::Failed);
    s.run(c.recover(&s, &mut port)).unwrap();
    s.run(c.configure(&s, &mut port)).unwrap();
    s.with_device(|d, _| d.service.inject(Injection::Status(4)));
    assert_eq!(
        s.run(c.start(&s, &mut port)),
        Err(Error::Device(Fault::Service(4)))
    );
    assert_eq!(c.state(), State::Ready);
    s.run(c.start(&s, &mut port)).unwrap();
    let mut group = Group::EMPTY;
    group.add(Event::WR_DATA).unwrap();
    s.run(c.group(&s, &mut port, 2, &group)).unwrap();
    s.with_device(|d, _| d.service.inject(Injection::Control(1)));
    assert_eq!(
        s.run(c.group(&s, &mut port, 2, &group)),
        Err(Error::Device(Fault::Service(2)))
    );
    assert_eq!(c.enabled(), 0);
    s.with_device(|d, _| d.service.inject(Injection::Selector));
    assert_eq!(
        s.run(c.get(&s, &mut port, 2, Field::Enabled)),
        Err(Error::Device(Fault::Reply))
    );
    s.with_device(|d, _| d.vanish());
    assert_eq!(s.run(c.stop(&s, &mut port)), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn validate() {
    for (addr, len) in [
        (0, 96),
        (1, 96),
        (8, 95),
        (0xffff_ffa8, 96),
        (1u64 << 32, 96),
    ] {
        assert!(
            Controller::new(HostDma::new(vec![0; len], BusAddr(addr)), Config::perf(1)).is_err()
        );
    }
    assert!(Controller::new(HostDma::new([0; 96], BusAddr(0xffff_ffa0)), Config::perf(1)).is_ok());
    let mut cfg = Config::perf(1);
    for n in [0, 129, u8::MAX] {
        cfg.monitors = n;
        assert!(Controller::new(HostDma::new([0; 96], DMA_BASE), cfg).is_err());
    }
    cfg.monitors = 1;
    cfg.enabled = 2;
    assert!(Controller::new(HostDma::new([0; 96], DMA_BASE), cfg).is_err());
    assert_eq!(Config::perf(128).mask(), Some(u128::MAX));
}
#[test]
fn futures() {
    let h = NopHal;
    let mut c = Controller::new(HostDma::new([0; 512], DMA_BASE), Config::perf(4)).unwrap();
    let g = Group::EMPTY;

    // Type-check the whole stack with Sync registers. The channel token
    // can only be obtained by awaiting firmware, so include that exchange.
    hw::testing::assert_send(&async {
        let mut fw = Dbgc::new(hw::testing::ZeroMmio, CONFIG).unwrap();
        fw.start(&h).await.unwrap();
        let ch = fw.open(&h, BCM).await.unwrap();
        let mut port = fw.port(&h, ch).unwrap();
        c.configure(&h, &mut port).await.unwrap();
        c.group(&h, &mut port, 1, &g).await.unwrap();
        c.start(&h, &mut port).await.unwrap();
        c.snapshot(&h, &mut port).await.unwrap();
        c.stop(&h, &mut port).await.unwrap();
        c.recover(&h, &mut port).await.unwrap();
    });

    // Measure the same individual futures with an open DBGC channel.
    let (_s, mut fw, ch) = world(4);
    let mut port = fw.port(&h, ch).unwrap();
    macro_rules! measure {
        ($method:ident $(, $arg:expr)*) => {{
            let f = c.$method(&h, &mut port $(, $arg)*);
            println!("{} {}", stringify!($method), size_of_val(&f));
        }};
    }
    measure!(configure);
    measure!(start);
    measure!(group, 1, &g);
    measure!(snapshot);
    measure!(stop);
    measure!(recover);
}
