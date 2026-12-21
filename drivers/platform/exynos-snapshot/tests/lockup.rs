//! Monitor registration and independent watchdog FIQ status.
use exynos_snapshot::{
    Config, Controller, Error, Exit, Fault, Item, Mode, Region, Unsupported,
    lockup::{self as l, Registration, Report, Source},
    wire,
};
use exynos_snapshot_model::lockup::{CONDUIT, Conduit, Injection, Model, ModelConfig};
use hw::{BusAddr, NopHal, dma::HostDma, time::ms};
use probe::{Faulty, Removal, audit};
use sim::{Sim, SimDma};
const ROUTE: l::Config = l::Config {
    handler: 0xffff_0000_1234_4000,
    hwirq: 333,
    cluster_stride: l::Config::LINUX_STRIDE,
};
const BOOT: Config = Config {
    cpus: 8,
    mode: Mode::Full,
    events: None,
};
const FW: ModelConfig = ModelConfig {
    header: BusAddr(0x1_1234_0000),
    parameters: BusAddr(0x1_1235_0000),
    handler: ROUTE.handler,
    irq: ROUTE.hwirq,
};
fn world() -> (Sim<Model>, [Region<SimDma<Model>>; 2]) {
    let s = Sim::new(Model::new(FW), FW.header);
    let header = s.alloc(wire::HEADER, 4096);
    let param = s.alloc(4096, 4096);
    s.with_device(|_, cx| cx.write(FW.parameters.offset(l::RESUME as u64), &[0xab; 20]));
    (
        s,
        [
            Region {
                item: Item::Header,
                memory: header,
                virt: 0xf000_0000,
            },
            Region {
                item: Item::Lockup,
                memory: param,
                virt: 0xf200_0000,
            },
        ],
    )
}
fn run(plan: &Removal) -> Result<(), Error> {
    let (s, mut regions) = world();
    let mut m = Conduit::new(&s, Faulty::new(s.mmio(), plan));
    let mut c = Controller::new(&mut regions, BOOT)?;
    c.start(&s)?;
    let result = s
        .run_within(ms(1), async {
            if let Err(e) = c.register_lockup(&s, &mut m, ROUTE) {
                assert_eq!(c.registration(), Registration::Pending);
                assert!(c.stop(&s).is_err());
                return Err(e);
            }
            assert_eq!(c.registration(), Registration::Active);
            assert_eq!(c.notify_panic(&s, &mut m, 1, 0)?, 0);
            if let Err(e) = c.notify_panic(&s, &mut m, 0x89, 0) {
                assert_eq!(c.registration(), Registration::Notified);
                assert!(c.notify_panic(&s, &mut m, 0x89, 0).is_err());
                return Err(e);
            }
            s.with_device(|d, cx| {
                assert_eq!(d.peers, Some(0x88));
                assert_eq!(d.frames.len(), 2);
                let mut data = [0; 20];
                cx.read(FW.parameters.offset(l::RESUME as u64), &mut data);
                assert_eq!(data, [0xab; 20]);
                d.inject(cx, Injection::Report(3, 0x1234, 0xdead_bef0));
                d.inject(cx, Injection::Report(7, 0x4567, 0xdead_beec));
                d.inject(cx, Injection::Pending(0xffff_0101));
            });
            assert_eq!(c.locked_cpus(&s, 0xff)?, 0x88);
            assert_eq!(
                c.lockup_status(&s, 3)?,
                Some(Report {
                    source: Source::El1Sgi,
                    pc: Some(0x1234)
                })
            );
            assert_eq!(
                c.lockup_status(&s, 7)?,
                Some(Report {
                    source: Source::El2Sgi,
                    pc: None
                })
            );
            assert!(c.context(&s, 7, &[], &[2])?);
            assert!(!c.complete_lockup(&s, 0xff)?);
            assert!(c.context(&s, 3, &[3], &[])?);
            assert!(c.complete_lockup(&s, 0xff)?);
            s.with_device(|_, cx| {
                assert_eq!(cx.read_u32_le(FW.header.offset(wire::FLUSH as u64)), 1);
            });
            c.finish(
                &s,
                Exit::Panic {
                    online: 0x89,
                    message: "watchdog",
                },
            )?;
            Ok(())
        })
        .unwrap();
    assert!(c.stop(&s).is_err());
    let mut c = c.into_buffers().err().unwrap();
    s.with_device(|m, _| m.reset());
    c.after_monitor_reset(&s);
    assert_eq!(c.registration(), Registration::Retired);
    c.stop(&s).unwrap();
    assert!(c.into_buffers().is_ok());
    assert_eq!(audit::sync(&s.records(), CONDUIT).collect::<Vec<_>>(), []);
    assert_eq!(audit::fences(&s.records(), CONDUIT).count(), 0);
    result
}
#[test]
fn notification_and_removal() {
    let count = Removal::after(u64::MAX);
    run(&count).unwrap();
    assert_eq!(count.accesses(), 4);
    for at in 0..count.accesses() {
        let p = Removal::after(at);
        assert_eq!(run(&p), Err(Error::Gone), "at {at}");
    }
}
#[test]
fn hardware_fiq_precedes_notice() {
    let (s, mut regions) = world();
    let mut m = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(&mut regions, BOOT).unwrap();
    c.start(&s).unwrap();
    for route in [
        l::Config {
            handler: 0,
            ..ROUTE
        },
        l::Config {
            hwirq: 1024,
            ..ROUTE
        },
        l::Config {
            cluster_stride: 0,
            ..ROUTE
        },
    ] {
        assert!(c.register_lockup(&s, &mut m, route).is_err());
    }
    c.register_lockup(&s, &mut m, ROUTE).unwrap();
    assert!(c.register_lockup(&s, &mut m, ROUTE).is_err());
    s.with_device(|d, cx| {
        d.inject(cx, Injection::Report(0, 99, 0xdead_beef));
        d.inject(cx, Injection::Report(1, 101, 0xdead_beeb));
        d.inject(cx, Injection::Report(2, 15, u32::MAX));
    });
    assert_eq!(c.locked_cpus(&s, 7).unwrap(), 3);
    assert_eq!(
        c.lockup_status(&s, 0).unwrap().unwrap().source,
        Source::El1Fiq
    );
    assert_eq!(
        c.lockup_status(&s, 1).unwrap().unwrap().source,
        Source::El2Fiq
    );
    assert_eq!(c.lockup_status(&s, 2).unwrap(), None);
    assert!(c.lockup_status(&s, 8).is_err());
    assert!(c.notify_panic(&s, &mut m, 3, 0).is_err());
    assert!(c.notify_panic(&s, &mut m, 1 << 8, 0).is_err());
    assert_eq!(s.with_device(|d, _| d.frames.len()), 1);
}
#[test]
fn refused_registration_is_not_reissued() {
    let (s, mut regions) = world();
    let mut m = Conduit::new(&s, s.mmio());
    let mut c = Controller::new(&mut regions, BOOT).unwrap();
    c.start(&s).unwrap();
    s.with_device(|d, cx| d.inject(cx, Injection::Refuse(9)));
    assert_eq!(
        c.register_lockup(&s, &mut m, ROUTE),
        Err(Error::Device(Fault::Status(9)))
    );
    assert_eq!(c.registration(), Registration::Pending);
    assert!(c.register_lockup(&s, &mut m, ROUTE).is_err());
    assert!(c.stop(&s).is_err());
    c.after_monitor_reset(&s);
    c.stop(&s).unwrap();
}
#[test]
fn marker_three_overlaps_quick_directory() {
    assert_eq!(wire::QD_ENTRY, l::MARKERS + 8 * 3);
    let mut regions = [
        (Item::Header, 0x1000, wire::HEADER),
        (Item::Quick, 0x20000, 4096),
        (Item::Lockup, 0x40000, 4096),
    ]
    .map(|(item, addr, n)| Region {
        item,
        virt: addr + 0x0010_0000,
        memory: HostDma::new(vec![0x56; n], BusAddr(addr)),
    });
    let conflict = Controller::new(
        &mut regions,
        Config {
            mode: Mode::Quick,
            ..BOOT
        },
    );
    assert!(matches!(
        conflict,
        Err(Error::Unsupported(Unsupported::Conflict))
    ));
    assert_eq!(regions[0].memory.bytes()[wire::QD_ENTRY], 0x56);
    let mut controller = Controller::new(&mut regions[..1], BOOT).unwrap();
    controller.start(&NopHal).unwrap();
    assert!(
        controller
            .register_lockup(&NopHal, &mut smccc_model::Model::default(), ROUTE)
            .is_err()
    );
}

#[test]
fn debug_flag_is_independent_of_lockup_registration() {
    use exynos_snapshot::sjtag_enabled;
    let count = Removal::after(u64::MAX);
    let read = |plan: &Removal| {
        let (s, _regions) = world();
        let mut m = Conduit::new(&s, Faulty::new(s.mmio(), plan));
        assert!(!sjtag_enabled(&s, &mut m)?);
        s.with_device(|d, _| d.sjtag = true);
        assert!(sjtag_enabled(&s, &mut m)?);
        s.with_device(|d, cx| d.inject(cx, Injection::Refuse(u64::MAX)));
        match sjtag_enabled(&s, &mut m) {
            Err(Error::Device(Fault::Status(u64::MAX))) => Ok(()),
            other => other.map(|_| panic!("unexpected monitor reply")),
        }
    };
    read(&count).unwrap();
    assert_eq!(count.accesses(), 6);
    for at in 0..count.accesses() {
        assert_eq!(read(&Removal::after(at)), Err(Error::Gone));
    }
}

#[test]
fn dbgc_publishes_only_the_timer_in_the_snapshot_header() {
    use exynos_dbgc::Controller as Service;
    use exynos_dbgc_model::{CONFIG, Firmware, Sjtag};
    use hw::DmaBuffer;
    let s = Sim::new(Firmware::default(), FW.header);
    let mut regions = [Region {
        item: Item::Header,
        memory: s.alloc(wire::HEADER, 4096),
        virt: 0xf000_0000,
    }];
    let mut dss = Controller::new(&mut regions, BOOT).unwrap();
    let mut c = Service::new(s.mmio(), CONFIG).unwrap();
    assert!(dss.sjtag_timer().is_err());
    dss.start(&s).unwrap();
    s.run(c.start(&s)).unwrap();
    let address = FW.header.offset(0x6f00);
    s.with_device(|d, cx| {
        d.sjtag = Some(Sjtag {
            status: 0x10,
            ticks: 0x8765_4321,
            timer: address,
        });
        cx.write(address, &[0xaa; 256]);
    });
    {
        let timer = dss.sjtag_timer().unwrap();
        assert_eq!(timer.bus_addr(), address);
        assert_eq!(timer.len(), 4);
        let r = s.run(c.sjtag_time(&s, &timer)).unwrap();
        assert_eq!(r.ticks, 0x8765_4321);
        assert_eq!(r.status.raw(), 0x10);
    }
    s.with_device(|_, cx| {
        let mut rest = [0; 252];
        cx.read(address.offset(4), &mut rest);
        assert_eq!(rest, [0xaa; 252]);
    });
    s.run(c.stop(&s)).unwrap();
}
