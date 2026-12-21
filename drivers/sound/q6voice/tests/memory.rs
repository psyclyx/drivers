//! DMA extent, registration, map lifetime and source tracking.
mod common;
use common::{ACTIVITY, APP, GRAPH, PAGES, PCM, Pool, TABLES, VOIP, cfg, host, sink};
use hw::{BusAddr, DmaBuffer, dma::HostDma};
use q6::{
    Id, Layout, Parameter,
    memory::Region,
    voice::{
        Access, Area, Calibration, Command, Property, Registration, Service, Target, opcode as op,
    },
};
use q6voice::{Controller, Error, Fault, Invalid, Options, Role, State, Window};
use q6voice_model::{Fault as Inject, Port};
fn bytes(addr: u64, size: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; size], BusAddr(addr))
}
#[test]
fn invalid_ranges_rejected_before_traffic() {
    for (address, len) in [
        (0x4001, 4096),
        (0x1000, 24),
        (0, 0),
        (u64::MAX - 4095, 4096),
    ] {
        assert!(Window::new(bytes(address, len), Role::Pcm).is_err());
    }
    assert!(Window::new(bytes(0x3000, 4096), Role::Exchange).is_err());
    let mut scratch = [0; 128];
    let mut windows = [
        Window::new(bytes(0x2000, 8192), Role::Pcm).unwrap(),
        Window::new(bytes(0x3000, 4096), Role::Tables).unwrap(),
    ];
    let mut table = bytes(0x80, 128);
    assert!(
        Controller::new(
            APP,
            VOIP,
            cfg(),
            &mut scratch,
            Some(&mut table),
            &mut windows
        )
        .is_err()
    );
    for (address, len) in [(0x2000, 128), (0x80, 8), (0x41, 128)] {
        let mut bad = bytes(address, len);
        assert!(
            Controller::new(
                APP,
                VOIP,
                cfg(),
                &mut scratch,
                Some(&mut bad),
                &mut windows[..1]
            )
            .is_err()
        );
    }
    assert!(Controller::new(APP, VOIP, cfg(), &mut scratch, None, &mut windows[..1]).is_err());
    let mut c = Controller::new(
        APP,
        VOIP,
        cfg(),
        &mut scratch,
        Some(&mut table),
        &mut windows[..1],
    )
    .unwrap();
    assert!(c.descriptor(0).is_ok());
    assert!(c.descriptor(1).is_err());
    assert_eq!(c.local(0).unwrap().bus_addr(), BusAddr(0x2000));
    let [one, _] = windows;
    assert_eq!(one.into_buffer().ok().unwrap().len(), 8192);
}
#[test]
fn calibration_aliases_and_mapping_ownership() {
    let s = host();
    let mut pool = Pool::new(&s);
    pool.windows[TABLES] =
        Window::with_access(s.alloc(8192, 4096), Role::Tables, Access::Read).unwrap();
    let mut c = pool.setup(&s);
    let w = c.window(TABLES).unwrap();
    let area = w.area(0, 1024).unwrap();
    let tables = [
        Calibration::StreamStatic,
        Calibration::Device,
        Calibration::Static,
        Calibration::Dynamic,
    ]
    .map(|kind| Registration {
        kind,
        area,
        columns: if kind == Calibration::Device {
            &[]
        } else {
            &[1, 2, 3, 4]
        },
    });
    assert_eq!(w.area(8192, 1), Err(Error::Invalid(Invalid::Memory)));
    assert_eq!(w.area(4096, 0), Err(Error::Invalid(Invalid::Memory)));
    assert_eq!(c.local(TABLES).err(), Some(Error::Invalid(Invalid::Owned)));
    let x = c.session().exchange.unwrap();
    let mut port = Port(&s);
    s.run(async {
        let mut client = c.bind(&mut port, sink);
        client.calibrate(&s, &tables).await.unwrap();
        assert_eq!(client.controller().registrations().count(), 4);
        assert_eq!(
            client.execute(&s, Command::Unmap(x.handle)).await,
            Err(Error::Invalid(Invalid::Owned))
        );
        assert_eq!(
            client.execute(&s, Command::Unmap(area.handle)).await,
            Err(Error::Invalid(Invalid::Owned))
        );
        let alias = Registration {
            kind: Calibration::Volume,
            ..tables[3]
        };
        assert_eq!(
            client.execute(&s, Command::Register(alias)).await,
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(
            client
                .execute(&s, Command::Unregister(Calibration::Volume))
                .await,
            Err(Error::Invalid(Invalid::Mapping))
        );
        client.run(&s, Options::LINUX).await.unwrap();
        client.pause_device(&s).await.unwrap();
        assert_eq!(client.controller().registrations().count(), 1);
        s.with_device(|m, _| assert_eq!(m.session(APP).registrations(), 1));
        client.graph(&s, GRAPH).await.unwrap();
        client.calibrate(&s, &tables[1..]).await.unwrap();
        client
            .execute(&s, Command::State(q6::voice::State::Running))
            .await
            .unwrap();
        client.stop(&s).await.unwrap();
    });
    s.with_device(|m, _| assert!(m.session(APP).clean()));
    assert!(pool.windows.iter().all(|w| !w.assigned()));
}
#[test]
fn external_parameter_uses_checked_window_subset() {
    let s = host();
    let mut pool = Pool::new(&s);
    pool.windows[TABLES] =
        Window::with_access(s.alloc(8192, 4096), Role::Tables, Access::Read).unwrap();
    let p = Parameter {
        id: Id::new(71, 41),
        data: &[5, 7, 9, 1],
    };
    let mut encoded = [0; 20];
    p.encode(Layout::Instances, &mut encoded).unwrap();
    pool.windows[TABLES]
        .local()
        .unwrap()
        .write_bytes(128, &encoded);
    let mut c = pool.setup(&s);
    let valid = c.window(TABLES).unwrap().area(128, 20).unwrap();
    let invalid = c.window(PAGES).unwrap().area(128, 20).unwrap();
    let escaped = Area {
        data: Region {
            address: u64::MAX,
            bytes: 20,
        },
        ..valid
    };
    let command = |a| Command::Set(Target::Processor, Layout::Instances, Property::External(a));
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    assert_eq!(
        client.try_submit(&s, command(invalid)),
        Err(Error::Invalid(Invalid::Mapping))
    );
    assert!(client.try_submit(&s, command(escaped)).is_err());
    s.run(client.execute(&s, command(valid))).unwrap();
    s.with_device(|m, _| {
        assert_eq!(
            m.session(APP).parameter(Service::Processor, p.id).unwrap(),
            p.data
        );
    });
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn explicit_map_failure_is_retryable() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.attach();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(async {
        client.start(&s).await.unwrap();
        client.open(&s).await.unwrap();
        s.with_device(|m, _| m.link.inject(op::MAP, Inject::Reject(7)));
        assert_eq!(
            client.map(&s, 0).await,
            Err(Error::Device(Fault::Status(7)))
        );
        assert!(!client.controller().window(0).unwrap().assigned());
        let h = client.map(&s, 0).await.unwrap();
        assert_eq!(client.map(&s, 0).await, Err(Error::Invalid(Invalid::Owned)));
        s.with_device(|m, _| m.link.inject(op::UNMAP, Inject::Reject(9)));
        assert_eq!(client.stop(&s).await, Err(Error::Device(Fault::Status(9))));
        assert_eq!(client.controller().window(0).unwrap().handle(), Some(h));
        assert_eq!(client.controller().next_stop(), Some(Command::Unmap(h)));
        client.stop(&s).await.unwrap();
    });
    assert!(c.local(0).is_ok());
}
#[test]
fn invalid_map_response_quarantines_window_until_reset() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.attach();
    let mut port = Port(&s);
    s.run(async {
        let mut client = c.bind(&mut port, sink);
        client.start(&s).await.unwrap();
        client.open(&s).await.unwrap();
        s.with_device(|m, _| m.link.inject(op::MAP, Inject::Zero));
        assert_eq!(
            client.map(&s, PAGES).await,
            Err(Error::Device(Fault::Identity))
        );
    });
    assert_eq!(c.state(), State::Failed);
    assert!(c.window(PAGES).unwrap().assigned());
    assert!(c.local(PAGES).is_err());
    s.with_device(|m, _| *m = q6voice_model::Model::default());
    c.after_reset(&s);
    assert_eq!(c.state(), State::Attached);
    assert!(c.local(PAGES).is_ok());
}
#[test]
fn source_tracking_has_own_window_and_acquire() {
    let s = host();
    let mut pool = Pool::new(&s);
    pool.windows[ACTIVITY] =
        Window::with_access(s.alloc(8192, 4096), Role::Activity, Access::Write).unwrap();
    let mut c = pool.setup(&s);
    let bad = c.window(PCM).unwrap().area(0, 376).unwrap();
    let good = c.window(ACTIVITY).unwrap().area(128, 376).unwrap();
    let mut out = [0; 376];
    assert!(c.source(&s, &mut out).is_err());
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client.run(&s, Options::LINUX).await.unwrap();
        assert_eq!(
            client.try_submit(&s, Command::Source(bad)),
            Err(Error::Invalid(Invalid::Mapping))
        );
        client.execute(&s, Command::Source(good)).await.unwrap();
        let report = client.controller().source(&s, &mut out).unwrap();
        assert_eq!(report.talker, 90);
        assert_eq!(report.strength[90], 200);
        client
            .execute(&s, Command::Unmap(good.handle))
            .await
            .unwrap();
        assert!(client.controller().source(&s, &mut out).is_err());
        client.stop(&s).await.unwrap();
    });
}
#[test]
fn cancellation_can_resume_the_published_map() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.attach();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.start(&s)).unwrap();
    s.run(client.open(&s)).unwrap();
    s.with_device(|m, _| m.link.delay = 20);
    assert!(matches!(
        s.run(client.map(&s, 0)),
        Err(Error::Timeout { .. })
    ));
    assert!(client.controller().window(0).unwrap().assigned());
    assert!(client.controller().pending().is_some());
    assert_eq!(s.run(client.stop(&s)), Err(Error::Invalid(Invalid::Busy)));
    assert!(matches!(
        s.run(client.finish(&s)),
        Ok(q6voice::Completion::Mapped(_))
    ));
    s.with_device(|m, _| m.link.delay = 0);
    s.run(client.stop(&s)).unwrap();
}

#[test]
fn orphaned_windows_remain_pinned_until_remote_reset() {
    let s = host();
    let mut pool = Pool::new(&s);
    {
        let mut c = pool.attach();
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        s.run(client.start(&s)).unwrap();
        s.run(client.open(&s)).unwrap();
        s.with_device(|m, _| m.link.inject(op::MAP, Inject::Missing));
        let desc = client.controller().descriptor(TABLES).unwrap();
        assert!(client.try_submit(&s, Command::Map(desc)).unwrap());
    }
    assert!(pool.windows[TABLES].local().is_err());
    s.with_device(|m, _| *m = q6voice_model::Model::default());
    Controller::reset_storage(&s, Some(&pool.descriptor), &mut pool.windows);
    assert!(pool.windows[TABLES].local().is_ok());
}
#[test]
fn grants_are_per_allocation_and_survive_processor_restart() {
    for (role, access) in [
        (Role::Exchange, Access::Read),
        (Role::Exchange, Access::Write),
        (Role::Activity, Access::Read),
        (Role::Tables, Access::Write),
    ] {
        assert!(matches!(
            Window::with_access(bytes(0x2000, 8192), role, access),
            Err(Error::Invalid(Invalid::Mapping))
        ));
    }
    let s = host();
    let mut pool = Pool::new(&s);
    pool.windows[TABLES] =
        Window::with_access(s.alloc(8192, 4096), Role::Tables, Access::Read).unwrap();
    pool.windows[ACTIVITY] =
        Window::with_access(s.alloc(8192, 4096), Role::Activity, Access::Write).unwrap();
    let mut c = pool.attach();
    for restart in [true, false] {
        s.run(async {
            let mut p = Port(&s);
            let mut client = c.bind(&mut p, sink);
            client.start(&s).await.unwrap();
            client.open(&s).await.unwrap();
            for (index, allowed) in [
                (TABLES, Access::Read),
                (PAGES, Access::ReadWrite),
                (ACTIVITY, Access::Write),
            ] {
                let desc = client.controller().descriptor(index).unwrap();
                for map in [
                    Command::Map(desc),
                    Command::MapWithAccess(desc, Access::Read),
                    Command::MapWithAccess(desc, Access::Write),
                    Command::MapWithAccess(desc, Access::ReadWrite),
                ] {
                    if matches!(map,Command::MapWithAccess(_,a) if a==allowed)
                        || (matches!(map, Command::Map(_)) && allowed == Access::ReadWrite)
                    {
                        continue;
                    }
                    assert_eq!(
                        client.try_submit(&s, map),
                        Err(Error::Invalid(Invalid::Mapping))
                    );
                    assert!(client.controller().pending().is_none());
                    assert!(!client.controller().window(index).unwrap().assigned());
                }
                let handle = client.map(&s, index).await.unwrap();
                s.with_device(|m, _| {
                    assert_eq!(m.session(APP).access(handle), Some(allowed as u32));
                });
            }
            if !restart {
                client.stop(&s).await.unwrap();
            }
        });
        if restart {
            s.with_device(|m, _| *m = q6voice_model::Model::default());
            c.after_reset(&s);
        }
    }
    assert!(pool.windows.iter().all(|w| !w.assigned()));
}
