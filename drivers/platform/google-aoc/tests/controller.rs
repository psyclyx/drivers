//! Boot phases, ABI validation, recovery and transport failure.
mod common;
use common::{IPC, fast, layout, update, world};
use google_aoc::{
    Controller, Error, Fault, Image, Invalid, Parameter, State, Unsupported, Wait,
    manager::{self, Command},
};
use google_aoc_model::{Fault as Injection, Manager, image};
use ipc_model::Queue;
use sim::{DMA_BASE, Sim};

#[test]
fn staged_gsa_load_and_boot() {
    let (s, mut c) = world();
    let raw = image(IPC as u32);
    let img = Image::parse(&raw).unwrap();
    assert_eq!(img.interfaces(), b"model identifier");
    assert_eq!(img.version(), b"model");
    assert!(img.release() && img.generation() == 2);
    s.run(c.stage(&s, &img)).unwrap();
    assert_eq!(c.state(), State::Staged);
    assert!(s.with_device(|m, _| m.requested));
    s.with_bus(|b| assert_eq!(&b.region(DMA_BASE)[..img.body().len()], img.body()));
    let g = Sim::new(google_gsa_model::Gsa::default(), hw::BusAddr(0x3000_0000));
    let mut loader =
        google_gsa::Controller::new(g.mmio(), g.alloc(4096, 4096), google_gsa::Config::LINUX)
            .unwrap();
    loader.start(&g).unwrap();
    g.run(loader.acquire(&g)).unwrap();
    g.run(loader.load(&g, google_gsa::Image::Aoc, img.header(), DMA_BASE.0))
        .unwrap();
    g.run(loader.release(&g)).unwrap();
    loader.stop(&g).unwrap();
    g.with_device(|m, _| {
        assert_eq!(m.header.as_slice(), img.header());
        assert_eq!(m.body, DMA_BASE.0);
    });
    let endpoints = layout();
    let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &endpoints);
    let params = [
        Parameter { key: 22, value: 4 },
        Parameter { key: 1, value: 5 },
    ];
    let info = s.run(c.start(&s, &mut manager, &params)).unwrap();
    assert_eq!(manager.params, params);
    assert_eq!(info.features, (7 << 32) | 6);
    assert_eq!(info.clock_offset, (1 << 32) | 0x58);
    assert_eq!(info.count, 3);
    assert_eq!(c.state(), State::Online);
    assert!(!s.with_device(|m, _| m.requested));
    assert_eq!(c.find(b"control").unwrap().irq, 28);
    assert_eq!(c.service(3), Err(Error::Invalid(Invalid::Index)));
    assert_eq!(c.find(b"none"), Err(Error::Invalid(Invalid::Index)));
    c.watchdog(&s);
    assert_eq!(c.state(), State::Failed);
    assert!(c.info().is_none());
    assert_eq!(c.service(0), Err(Error::Invalid(Invalid::State)));
    s.run(c.stop(&s, &mut manager)).unwrap();
    s.run(c.stop(&s, &mut manager)).unwrap();
    assert_eq!(manager.commands, [0, 1, 0, 4, u32::MAX]);
    assert_eq!(manager.state, 0);
    assert_eq!(c.state(), State::Stopped);
    s.run(c.stage(&s, &img)).unwrap();
    manager.state = 1;
    s.run(c.start(&s, &mut manager, &[])).unwrap();
    s.run(c.stop(&s, &mut manager)).unwrap();
    drop(c.into_buffer());
}
#[test]
fn invalid_image_regions_are_rejected_before_mmio() {
    let (s, mut c) = world();
    let mut b = image(4096);
    let i = Image::parse(&b).unwrap();
    assert_eq!(s.run(c.stage(&s, &i)), Err(Error::Invalid(Invalid::Memory)));
    assert_eq!(s.trace(), []);
    for len in [0, 1024, 4095, 4096, 4097, b.len() - 1] {
        assert_eq!(Image::parse(&b[..len]), Err(Error::Invalid(Invalid::Image)));
    }
    b[4128..4132].fill(255);
    assert!(Image::parse(&b).is_err());
    b[1028] = 9;
    assert_eq!(
        Image::parse(&b),
        Err(Error::Unsupported(Unsupported::Generation(9)))
    );
}
#[test]
fn authentication_required() {
    let (s, mut c) = world();
    let b = image(IPC as u32);
    s.run(c.stage(&s, &Image::parse(&b).unwrap())).unwrap();
    let table = layout();
    let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
    manager.state = 0;
    assert_eq!(
        s.run(c.start(&s, &mut manager, &[])),
        Err(Error::Device(Fault::Manager))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(c.info().is_none());
    assert_eq!(manager.commands, [0]);
    s.run(c.stop(&s, &mut manager)).unwrap();
    assert_eq!(manager.commands, [0, 0]);
}
#[test]
fn power_and_boot_deadlines() {
    let (s, mut c) = world();
    let b = image(IPC as u32);
    let i = Image::parse(&b).unwrap();
    let table = layout();
    let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
    s.with_device(|m, _| m.inject(Some(Injection::Power)));
    assert!(matches!(
        s.run(c.stage(&s, &i)),
        Err(Error::Timeout {
            waiting_for: Wait::Power,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Some(Injection::Boot)));
    s.run(c.stop(&s, &mut manager)).unwrap();
    manager.state = 1;
    s.run(c.stage(&s, &i)).unwrap();
    assert!(matches!(
        s.run(c.start(&s, &mut manager, &[])),
        Err(Error::Timeout {
            waiting_for: Wait::Boot,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(s.with_device(|m, _| m.requested));
    manager.reject = Some(0x8000);
    assert_eq!(
        s.run(c.stop(&s, &mut manager)),
        Err(Error::Device(Fault::Status(0x8000)))
    );
    s.run(c.stop(&s, &mut manager)).unwrap();
    assert_eq!(manager.state, 0);
}
#[test]
fn transport_rejection_timeout_and_tag() {
    let (s, _) = world();
    let b = fast().timeouts.manager;
    let mut p = Queue::new(0, 12);
    assert!(matches!(
        s.run(manager::command(&mut p, &s, Command::Get, b)),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    p.depth = 5;
    assert!(matches!(
        s.run(manager::command(&mut p, &s, Command::Get, b)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    p.fault = Some(hw::Kind::Gone);
    assert_eq!(s.run(manager::unload(&mut p, &s, b)), Err(Error::Gone));
    for reply in [
        vec![0; 12],
        vec![1, 0, 0, 128, 0, 0, 0, 0],
        vec![1, 0, 0, 128, 0, 0, 0, 0, 3, 0, 0, 0],
    ] {
        p.incoming.push_back(reply);
        assert_eq!(
            s.run(manager::command(&mut p, &s, Command::Get, b)),
            Err(Error::Device(Fault::Manager))
        );
    }
}
#[test]
fn table_fields_are_untrusted() {
    let table = layout();
    let header = table.services[0].up.header;
    for (i, n, e) in [
        (24, 201, Fault::Directory),
        (24, 0, Fault::Directory),
        (28, 88, Fault::Directory),
        (32, u32::MAX - 3, Fault::Directory),
        (header, 144, Fault::Region),
        (header + 4, u32::MAX, Fault::Region),
        (header + 8, u32::MAX, Fault::Region),
        (table.services[1].up.header + 8, 2, Fault::Region),
        (144, 0, Fault::Name),
    ] {
        let (s, mut c) = world();
        update(&s, |b| {
            table.publish(b);
            b[i..i + 4].copy_from_slice(&n.to_le_bytes());
        });
        assert_eq!(c.handoff(&s, IPC), Err(Error::Device(e)), "i={i}");
        assert_eq!(c.state(), State::Attached);
    }
    let (s, mut c) = world();
    update(&s, |b| {
        table.publish(b);
        b.copy_within(144..176, 240);
    });
    assert_eq!(c.handoff(&s, IPC), Err(Error::Device(Fault::Name)));
}
#[test]
fn futures() {
    let h = hw::NopHal;
    let mut c = Controller::new(
        hw::testing::ZeroMmio,
        hw::dma::HostDma::new([0; 4096], DMA_BASE),
        fast(),
    )
    .unwrap();
    let mut port = Queue::new(1, 12);
    let raw = image(IPC as u32);
    let i = Image::parse(&raw).unwrap();
    {
        let f = c.stage(&h, &i);
        hw::testing::assert_send(&f);
        println!("stage {}", size_of_val(&f));
    }
    {
        let f = c.start(&h, &mut port, &[]);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h, &mut port);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
