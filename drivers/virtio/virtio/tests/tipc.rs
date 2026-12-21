//! Trusty virtual IPC. Use the actual monitor controller and backend.
#![cfg(feature = "trusty")]
use core::cell::RefCell;
use hw::{Bound, DmaBuffer, time::ms};
use ipc::Packet;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use trusty::{Transfer, Trusty};
use trusty_ipc::{Control, Object};
use trusty_smc::{Config as MonitorConfig, Controller as Monitor};
use trusty_smc_model::{Injection as Secure, Model, ModelConfig as Firmware};
use virtio::{
    Error,
    error::{Fault, Invalid, Wait},
    tipc::{
        Buffers, Config, Controller, Device, State, Status, Timeouts,
        table::{self, Info, Ring},
    },
};
use virtio_model::tipc::{Backend, Bridge, Injection, ModelConfig};
type Memory = SimDma<Model>;
type Host<'a> = Monitor<Bridge<'a, SimMmio<Model>>, Memory, 40>;
type Table = Controller<Memory, 2>;
type Port = Device<Memory, 8, 4, 4, 4>;
fn fast() -> Config {
    let bound = Bound::new(ms(10), ms(1));
    Config {
        timeouts: Timeouts {
            online: bound,
            connect: bound,
            space: bound,
        },
    }
}
fn world(api: u32) -> Sim<Model> {
    Sim::new(
        Model::new(Firmware {
            api,
            ..Firmware::default()
        }),
        DMA_BASE,
    )
}
fn pages<const N: usize>(s: &Sim<Model>, info: Info, ring: Ring) -> Buffers<Memory, N> {
    Buffers {
        ring: s.alloc(ring.bytes().unwrap(), 4096),
        messages: core::array::from_fn(|_| s.alloc(info.message_bytes(), 4096)),
    }
}
fn device(s: &Sim<Model>, info: Info) -> virtio::Result<Port> {
    Port::new(info, pages(s, info, info.rx()), pages(s, info, info.tx()))
}
fn host<'a>(s: &'a Sim<Model>, peers: &'a [RefCell<Backend>]) -> Host<'a> {
    let mut t = Monitor::new(
        Bridge::new(s, s.mmio(), peers),
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        MonitorConfig::LINUX,
    );
    t.start(s).unwrap();
    t
}
fn live<'a>(s: &'a Sim<Model>, peers: &'a [RefCell<Backend>]) -> (Host<'a>, Table, Port) {
    let mut t = host(s, peers);
    let mut c = Table::new(s.alloc(4096, 4096), fast());
    s.run(c.load(&mut t, s)).unwrap();
    let mut d = device(s, c.devices().next().unwrap()).unwrap();
    d.bind(&mut c, &mut t, s).unwrap();
    s.run(c.start(&mut t, s)).unwrap();
    (t, c, d)
}
fn finish(s: &Sim<Model>, t: &mut Host<'_>, c: &mut Table, d: &mut Port) {
    s.run(c.stop(t, s)).unwrap();
    d.release(c, t, s).unwrap();
    c.release(t, s).unwrap();
    t.stop(s).unwrap();
    s.with_device(|m, _| assert!(m.valid && m.grants.is_empty() && m.mailbox().is_none()));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, CONDUIT).next(), None);
    assert_eq!(audit::sync(&trace, CONDUIT).next(), None);
}
fn peers() -> [RefCell<Backend>; 1] {
    [RefCell::new(Backend::new(ModelConfig::default()))]
}
#[test]
fn secure_ipc() {
    for api in [0, 2, 3, 4, 5] {
        let s = world(api);
        let peers = peers();
        let (mut t, mut c, mut d) = live(&s, &peers);
        {
            let mut session = d.session(&c, &mut t, &s).unwrap();
            s.run(session.wait_online()).unwrap();
            let ch = session.allocate().unwrap();
            let reply = s.run(session.connect(ch, b"com.example.service")).unwrap();
            assert_eq!(reply.target, ch.address());
            assert_eq!(session.status(ch), Ok(Status::Connected(reply)));
            {
                let mut port = session.port(ch);
                assert_eq!(port.try_send(b"hello"), Ok(true));
                assert!(matches!(
                    port.try_recv(&mut [0; 3]),
                    Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
                ));
                let mut buf = [0; 5];
                assert_eq!(port.try_recv(&mut buf), Ok(Some(5)));
                assert_eq!(&buf, b"hello");
                assert_eq!(port.try_recv(&mut buf), Ok(None));
            }
            s.run(session.close(ch)).unwrap();
            assert!(session.status(ch).is_err());
        }
        if api == 5 {
            let peer = peers[0].borrow();
            assert!(peer.handles.iter().all(|v| *v > u64::from(u32::MAX)));
            s.with_device(|m, _| {
                assert_eq!(m.grants.len(), 15);
                assert_eq!(m.grants.values().filter(|g| g.permissions == 1).count(), 4);
                assert!(
                    m.frames
                        .iter()
                        .any(|f| f[0] == 0x3c00_0003 && f[1] == 0x3200_0019)
                );
            });
        }
        finish(&s, &mut t, &mut c, &mut d);
        let (rx, tx) = d.into_buffers();
        assert_eq!(rx.messages.len(), 8);
        assert_eq!(tx.ring.len(), 8192);
    }
}
#[test]
fn multiple_devices() {
    let s = world(5);
    let configs = [
        ModelConfig::default(),
        ModelConfig {
            notify: 0x4001,
            rings: [0xbe00, 0xbe01],
            sizes: [4, 2],
            align: 128,
            features: 0,
            ..ModelConfig::default()
        },
    ];
    let peers = configs.map(|cfg| RefCell::new(Backend::new(cfg)));
    let mut t = host(&s, &peers);
    let mut c = Table::new(s.alloc(4096, 4096), fast());
    s.run(c.load(&mut t, &s)).unwrap();
    let mut list: Vec<_> = c.devices().map(|x| device(&s, x).unwrap()).collect();
    assert_eq!(list.len(), 2);
    for d in &mut list {
        d.bind(&mut c, &mut t, &s).unwrap();
    }
    assert_eq!(
        list[0].bind(&mut c, &mut t, &s),
        Err(Error::Invalid(Invalid::TrustyState))
    );
    s.run(c.start(&mut t, &s)).unwrap();
    for (i, d) in list.iter_mut().enumerate() {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        let ch = session.allocate().unwrap();
        s.run(session.connect(ch, b"echo")).unwrap();
        let mut port = session.port(ch);
        port.try_send(&[i as u8]).unwrap();
        assert_eq!(peers[i].borrow().frames[0].bytes, [i as u8]);
    }
    s.run(c.stop(&mut t, &s)).unwrap();
    assert!(c.release(&mut t, &s).is_err());
    for dev in &mut list {
        dev.release(&mut c, &mut t, &s).unwrap();
    }
    c.release(&mut t, &s).unwrap();
    t.stop(&s).unwrap();
}
#[test]
fn multiplex() {
    let s = world(5);
    let peers = peers();
    let (mut t, mut c, mut d) = live(&s, &peers);
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        let first = session.allocate().unwrap();
        let second = session.allocate().unwrap();
        let resp = s.run(session.connect(first, b"a")).unwrap();
        s.run(session.connect(second, b"b")).unwrap();
        for pkt in [1u8, 2, 3] {
            assert!(session.try_send(first, &[pkt], &[]).unwrap());
        }
        assert!(session.try_send(second, &[8], &[]).unwrap());
        let mut byte = [0];
        assert_eq!(session.port(second).try_recv(&mut byte).unwrap(), Some(1));
        assert_eq!(byte, [8]);
        for pkt in [1, 2, 3] {
            assert_eq!(session.port(first).try_recv(&mut byte).unwrap(), Some(1));
            assert_eq!(byte, [pkt]);
        }
        s.run(session.close(first)).unwrap();
        let new = session.allocate().unwrap();
        assert_ne!(first.address(), new.address());
        assert!(session.status(first).is_err());
        s.run(session.connect(new, b"c")).unwrap();
        let mut peer = peers[0].borrow_mut();
        peer.message(resp.remote, first.address(), b"old", &[]);
        peer.control(Control::Offline);
        peer.tick(&s);
        drop(peer);
        session.pump().unwrap();
        assert_eq!(session.status(new), Ok(Status::Disconnected));
        assert_eq!(session.status(second), Ok(Status::Disconnected));
        assert_eq!(session.peek(new), Err(Error::Device(Fault::TrustyOffline)));
        assert_eq!(session.allocate(), Err(Error::Device(Fault::TrustyOffline)));
    }
    finish(&s, &mut t, &mut c, &mut d);
}
#[test]
fn objects() {
    let s = world(5);
    let peers = peers();
    let (mut t, mut c, mut d) = live(&s, &peers);
    let area = s.alloc(4096, 4096);
    let id = t
        .share(
            &s,
            &trusty::pages(&area).unwrap(),
            Transfer {
                tag: 33,
                ..Transfer::SHARED
            },
        )
        .unwrap();
    let obj = Object {
        id: id.0,
        tag: 33,
        size: 4096,
    };
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        let ch = session.allocate().unwrap();
        let remote = s.run(session.connect(ch, b"mem")).unwrap().remote;
        assert!(session.try_send(ch, b"req", &[obj]).unwrap());
        assert_eq!(
            session.try_send(ch, b"bad", &[obj]),
            Err(Error::Invalid(Invalid::TrustyObject))
        );
        assert_eq!(peers[0].borrow().frames[0].objects, [obj]);
        let mut data = [0; 8];
        assert_eq!(session.port(ch).try_recv(&mut data), Ok(Some(3)));
        {
            let mut peer = peers[0].borrow_mut();
            peer.message(remote, ch.address(), b"receive", &[obj]);
            peer.tick(&s);
        }
        assert_eq!(session.peek(ch).unwrap().unwrap().objects, 1);
        assert_eq!(
            session.port(ch).try_recv(&mut data),
            Err(Error::Invalid(Invalid::TrustyObject))
        );
        let mut objs = [Object {
            size: 0,
            tag: 0,
            id: 0,
        }];
        assert_eq!(
            session
                .try_recv(ch, &mut data, &mut objs)
                .unwrap()
                .unwrap()
                .bytes,
            7
        );
        assert_eq!(objs, [obj]);
        assert_eq!(&data[..7], b"receive");
    }
    assert_eq!(d.take_release(), Some(id));
    assert_eq!(d.take_release(), None);
    t.reclaim(&s, id).unwrap();
    finish(&s, &mut t, &mut c, &mut d);
}
#[test]
fn bad_messages() {
    let s = world(5);
    let peers = peers();
    let (mut t, mut c, mut d) = live(&s, &peers);
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        let ch = session.allocate().unwrap();
        let remote = s.run(session.connect(ch, b"test")).unwrap().remote;
        for i in 0..12 {
            {
                let mut peer = peers[0].borrow_mut();
                match i % 4 {
                    0 => peer.message(remote + 100, ch.address(), b"spoof", &[]),
                    1 => peer.enqueue(vec![0; 7]),
                    2 => peer.control(Control::Release(0x55)),
                    _ => {
                        peer.inject(Injection::Length);
                        peer.control(Control::Online);
                    }
                }
                peer.tick(&s);
            }
            assert_eq!(session.pump(), Err(Error::Device(Fault::TrustyMessage)));
        }
        assert!(session.port(ch).try_send(b"abc").unwrap());
        assert_eq!(session.port(ch).try_recv(&mut [0; 3]), Ok(Some(3)));
        {
            let mut peer = peers[0].borrow_mut();
            peer.inject(Injection::BadId);
            peer.control(Control::Online);
            peer.tick(&s);
        }
        assert!(matches!(
            session.pump(),
            Err(Error::Device(Fault::QueueBroken(_)))
        ));
    }
    finish(&s, &mut t, &mut c, &mut d);
}
#[test]
fn refusal_timeout_and_backpressure() {
    let s = world(5);
    let peers = peers();
    let (mut t, mut c, mut d) = live(&s, &peers);
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        let ch = session.allocate().unwrap();
        peers[0].borrow_mut().inject(Injection::Reject(7));
        assert_eq!(
            s.run(session.connect(ch, b"missing")),
            Err(Error::Device(Fault::TrustyRejected(7)))
        );
        s.run(session.close(ch)).unwrap();
        let ch = session.allocate().unwrap();
        peers[0].borrow_mut().inject(Injection::Drop);
        assert!(matches!(
            s.run(session.connect(ch, b"busy")),
            Err(Error::Timeout {
                waiting_for: Wait::TrustyConnect,
                ..
            })
        ));
        assert_eq!(session.status(ch), Ok(Status::Connecting));
        s.run(session.close(ch)).unwrap();
        let ch = session.allocate().unwrap();
        s.run(session.connect(ch, b"echo")).unwrap();
        peers[0].borrow_mut().inject(Injection::Pause(true));
        for _ in 0..4 {
            assert!(session.port(ch).try_send(b"test").unwrap());
        }
        assert!(!session.port(ch).try_send(b"fifth").unwrap());
        assert!(matches!(
            s.run(session.close(ch)),
            Err(Error::Timeout {
                waiting_for: Wait::TrustySpace,
                ..
            })
        ));
        {
            let mut peer = peers[0].borrow_mut();
            peer.inject(Injection::Pause(false));
            peer.tick(&s);
        }
        s.run(session.close(ch)).unwrap();
    }
    finish(&s, &mut t, &mut c, &mut d);
}
#[test]
fn deferred_kick() {
    let s = world(5);
    let peers = peers();
    let (mut t, mut c, mut d) = live(&s, &peers);
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        let ch = session.allocate().unwrap();
        s.run(session.connect(ch, b"x")).unwrap();
        session.flush().unwrap();
        s.with_device(|m, _| m.inject(Secure::Status(-13)));
        assert!(session.port(ch).try_send(b"once").unwrap());
    }
    assert!(t.pending().is_some());
    assert_eq!(
        s.run(c.stop(&mut t, &s)),
        Err(Error::Invalid(Invalid::TrustyState))
    );
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        assert!(session.flush().unwrap());
        assert_eq!(session.pump(), Ok(()));
        assert_eq!(peers[0].borrow().frames.len(), 1);
    }
    finish(&s, &mut t, &mut c, &mut d);
}
#[test]
fn cancelled_lifecycle() {
    let s = world(5);
    let peers = peers();
    let mut t = host(&s, &peers);
    let mut c = Table::new(s.alloc(4096, 4096), fast());
    s.with_device(|m, _| m.inject(Secure::Status(-13)));
    assert!(s.run_within(ms(1), c.load(&mut t, &s)).is_none());
    assert_eq!(c.state(), State::Loading);
    s.run(c.load(&mut t, &s)).unwrap();
    let mut d = device(&s, c.devices().next().unwrap()).unwrap();
    s.with_device(|m, _| m.inject(Secure::Ffa(-2)));
    assert_eq!(
        d.bind(&mut c, &mut t, &s),
        Err(Error::Device(Fault::TrustyMonitor(hw::Kind::Device)))
    );
    assert!(s.run(c.start(&mut t, &s)).is_err());
    d.bind(&mut c, &mut t, &s).unwrap();
    s.with_device(|m, _| m.inject(Secure::Status(-13)));
    assert!(s.run_within(ms(1), c.start(&mut t, &s)).is_none());
    s.run(c.start(&mut t, &s)).unwrap();
    s.with_device(|m, _| m.inject(Secure::Status(-13)));
    assert!(s.run_within(ms(1), c.stop(&mut t, &s)).is_none());
    s.run(c.stop(&mut t, &s)).unwrap();
    s.with_device(|m, _| m.inject(Secure::Ffa(-6)));
    assert!(d.release(&mut c, &mut t, &s).is_err());
    assert!(c.release(&mut t, &s).is_err());
    d.release(&mut c, &mut t, &s).unwrap();
    c.release(&mut t, &s).unwrap();
    t.stop(&s).unwrap();
}
#[test]
fn table_bounds() {
    let bytes = virtio_model::tipc::table(&[ModelConfig::default()]);
    for cut in 0..bytes.len() {
        assert!(table::parse::<1>(&bytes.as_slice(), cut).is_err());
    }
    let info = table::parse::<1>(&bytes.as_slice(), bytes.len()).unwrap()[0].unwrap();
    assert_eq!(info.tx().bytes(), Some(8192));
    assert_eq!(info.config().size, 4096);
    for (off, value) in [
        (0, 2u32),
        (4, u32::MAX),
        (16, 17),
        (40, u32::MAX),
        (52, 0),
        (56, 6),
        (88, u32::MAX),
    ] {
        let mut b = bytes.clone();
        b[off..off + 4].copy_from_slice(&value.to_le_bytes());
        assert!(
            table::parse::<1>(&b.as_slice(), b.len()).is_err(),
            "off {off}"
        );
    }
    let b = virtio_model::tipc::table(&[ModelConfig::default(); 2]);
    assert_eq!(
        table::parse::<2>(&b.as_slice(), b.len()),
        Err(Error::Device(Fault::TrustyTable))
    );
}

#[test]
fn manager() {
    use google_gsa::{
        Image,
        manager::{Channel as Manager, Command, LINUX, Status as Engine},
    };
    let s = world(5);
    let peers = peers();
    let (mut t, mut c, mut d) = live(&s, &peers);
    {
        let mut session = d.session(&c, &mut t, &s).unwrap();
        s.run(session.wait_online()).unwrap();
        for (img, expected) in [
            (Image::Dsp, Engine::Running),
            (Image::Tpu, Engine::Suspended),
        ] {
            let ch = session.allocate().unwrap();
            s.run(session.connect(ch, img.port().as_bytes())).unwrap();
            {
                let mut client = Manager::new(session.port(ch), img, LINUX).unwrap();
                peers[0]
                    .borrow_mut()
                    .inject(Injection::Reply(vec![1, 0, 0, 128, 0, 0, 0, 0, 3, 0, 0, 0]));
                assert_eq!(s.run(client.command(&s, Command::Get)).unwrap(), expected);
            }
            assert_eq!(
                peers[0].borrow().frames.last().unwrap().bytes,
                [1, 0, 0, 0, 0, 0, 0, 0]
            );
            s.run(session.close(ch)).unwrap();
        }
    }
    finish(&s, &mut t, &mut c, &mut d);
}
use probe::{Faulty, Removal, audit};

use trusty_smc_model::CONDUIT;
fn translate(e: trusty_smc::Error) -> Error {
    match e {
        trusty_smc::Error::Gone => Error::Gone,
        _ => Error::Device(Fault::TrustyMonitor(e.kind())),
    }
}

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let view = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let peers = peers();
            let mut t = Monitor::<_, _, 40>::new(
                Bridge::new(&s, view, &peers),
                s.alloc(4096, 4096),
                s.alloc(4096, 4096),
                MonitorConfig::LINUX,
            );
            t.start(&s).map_err(translate)?;
            let mut c = Table::new(s.alloc(4096, 4096), fast());
            c.load(&mut t, &s).await?;
            let mut d = device(&s, c.devices().next().unwrap())?;
            d.bind(&mut c, &mut t, &s)?;
            c.start(&mut t, &s).await?;
            {
                let mut session = d.session(&c, &mut t, &s)?;
                session.wait_online().await?;
                let ch = session.allocate()?;
                session.connect(ch, b"test").await?;
                assert!(session.port(ch).try_send(b"hello")?);
                let mut data = [0; 5];
                assert_eq!(session.port(ch).try_recv(&mut data)?, Some(5));
                assert_eq!(&data, b"hello");
                session.close(ch).await?;
            }
            c.stop(&mut t, &s).await?;
            d.release(&mut c, &mut t, &s)?;
            c.release(&mut t, &s)?;
            t.stop(&s).map_err(translate)?;
            s.with_device(|m, _| assert!(m.valid && m.grants.is_empty()));
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, CONDUIT).count(), 0);
    assert_eq!(audit::sync(&trace, CONDUIT).next(), None);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn sizes() {
    use hw::{BusAddr, NopHal, dma::HostDma};
    let mut t = Monitor::<_, _, 4>::new(
        smccc_model::Model::default(),
        HostDma::new([0; 4096], BusAddr(0)),
        HostDma::new([0; 4096], BusAddr(4096)),
        MonitorConfig::LINUX,
    );
    let mut c = Controller::<_, 2>::new(HostDma::new([0; 4096], BusAddr(8192)), Config::LINUX);
    {
        let f = c.load(&mut t, &NopHal);
        hw::testing::assert_send(&f);
        println!("load {}", size_of_val(&f));
    }
    {
        let f = c.start(&mut t, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut t, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest::proptest! {
#[test]
fn resource_lengths(size in 0usize..200,offset in 0usize..200,limit in 0usize..200){
proptest::prop_assert_eq!(table::extent(offset,size,limit),size+offset<=limit);
}
#[test]
fn split_layout(count in 0..=32768u16,shift in 2..25u32){
let align=1u32<<shift;
let r=Ring{count,align,notify:0};
let value=r.bytes();
proptest::prop_assert_eq!(value.is_some(),count.is_power_of_two());
if let Some(bytes)=value{
let expected=(18*count as usize+6).next_multiple_of(align as usize)+6+8*count as usize;
proptest::prop_assert_eq!(bytes,expected.next_multiple_of(4096));
}
}
}
