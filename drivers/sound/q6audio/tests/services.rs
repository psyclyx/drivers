//! Service-to-service routing and out-of-band ownership.
mod common;
use common::{Memory, config, endpoint, fmt, id, iface, open, sim};
use hw::{DmaBuffer, time::ms};
use q6::{
    Direction, Get, Id, Layout, Parameter, Service, Target, Values, adm, afe,
    asm::{Boundary, Performance, Start},
};
use q6audio::{
    DeviceState, Error, Fault, FrontEnd, Invalid, Mapping, Processor, Result, State, Stream,
};
use q6audio_model::{Fault as Inject, Port};

fn device() -> adm::Open {
    adm::Open::single(
        adm::Version::V8,
        adm::Path::Playback,
        Performance::LowLatency,
        0,
        adm::Endpoint {
            port: endpoint(),
            rate: fmt().rate,
            bits: fmt().bits,
            channels: fmt().channels,
        },
    )
}
fn play(vanish: Option<usize>) -> (Result<()>, usize) {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    let mut fe = FrontEnd::new(endpoint());
    let mut processor = Processor::new(endpoint());
    let mut stream =
        Stream::<_, 2>::new(s.alloc(4096, 4096), id(), Direction::Playback, 192).unwrap();
    if let Some(i) = vanish {
        s.with_device(|m, _| m.vanish_at(i));
    }
    let result = s
        .run_within(ms(100), async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port);
            let fw = client.start(&s).await?;
            assert_eq!(adm::Version::for_api(fw.adm, false), adm::Version::V8);
            fe.configure(&s, &mut client, iface()).await?;
            fe.option(&s, &mut client, afe::Extra::Delay(30)).await?;
            fe.start(&s, &mut client).await?;
            let copp = processor.open(&s, &mut client, device()).await?;
            assert_eq!(copp.id(), 0);
            let p = Parameter {
                id: Id {
                    module: 17,
                    instance: 2,
                    parameter: 19,
                },
                data: &[1, 2, 3, 4],
            };
            processor.set(&s, &mut client, Values::Inline(&[p])).await?;
            assert_eq!(processor.get(&s, &mut client, p.id, 16).await?, p.data);
            stream
                .pcm(&s, &mut client, open(Direction::Playback), fmt())
                .await?;
            let session = u16::from(id().session());
            client
                .route(&s, adm::Matrix::Rx, session, &[&processor])
                .await?;
            s.with_device(|m, _| {
                assert_eq!(&m.routes[&(0, session)], &[copp.id()]);
                assert!(m.running.contains(&endpoint().id()));
            });
            stream
                .control()
                .run(&s, &mut client, Start::Immediate)
                .await?;
            let tag = stream
                .try_write(&s, &mut client, &[0x55; 192], Boundary::PCM)?
                .unwrap();
            let event = client.receive(&s)?.unwrap();
            let done = stream.complete(&s, client.channel(), event)?.unwrap();
            assert_eq!((done.tag, done.bytes), (tag, 192));
            stream.control().drain(&s, &mut client, false).await?;
            client.route(&s, adm::Matrix::Rx, session, &[]).await?;
            stream.close(&s, &mut client).await?;
            processor.close(&s, &mut client).await?;
            fe.stop(&s, &mut client).await?;
            c.stop(&s)
        })
        .expect("complete route must stay within the watchdog");
    let accesses = s.with_device(|m, _| m.accesses);
    if result.is_ok() {
        assert_eq!(c.owned(), 0);
        s.with_device(|m, _| {
            assert!(m.routes.values().all(Vec::is_empty));
            assert!(m.running.is_empty() && m.processors.is_empty());
            assert!(m.streams.is_empty() && m.maps.is_empty());
            assert_eq!(m.output, vec![0x55; 192]);
        });
    } else {
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        stream.recover(&s, &c).unwrap();
        fe.after_reset(&s, &c).unwrap();
        processor.after_reset(&s, &c).unwrap();
        assert!(stream.into_buffer().is_ok());
    }
    (result, accesses)
}
#[test]
fn playback_route_and_surprise_removal() {
    let (result, count) = play(None);
    result.unwrap();
    println!("AFE ADM ASM playback route {count} accesses");
    assert!(count > 30);
    for i in 1..=count {
        assert_eq!(play(Some(i)), (Err(Error::Gone), i), "access {i}");
    }
}
#[test]
fn port_setup_is_repeatable_after_partial_usb_setup() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let usb = afe::Usb {
        token: 0x1234,
        big_endian: true,
        interval: 250,
    };
    let cfg = afe::Config {
        port: afe::Port::new(0x7000).unwrap(),
        interface: afe::Interface::Usb(usb),
        ..iface()
    };
    let mut fe = FrontEnd::new(cfg.port);
    assert!(s.run(fe.start(&s, &mut client)).is_err());
    assert!(s.run(fe.configure(&s, &mut client, iface())).is_err());
    assert!(
        s.run(fe.configure(
            &s,
            &mut client,
            afe::Config {
                layout: Layout::Legacy,
                ..cfg
            }
        ))
        .is_err()
    );
    assert_eq!(s.with_device(|m, _| m.requests.len()), 2);
    s.with_device(|m, _| m.inject(Inject::Reject(13)));
    assert_eq!(
        s.run(fe.configure(&s, &mut client, cfg)),
        Err(Error::Device(Fault::Status(13)))
    );
    assert_eq!(fe.state(), DeviceState::Idle);
    s.run(fe.configure(&s, &mut client, cfg)).unwrap();
    assert_eq!(fe.state(), DeviceState::Configured);
    assert_eq!(s.with_device(|m, _| m.requests.len()), 7);
    s.run(fe.start(&s, &mut client)).unwrap();
    assert_eq!(
        s.run(fe.configure(&s, &mut client, cfg)),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.with_device(|m, _| m.inject(Inject::Reject(7)));
    assert!(s.run(fe.stop(&s, &mut client)).is_err());
    assert_eq!(fe.state(), DeviceState::Running);
    assert_eq!(client.channel().owned(), 1);
    s.run(fe.stop(&s, &mut client)).unwrap();
    let mut timer = FrontEnd::new(afe::Port::new(0x8001).unwrap());
    s.run(timer.timer(&s, &mut client, true)).unwrap();
    assert_eq!(timer.state(), DeviceState::Running);
    s.run(timer.stop(&s, &mut client)).unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn adm_route_validation_and_recovery() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut processor = Processor::new(endpoint());
    assert!(
        s.run(client.route(&s, adm::Matrix::Rx, 1, &[&processor]))
            .is_err()
    );
    let first = s.run(processor.open(&s, &mut client, device())).unwrap();
    assert_eq!(processor.active(), Some((first, adm::Path::Playback)));
    assert_eq!(
        s.run(processor.open(&s, &mut client, device())),
        Err(Error::Invalid(Invalid::Busy))
    );
    for matrix in [
        adm::Matrix::Tx,
        adm::Matrix::Listen,
        adm::Matrix::CompressedRx,
    ] {
        assert_eq!(
            s.run(client.route(&s, matrix, 1, &[&processor])),
            Err(Error::Invalid(Invalid::Endpoint))
        );
    }
    assert!(
        s.run(client.route(&s, adm::Matrix::Rx, 1, &[&processor; 2]))
            .is_err()
    );
    assert!(
        s.run(client.route(&s, adm::Matrix::Rx, 1, &[&processor; 6]))
            .is_err()
    );
    let mut another = Processor::new(endpoint());
    s.run(another.open(&s, &mut client, device())).unwrap();
    s.run(client.route(&s, adm::Matrix::Rx, 1, &[&processor, &another]))
        .unwrap();
    assert_eq!(s.with_device(|m, _| m.routes[&(0, 1)].clone()), vec![0, 1]);
    assert!(another.after_reset(&s, client.channel()).is_err());
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    s.run(c.bind(&mut port).start(&s)).unwrap();
    assert_eq!(
        s.run(another.close(&s, &mut c.bind(&mut port))),
        Err(Error::Invalid(Invalid::Peer))
    );
    another.after_reset(&s, &c).unwrap();
    processor.after_reset(&s, &c).unwrap();
    assert_eq!(processor.active(), None);
    assert_eq!(c.owned(), 0);
}
#[test]
fn corrupt_resource_response_requires_reset() {
    for service in [Service::Adm, Service::Asm] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut client = c.bind(&mut port);
        let mut mapping = Mapping::new(s.alloc(4096, 4096), service).unwrap();
        let mut processor = Processor::new(endpoint());
        if service == Service::Adm {
            s.with_device(|m, _| m.inject(Inject::Payload));
            assert!(s.run(processor.open(&s, &mut client, device())).is_err());
        } else {
            s.with_device(|m, _| m.inject(Inject::Zero));
            assert!(s.run(mapping.map(&s, &mut client)).is_err());
            assert!(mapping.local().is_err());
            assert!(mapping.recover(&s, client.channel()).is_err());
        }
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        mapping.recover(&s, &c).unwrap();
        assert!(mapping.into_buffer().is_ok());
    }
}
#[test]
fn calibration_batches_in_both_layouts() {
    for layout in [Layout::Instances, Layout::Legacy] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.attach(q6audio::Config { layout, ..config() });
        let mut port = Port(&s);
        let mut client = c.bind(&mut port);
        s.run(client.start(&s)).unwrap();
        let mut mapping = Mapping::new(s.alloc(4096, 4096), Service::Afe).unwrap();
        mapping.local().unwrap().zero(0, 4096);
        let handle = s.run(mapping.map(&s, &mut client)).unwrap();
        assert_eq!(mapping.handle(), Some(handle));
        assert!(mapping.local().is_err());
        let id = Id::new(42, 51);
        let get = Get {
            target: endpoint().target(),
            layout,
            id,
            max_bytes: 16,
        };
        assert_eq!(
            s.run(client.get(&s, get)),
            Err(Error::Device(Fault::Status(3)))
        );
        let mut packed = [0; 128];
        let p = Parameter { id, data: &[7; 12] };
        let q = Parameter {
            id: Id::new(42, 52),
            data: &[8; 8],
        };
        let off = p.encode(layout, &mut packed).unwrap();
        let len = off + q.encode(layout, &mut packed[off..]).unwrap();
        let range = mapping
            .upload_checked(&s, &mut client, 32, &packed[..len])
            .unwrap();
        assert_eq!(range.data.address, mapping.region().address + 32);
        assert!(mapping.external(33, 4).is_err());
        assert!(mapping.external(4096, 4).is_err());
        assert!(
            s.run(mapping.set(
                &s,
                &mut client,
                Target::Stream(common::id()),
                32,
                len as u32
            ))
            .is_err()
        );
        s.run(mapping.set(&s, &mut client, get.target, 32, len as u32))
            .unwrap();
        assert_eq!(s.run(client.get(&s, get)).unwrap(), p.data);
        assert_eq!(
            s.run(client.get(&s, Get { id: q.id, ..get })).unwrap(),
            q.data
        );
        assert_eq!(
            s.run(client.get(
                &s,
                Get {
                    max_bytes: 4,
                    ..get
                }
            )),
            Err(Error::Device(Fault::Status(2)))
        );
        s.with_device(|m, _| m.inject(Inject::Payload));
        assert!(s.run(client.get(&s, get)).is_err());
        assert_eq!(client.channel().state(), State::Running);
        assert!(mapping.recover(&s, client.channel()).is_err());
        s.run(mapping.unmap(&s, &mut client)).unwrap();
        assert!(mapping.local().is_ok());
        assert!(mapping.external(32, len as u32).is_err());
        c.stop(&s).unwrap();
    }
}
#[test]
fn service_local_topology_registration() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    for service in [Service::Core, Service::Afe, Service::Adm, Service::Asm] {
        let mut map = Mapping::new(s.alloc(4096, 4096), service).unwrap();
        map.local().unwrap().write_bytes(0, &[0x45; 48]);
        s.run(map.map(&s, &mut client)).unwrap();
        s.run(map.topology(&s, &mut client, 0, 48, true)).unwrap();
        let remove = s.run(map.topology(&s, &mut client, 0, 48, false));
        assert_eq!(remove.is_ok(), service == Service::Core);
        s.run(map.unmap(&s, &mut client)).unwrap();
    }
    assert_eq!(s.with_device(|m, _| m.maps.len()), 0);
    c.stop(&s).unwrap();
}
