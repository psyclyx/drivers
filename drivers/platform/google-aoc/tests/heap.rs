//! Reserved tail geometry, firmware handoff and live cyclic windows.
mod common;
use common::{IPC, fast, update};
use google_aoc::{
    Controller, Error, Fault, Image, Invalid, Kind, Parameter, State, Unsupported,
    heap::{Area, Layout as Heaps, PAGE, Sizes},
    mapped::Storage,
    regs::REQUEST,
};
use google_aoc_model::{Layout, Manager, Model, duplex, image};
use hw::{Barrier, BusAddr, DmaBuffer, Fence};
use ipc::{Cyclic, cyclic::Flow};
use probe::{DmaOp, Record, audit};
use sim::{DMA_BASE, Sim};
const SMALL: Sizes = Sizes {
    sensor: PAGE,
    playback: PAGE,
    capture: PAGE,
};
const REMOTE: u32 = 0x5000_0000;
fn reserve(pages: usize) -> (Sim<Model>, common::Aoc, Heaps) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(pages * 4096, 4096), fast()).unwrap();
    let heaps = c.reserve_heaps(REMOTE, SMALL).unwrap();
    (s, c, heaps)
}
fn online() -> (Sim<Model>, common::Aoc, Heaps, Layout) {
    let (s, mut c, heaps) = reserve(4);
    let table = common::layout();
    update(&s, |b| table.publish(b));
    c.handoff(&s, IPC).unwrap();
    (s, c, heaps, table)
}
fn put(dst: &mut [u8], pos: usize, v: u32) {
    dst[pos..pos + 4].copy_from_slice(&v.to_le_bytes());
}

#[test]
fn translated_tail_and_exclusive_reservation() {
    let plan = Heaps::new(BusAddr(1 << 36), 8 << 20, REMOTE, Sizes::LINUX).unwrap();
    assert_eq!(
        plan.parameters().map(|p| p.key),
        [0x1007, 0x1008, 0x100c, 0x100d, 0x100e, 0x100f]
    );
    assert_eq!(
        plan.parameters().map(|p| p.value),
        [
            REMOTE + 0x0040_0000,
            4 << 20,
            REMOTE + 0x003f_c000,
            16 << 10,
            REMOTE + 0x003e_c000,
            64 << 10,
        ]
    );
    assert_eq!(
        plan.window(Area::Sensor).buffer.end(),
        (1 << 36) + (8 << 20)
    );
    let (s, mut c, heaps) = reserve(4);
    assert_eq!(c.heaps(), Some(heaps));
    assert!(c.sensor(0, 4).is_err());
    assert_eq!(
        c.reserve_heaps(0, SMALL),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(s.trace(), []);
}
#[test]
fn invalid_extent_and_alignment_in_either_address_space() {
    let n = 4 * 4096;
    for (base, len, remote, sizes) in [
        (4095, n, REMOTE, SMALL),
        (u64::MAX - 4095, n, REMOTE, SMALL),
        (0, n, REMOTE + 4, SMALL),
        (0, n, 0xffff_d000, SMALL),
        (0, n - 1, REMOTE, SMALL),
        (0, 3 * 4096, REMOTE, SMALL),
        (0, n, REMOTE, Sizes { sensor: 0, ..SMALL }),
        (
            0,
            n,
            REMOTE,
            Sizes {
                playback: PAGE - 1,
                ..SMALL
            },
        ),
        (
            0,
            n,
            REMOTE,
            Sizes {
                capture: 0xffff_f000,
                ..SMALL
            },
        ),
    ] {
        assert_eq!(
            Heaps::new(BusAddr(base), len, remote, sizes),
            Err(Error::Invalid(Invalid::Memory))
        );
    }
    let limit = Heaps::new(BusAddr(0), n, 0xffff_c000, SMALL).unwrap();
    assert_eq!(limit.window(Area::Sensor).address, 0xffff_f000);
}
#[test]
fn boot_publishes_verified_parameters_once() {
    let (s, mut c, plan) = reserve(4);
    let raw = image(IPC as u32);
    let image = Image::parse(&raw).unwrap();
    s.run(c.stage(&s, &image)).unwrap();
    let table = common::layout();
    let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
    let mut params = plan.parameters().to_vec();
    for i in 0..6 {
        let mut bad = params.clone();
        bad.remove(i);
        assert_eq!(
            s.run(c.start(&s, &mut manager, &bad)),
            Err(Error::Invalid(Invalid::Parameters))
        );
        let mut bad = params.clone();
        bad.push(params[i]);
        assert_eq!(
            s.run(c.start(&s, &mut manager, &bad)),
            Err(Error::Invalid(Invalid::Parameters))
        );
        let mut bad = params.clone();
        bad[i].value ^= 4;
        assert_eq!(
            s.run(c.start(&s, &mut manager, &bad)),
            Err(Error::Invalid(Invalid::Parameters))
        );
    }
    assert_eq!(c.state(), State::Staged);
    assert_eq!(manager.params.len(), 0);
    params.reverse();
    params.insert(2, Parameter { key: 3, value: 7 });
    s.run(c.start(&s, &mut manager, &params)).unwrap();
    assert_eq!(manager.params, params);
    s.run(c.stop(&s, &mut manager)).unwrap();
    assert_eq!(c.heaps(), Some(plan));
}
#[test]
fn image_boot_directory_and_service_must_fit_prefix() {
    let (s, mut c, h) = reserve(4);
    let prefix = h.prefix();
    let mut large = image(IPC as u32);
    large.resize(4096 + prefix + 1, 0x55);
    assert_eq!(
        s.run(c.stage(&s, &Image::parse(&large).unwrap())),
        Err(Error::Invalid(Invalid::Memory))
    );
    let raw = image((prefix - 136) as u32);
    assert_eq!(
        s.run(c.stage(&s, &Image::parse(&raw).unwrap())),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert_eq!(s.trace(), []);
    let table = common::layout();
    update(&s, |b| {
        table.publish(b);
        put(b, 32, (prefix - IPC - 4) as u32);
    });
    assert!(c.handoff(&s, IPC).is_err());
    update(&s, |b| {
        table.publish(b);
        put(b, table.services[1].down.header, (prefix - IPC - 12) as u32);
    });
    assert_eq!(c.handoff(&s, IPC), Err(Error::Device(Fault::Region)));
    let raw = image((prefix - 144) as u32);
    s.run(c.stage(&s, &Image::parse(&raw).unwrap())).unwrap();
    let mut manager = Manager::loaded(&s, DMA_BASE, prefix - 144, &table);
    let mut params = h.parameters().to_vec();
    params.extend([Parameter { key: 1, value: 0 }; 6]);
    assert_eq!(
        s.run(c.start(&s, &mut manager, &params)),
        Err(Error::Invalid(Invalid::Parameters))
    );
    assert_eq!(c.state(), State::Staged);
}
#[test]
fn bounded_sensor_view_and_recovery() {
    let (s, mut c, h, _) = online();
    let window = h.window(Area::Sensor);
    let mut sensor = c.sensor(4092, 4).unwrap();
    assert_eq!(sensor.bus_addr().0, window.buffer.end() - 4);
    sensor.write_u32_le(0, 0x1122_3344);
    sensor.sync_for_device(0, 4);
    s.with_bus(|b| {
        assert_eq!(
            &b.region(DMA_BASE)[4 * 4096 - 4..],
            &0x1122_3344u32.to_le_bytes()
        );
    });
    for (offset, n) in [
        (0, 0),
        (0, 4097),
        (4096, 1),
        (usize::MAX, 1),
        (2, usize::MAX),
    ] {
        assert!(c.sensor(offset, n).is_err());
    }
    c.watchdog(&s);
    assert!(c.sensor(0, 1).is_err());
    assert!(c.mapped(&s, 1, Flow::Output, Storage::Heap).is_err());
}

#[test]
fn one_publication_after_two_fragment_syncs() {
    for storage in [Storage::Heap, Storage::Service] {
        let (s, mut c, h, table) = online();
        let service = table.services[1].down;
        let remote = match storage {
            Storage::Heap => service.heap(h, Area::Playback, IPC).unwrap(),
            Storage::Service => service,
        };
        update(&s, |b| remote.set_empty(b, u32::MAX - 2, 11));
        let mut io = c.mapped(&s, 1, Flow::Output, storage).unwrap();
        let seen = io.snapshot().unwrap();
        assert_eq!(seen.buffer.len, 13);
        let base = IPC + remote.data;
        assert_eq!(io.offset(), base);
        assert_eq!(seen.buffer.addr.0, DMA_BASE.0 + base as u64);
        assert_eq!(
            io.write_output(seen, 12, &[9, 9]),
            Err(Error::Invalid(Invalid::Length))
        );
        io.write_output(seen, 0, b"abc").unwrap();
        // A control queue doorbell can precede this producer's next poll.
        s.fence(Fence::DmaWrite);
        assert_eq!(audit::sync(&s.records(), REQUEST).next(), None);
        assert_eq!(io.snapshot(), Ok(seen));
        io.write_output(seen, 3, b"defg").unwrap();
        assert_eq!(io.snapshot(), Ok(seen));
        assert_eq!(io.publish(seen, 14), Err(Error::Invalid(Invalid::Length)));
        assert_eq!(io.snapshot(), Ok(seen));
        let start = s.records().len();
        io.publish(seen, 7).unwrap();
        let trace = s.records();
        let mut ordering = Vec::new();
        for event in &trace[start..] {
            match event.record {
                Record::Dma(d) if d.op == DmaOp::SyncForDevice => {
                    ordering.push(Some((d.offset, d.len)));
                }
                Record::Fence(Fence::DmaWrite) => ordering.push(None),
                Record::Mmio(_) => panic!("unexpected mailbox activity"),
                _ => {}
            }
        }
        let head = IPC + service.header;
        assert_eq!(
            ordering,
            [
                Some((base + 11, 2)),
                Some((base, 5)),
                None,
                Some((head + 20, 4)),
                None,
                Some((head + 12, 4)),
                None
            ]
        );
        assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
        assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
        assert_eq!(io.publish(seen, 1), Err(Error::Device(Fault::Counter)));
        let partial = io.snapshot().unwrap();
        assert_eq!((partial.tx, partial.cursor), (4, 5));
        io.write_output(partial, 0, b"h").unwrap();
        update(&s, |b| {
            assert!(!remote.consume(b, 8));
            assert!(remote.consume(b, 1));
        });
        io.publish(partial, 1).unwrap();
        update(&s, |b| assert_eq!(remote.recv(b).unwrap(), b"bcdefgh"));
        assert_eq!(io.snapshot().unwrap().pending(), 0);
    }
}
#[test]
fn capture_can_lap_the_host_without_input_acknowledgement() {
    let (s, mut c, h, table) = online();
    let remote = table.services[1].up.heap(h, Area::Capture, IPC).unwrap();
    update(&s, |b| {
        remote.set_empty(b, u32::MAX - 10, 11);
        assert!(remote.send(b, b"0123456789abcdefghijklmnop"));
    });
    let mut io = c.mapped(&s, 1, Flow::Input, Storage::Heap).unwrap();
    let seen = io.snapshot().unwrap();
    assert_eq!(seen.pending(), 26);
    assert_eq!(
        io.publish(seen, 0),
        Err(Error::Unsupported(Unsupported::Direction))
    );
    assert!(io.write_output(seen, 0, &[1]).is_err());
    assert!(io.read_input(13, &mut [0]).is_err());
    assert!(io.read_input(0, &mut [0; 14]).is_err());
    let mut data = [0; 13];
    io.read_input(11, &mut data).unwrap();
    assert_eq!(&data, b"defghijklmnop");
    assert_eq!(io.snapshot().unwrap(), seen);
    let trace = s.records();
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
}
#[test]
fn reject_overlapping_or_wrong_backing() {
    let (s, mut c, _, table) = online();
    for i in [0, 2] {
        assert!(c.mapped(&s, i, Flow::Output, Storage::Service).is_err());
    }
    let stream = &table.services[1];
    for base in [stream.up.data, table.services[2].up.data + 15] {
        update(&s, |b| put(b, stream.down.header, base as u32));
        for storage in [Storage::Heap, Storage::Service] {
            assert!(matches!(
                c.mapped(&s, 1, Flow::Output, storage),
                Err(Error::Device(Fault::Region))
            ));
        }
    }
    let (s, mut c) = common::running(&table);
    assert!(c.mapped(&s, 1, Flow::Output, Storage::Heap).is_err());
    assert!(c.sensor(0, 1).is_err());
    let (s, mut c, _) = reserve(5);
    let mut large = duplex("oversize", Kind::Ring, 4097, 1);
    large.up = (0, 0);
    let large = Layout::new(&[large]);
    update(&s, |b| large.publish(b));
    c.handoff(&s, IPC).unwrap();
    assert!(c.mapped(&s, 0, Flow::Input, Storage::Service).is_err());
    assert!(matches!(
        c.mapped(&s, 0, Flow::Output, Storage::Heap),
        Err(Error::Invalid(Invalid::Length))
    ));
    assert!(c.mapped(&s, 0, Flow::Output, Storage::Service).is_ok());
}
#[test]
fn stale_descriptor_or_reboot_never_commits() {
    let (s, mut c, _, table) = online();
    let svc = table.services[1].down;
    let mut io = c.mapped(&s, 1, Flow::Output, Storage::Service).unwrap();
    let seen = io.snapshot().unwrap();
    io.write_output(seen, 0, b"data").unwrap();
    for (field, v) in [(0, u32::MAX), (4, 12), (8, 2)] {
        update(&s, |b| put(b, svc.header + field, v));
        assert_eq!(io.publish(seen, 4), Err(Error::Device(Fault::Region)));
        update(&s, |b| table.publish(b));
    }
    update(&s, |b| put(b, svc.header + 20, 13));
    assert_eq!(io.snapshot(), Err(Error::Device(Fault::Counter)));
    update(&s, |b| svc.set_empty(b, 0, 0));
    update(&s, |b| put(b, svc.header + 12, 14));
    assert_eq!(io.snapshot(), Err(Error::Device(Fault::Counter)));
    update(&s, |b| {
        svc.set_empty(b, 0, 0);
        put(b, 0, 0);
    });
    assert_eq!(io.publish(seen, 4), Err(Error::Device(Fault::Boot)));
    update(&s, |b| assert_eq!(svc.counts(b), (0, 0)));
}
#[test]
fn service_cannot_move_into_a_published_heap() {
    let (s, mut c, h, table) = online();
    update(&s, |b| {
        put(b, table.services[1].up.header, (h.prefix() - IPC) as u32);
    });
    assert_eq!(c.service(1), Err(Error::Device(Fault::Region)));
    assert!(c.mapped(&s, 1, Flow::Input, Storage::Service).is_err());
}

#[test]
fn capture_rejects_a_concurrent_producer_update() {
    use hw::Barrier;
    struct Concurrent<'a> {
        sim: &'a Sim<Model>,
        remote: google_aoc_model::Region,
    }
    impl Barrier for Concurrent<'_> {
        fn fence(&self, f: Fence) {
            if self.sim.records().last().is_some_and(|event|
                matches!(event.record,Record::Dma(d) if d.op==DmaOp::Read && d.offset==IPC+self.remote.data)){
                update(self.sim,|b|assert!(self.remote.send(b,&[9])));
            }
            self.sim.fence(f);
        }
    }
    let (s, mut c, _, table) = online();
    let remote = table.services[1].up;
    update(&s, |b| assert!(remote.send(b, &[3; 13])));
    let barrier = Concurrent { sim: &s, remote };
    let io = c
        .mapped(&barrier, 1, Flow::Input, Storage::Service)
        .unwrap();
    assert_eq!(
        io.read_input(0, &mut [0]),
        Err(Error::Device(Fault::Overwrite))
    );
    assert_eq!(io.snapshot().unwrap().pending(), 14);
}
#[test]
fn identical_heap_and_cursors_never_revive_a_pre_watchdog_snapshot() {
    let (s, mut c, heaps) = reserve(4);
    let raw = image(IPC as u32);
    let image = Image::parse(&raw).unwrap();
    let layout = Layout::new(&[
        duplex("one", Kind::Ring, 16, 1),
        duplex("two", Kind::Ring, 16, 1),
    ]);
    let mut stale = None;
    assert_eq!(c.generation(), 0);
    for generation in 1..=2 {
        s.run(c.stage(&s, &image)).unwrap();
        let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &layout);
        s.run(c.start(&s, &mut manager, &heaps.parameters()))
            .unwrap();
        assert_eq!(c.generation(), generation);
        let mut first = c.mapped(&s, 0, Flow::Output, Storage::Heap).unwrap();
        let current = first.snapshot().unwrap();
        assert_eq!((current.generation, current.channel), (generation, 0));
        if let Some(old) = stale {
            assert_eq!(current, ipc::cyclic::Snapshot { generation, ..old });
            assert_eq!(
                first.write_output(old, 0, b"stale"),
                Err(Error::Device(Fault::Counter))
            );
            assert_eq!(first.publish(old, 5), Err(Error::Device(Fault::Counter)));
            assert_eq!(first.snapshot().unwrap(), current);
            first.write_output(current, 0, b"fresh").unwrap();
            first.publish(current, 5).unwrap();
        } else {
            first.write_output(current, 0, b"stale").unwrap();
            stale = Some(current);
        }
        let mut second = c.mapped(&s, 1, Flow::Output, Storage::Heap).unwrap();
        assert_eq!(
            second.snapshot().unwrap(),
            ipc::cyclic::Snapshot {
                channel: 1,
                ..current
            }
        );
        assert_eq!(
            second.publish(current, 5),
            Err(Error::Device(Fault::Counter))
        );
        c.watchdog(&s);
        s.run(c.stop(&s, &mut manager)).unwrap();
    }
}
