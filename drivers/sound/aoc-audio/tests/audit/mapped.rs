//! Run mapped playback, AAudio capture and decoder offload through
//! the production queue, ring, heap and mailbox paths.
use super::{Echo, IPC, common, map, sweep};
use aoc_audio::{
    Capture, Path, Playback, Service,
    command::output as o,
    mapped::{AAUDIO_CAPTURE, AAUDIO_PLAYBACK, OFFLOAD},
    wire::{Codec, Decoder, Mode},
};
use aoc_audio_model::{Model as Firmware, ModelConfig};
use google_aoc::{
    Config, Controller, Kind,
    control::{Client, Completion, Config as Control, Slot},
    heap::{Area, PAGE, Sizes},
    mapped::Storage,
};
use google_aoc_model::{Layout, Model, duplex, mailbox};
use hw::time::ms;
use ipc::cyclic::Flow;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum Route {
    Playback,
    Capture,
    Decoder,
}
fn run(plan: &Removal, route: Route) -> (Sim<Model>, Result<(), hw::Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let irq = mailbox();
    let capture = route == Route::Capture;
    let decoder = route == Route::Decoder;
    let (name, flow, storage, service) = match route {
        Route::Playback => (
            AAUDIO_PLAYBACK,
            Flow::Output,
            Storage::Heap,
            Service::Output,
        ),
        Route::Capture => (AAUDIO_CAPTURE, Flow::Input, Storage::Heap, Service::Input),
        Route::Decoder => (OFFLOAD, Flow::Output, Storage::Service, Service::Output),
    };
    let table = Layout::new(&[
        duplex(service.name(), Kind::Queue, 128, 2),
        duplex(name, Kind::Ring, 40, 1),
        duplex("control", Kind::Queue, 40, 2),
    ]);
    let mut fw = Firmware::new(ModelConfig::new(service));
    let r = s
        .run_within(ms(500), async {
            let mut aoc = Controller::new(
                Faulty::new(s.mmio(), plan),
                s.alloc(4 * 4096, 4096),
                Config::LINUX,
            )
            .map_err(map)?;
            let heaps = aoc
                .reserve_heaps(
                    0x6000_0000,
                    Sizes {
                        sensor: PAGE,
                        playback: PAGE,
                        capture: PAGE,
                    },
                )
                .map_err(map)?;
            let service_ring = &table.services[1];
            let remote = match route {
                Route::Playback => service_ring.down.heap(heaps, Area::Playback, IPC).unwrap(),
                Route::Capture => service_ring.up.heap(heaps, Area::Capture, IPC).unwrap(),
                Route::Decoder => service_ring.down,
            };
            s.with_bus(|bus| {
                let mem = &mut bus.region_mut(DMA_BASE)[IPC..];
                table.publish(mem);
                remote.set_empty(mem, u32::MAX - 12, 32);
            });
            aoc.handoff(&s, IPC).map_err(map)?;
            let mb =
                gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
                    .map_err(map)?;
            let port_id = aoc.find(name.as_bytes()).map_err(map)?.index;
            let mut slots = [Slot::EMPTY];
            let mut client = Client::new(
                &mut aoc,
                &mut slots,
                Control {
                    alignment: PAGE,
                    ..Control::LINUX
                },
            )
            .map_err(map)?;
            let mut peer = google_aoc_model::control::Model::default();
            let mut tick = || {
                s.with_bus(|bus| {
                    assert!(peer.tick(&mut bus.region_mut(DMA_BASE)[IPC..], &table.services[2]));
                });
            };
            // The synthetic decoder ring is a 40-byte service payload.
            // Only the dedicated heaps are page backed in this fixture.
            let allocation = if decoder {
                None
            } else {
                client
                    .begin_audio(&mut aoc, &s, port_id, flow, storage)
                    .map_err(map)?;
                let mut control = aoc.open(2, &mb, 3, &s).map_err(map)?;
                assert_eq!(client.step(&mut control).map_err(map)?, None);
                tick();
                let Completion::Mapped(a) = client.finish(&mut control).await.map_err(map)? else {
                    panic!()
                };
                assert_eq!(a.region().size, PAGE);
                Some(a)
            };
            let mut link = common::link(service);
            let mut buf = [0; 128];
            let mut config = common::PCM;
            if decoder {
                config.entry.mode = Mode::Offload;
                config.decoder = Some(Decoder {
                    codec: Codec::Pcm,
                    options: [0; 14],
                    gapless: false,
                });
            }
            let mut playback = Playback::new(config).map_err(map)?;
            let mut record = Capture::new(common::MIC).map_err(map)?;
            if !capture {
                let mut port = aoc.open(port_id, &mb, 2, &s).map_err(map)?;
                assert_eq!(port.reset_write_pointer().map_err(map)?, 8);
            }
            {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut echo = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    audio: &mut fw,
                };
                let mut c = link.bind(&mut echo, &mut buf).map_err(map)?;
                if capture {
                    record.prepare(&mut c, &s).await.map_err(map)?;
                } else {
                    playback.prepare(&mut c, &s).await.map_err(map)?;
                    let cmd = if decoder {
                        o::DECODE_FLUSH_RB
                    } else {
                        o::EP_SETUP2
                    };
                    assert_eq!(fw.history.last().unwrap().cmd, cmd);
                    s.with_bus(|bus| {
                        assert!(remote.consume(&mut bus.region_mut(DMA_BASE)[IPC..], 8));
                    });
                }
            }
            let mut tracker = {
                let mut ring = match allocation {
                    Some(a) => client.ring(&mut aoc, &s, a),
                    None => aoc.mapped(&s, port_id, flow, storage),
                }
                .map_err(map)?;
                if capture {
                    record
                        .mapped(Path::Mmap, 2, common::BUFFER, &ring)
                        .map_err(map)?
                } else {
                    let mut output = playback.mapped(&ring).map_err(map)?;
                    let first = output.observe(&ring).map_err(map)?;
                    let n = if decoder { 32 } else { 40 };
                    assert_eq!(first.bytes(), n);
                    assert_eq!(first.offset(), 0);
                    ring.write_output(first.snapshot(), 0, &[0x41; 40][..n as usize])
                        .map_err(map)?;
                    output.complete(&mut ring, first).map_err(map)?;
                    output
                }
            };
            {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut echo = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    audio: &mut fw,
                };
                let mut c = link.bind(&mut echo, &mut buf).map_err(map)?;
                if capture {
                    record.start(&mut c, &s, Path::Mmap).await.map_err(map)?;
                } else {
                    playback.start(&mut c, &s).await.map_err(map)?;
                }
            }
            if decoder {
                let req = fw.history.iter().find(|v| v.cmd == o::DECODER_CFG).unwrap();
                assert_eq!(req.body[35], 1);
                fw.frames = 77;
                fw.samples = 71;
            }
            let media_trace = s.records().len();
            let controls = irq.records().len();
            let mut ring = match allocation {
                Some(a) => client.ring(&mut aoc, &s, a),
                None => aoc.mapped(&s, port_id, flow, storage),
            }
            .map_err(map)?;
            if capture {
                let data: [u8; 52] = core::array::from_fn(|i| i as u8);
                s.with_bus(|bus| assert!(remote.send(&mut bus.region_mut(DMA_BASE)[IPC..], &data)));
                let window = tracker.observe(&ring).map_err(map)?;
                assert_eq!(window.progress().periods, 6);
                assert_eq!(window.lost(), 12);
                assert_eq!(window.offset(), 4);
                assert_eq!(window.split(), (36, 4));
                let mut bytes = [0; 40];
                ring.read_input(window.offset(), &mut bytes).map_err(map)?;
                tracker.complete(&mut ring, window).map_err(map)?;
                assert_eq!(&bytes, &data[12..]);
            } else {
                s.with_bus(|bus| assert!(remote.consume(&mut bus.region_mut(DMA_BASE)[IPC..], 16)));
                let window = tracker.observe(&ring).map_err(map)?;
                assert_eq!(window.progress().periods, 2);
                let n = if decoder { 24 } else { 16 };
                assert_eq!(window.bytes(), n);
                ring.write_output(window.snapshot(), 0, &[0x42; 24][..n as usize])
                    .map_err(map)?;
                tracker.complete(&mut ring, window).map_err(map)?;
                s.with_bus(|bus| {
                    let data = remote.recv(&mut bus.region_mut(DMA_BASE)[IPC..]).unwrap();
                    let (a, b) = data.split_at(40 - n as usize);
                    assert!(a.iter().all(|&v| v == 0x41));
                    assert!(b.iter().all(|&v| v == 0x42));
                    assert_eq!(data.len(), 40);
                });
            }
            assert!(s.records().len() > media_trace);
            assert_eq!(irq.records().len(), controls);
            let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
            let mut echo = Echo {
                s: &s,
                port,
                service: &table.services[0],
                audio: &mut fw,
            };
            let mut c = link.bind(&mut echo, &mut buf).map_err(map)?;
            if capture {
                record.close(&mut c, &s).await.map_err(map)?;
                assert_eq!(fw.taps, 0);
            } else {
                if decoder {
                    let result = playback.counters(&mut c, &s).await.map_err(map)?;
                    assert_eq!((result.decoded, result.samples), (77, 71));
                }
                playback.close(&mut c, &s).await.map_err(map)?;
                assert_eq!(fw.sources, 0);
            }
            if let Some(a) = allocation {
                client.begin_unmap(a).map_err(map)?;
                let mut control = aoc.open(2, &mb, 3, &s).map_err(map)?;
                assert_eq!(client.step(&mut control).map_err(map)?, None);
                tick();
                assert_eq!(
                    client.finish(&mut control).await.map_err(map)?,
                    Completion::Released(a)
                );
                assert_eq!(peer.regions, []);
            }
            Ok(())
        })
        .expect("hung");
    if r.is_ok() {
        let trace = irq.records();
        let regs = gs_mailbox::regs::MBOX;
        assert_eq!(audit::fences(&trace, regs).count(), 0);
        assert_eq!(audit::sync(&trace, regs).count(), 0);
    }
    (s, r)
}

#[test]
fn aaudio_playback() {
    sweep(16, |p| run(p, Route::Playback));
}
#[test]
fn aaudio_capture() {
    sweep(22, |p| run(p, Route::Capture));
}
#[test]
fn mapped_decoder() {
    sweep(12, |p| run(p, Route::Decoder));
}
