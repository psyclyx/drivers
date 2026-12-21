//! Real AoC queue and ring paths through a fault-injected controller
//! and mailbox. Firmware sees the remote DMA view of each service.
mod common;
#[path = "audit/hac.rs"]
mod hac;
#[path = "audit/mapped.rs"]
mod mapped;
#[path = "audit/watchdog.rs"]
mod watchdog;
use aoc_audio::{
    Playback, Service,
    detector::{Detector, Engine},
    event::{Component, Event},
    mixer::{Gate, SourceGain},
    processing::{Span, Transfer, Window},
};
use aoc_audio_model::{Model as Firmware, ModelConfig};
use google_aoc::{Config, Controller, Image, Kind, Timeouts, regs::REQUEST};
use google_aoc_model::{Layout, Manager, Model, duplex, image, mailbox};
use hw::{Bound, DmaBuffer, time::ms};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
const IPC: usize = 256;

struct Echo<'a, P> {
    s: &'a Sim<Model>,
    port: P,
    service: &'a google_aoc_model::Service,
    audio: &'a mut Firmware,
}
impl<P: Packet> Packet for Echo<'_, P> {
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        self.port.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, P::Error> {
        if !self.port.try_send(bytes)? {
            return Ok(false);
        }
        self.s.with_bus(|bus| {
            let mem = &mut bus.region_mut(DMA_BASE)[IPC..];
            let raw = self.service.down.recv(mem).unwrap();
            assert_eq!(raw, bytes);
            assert!(self.audio.send_on(bus, &raw).unwrap());
            let mut buf = [0; 512];
            while let Some(n) = self.audio.try_recv(&mut buf).unwrap() {
                assert!(
                    self.service
                        .up
                        .send(&mut bus.region_mut(DMA_BASE)[IPC..], &buf[..n])
                );
            }
        });
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, P::Error> {
        self.port.try_recv(bytes)
    }
}
fn map<V: hw::error::Vocabulary>(e: hw::Error<V>) -> hw::Kind {
    e.kind()
}
fn run(plan: &Removal) -> (Sim<Model>, Result<(), hw::Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let irq = mailbox();
    let mut stream = duplex("pcm", Kind::Ring, 32, 1);
    stream.push = true;
    let table = Layout::new(&[
        duplex(Service::Output.name(), Kind::Queue, 520, 2),
        stream,
        duplex(Service::Input.name(), Kind::Queue, 104, 2),
    ]);
    let mut fw = Firmware::new(ModelConfig::new(Service::Output));
    let r = s
        .run_within(ms(500), async {
            let limit = Bound::new(ms(5), ms(1));
            let config = Config {
                timeouts: Timeouts {
                    power: limit,
                    manager: limit,
                    boot: limit,
                },
            };
            let mut aoc = Controller::new(m, s.alloc(4096, 4096), config).map_err(map)?;
            let bytes = image(IPC as u32);
            let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
            aoc.stage(&s, &Image::parse(&bytes).map_err(map)?)
                .await
                .map_err(map)?;
            aoc.start(&s, &mut manager, &[]).await.map_err(map)?;
            let mb =
                gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
                    .map_err(map)?;
            let mut link = common::link(Service::Output);
            let mut buf = [0; 512];
            let mut pb = Playback::new(common::PCM).map_err(map)?;
            let mut data = pb.data(32).map_err(map)?;
            {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut q = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    audio: &mut fw,
                };
                let mut c = link.bind(&mut q, &mut buf).map_err(map)?;
                let source = Component {
                    block: 3,
                    component: 2,
                };
                let mut window = Window::new(s.alloc(256, 64));
                window.local().map_err(map)?.write_bytes(0, &[1, 2, 3, 4]);
                let send = Span {
                    offset: 3,
                    start: 0,
                    bytes: 4,
                };
                let receive = Span { start: 128, ..send };
                window
                    .transfer(&mut c, &s, source, Transfer::Exchange { send, receive })
                    .await
                    .map_err(map)?;
                let mut reply = [0; 4];
                window.local().map_err(map)?.read_bytes(128, &mut reply);
                assert_eq!(reply, [1, 2, 3, 4]);
                c.monitor(&s, true).await.map_err(map)?;
                assert_eq!(c.levels(&s, source).await.map_err(map)?.values().len(), 0);
                c.monitor(&s, false).await.map_err(map)?;
                pb.prepare(&mut c, &s).await.map_err(map)?;
                pb.bind(&mut c, &s, 2, true).await.map_err(map)?;
                pb.start(&mut c, &s).await.map_err(map)?;
            }
            {
                let mut ring = aoc.open(1, &mb, 2, &s).map_err(map)?;
                data.reset(&mut ring).map_err(map)?;
                for n in 1..=3 {
                    let b = [n; 24];
                    assert_eq!(data.write(&mut ring, &b).map_err(map)?, 24);
                    s.with_bus(|bus| {
                        assert_eq!(
                            table.services[1]
                                .down
                                .recv(&mut bus.region_mut(DMA_BASE)[IPC..])
                                .unwrap(),
                            b
                        );
                    });
                    assert_eq!(data.progress(&mut ring).map_err(map)?.periods, 3);
                }
            }
            {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut q = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    audio: &mut fw,
                };
                let mut c = link.bind(&mut q, &mut buf).map_err(map)?;
                pb.close(&mut c, &s).await.map_err(map)?;
                c.gate(&s, Gate::SpeakerAec, true).await.map_err(map)?;
                c.gate(&s, Gate::SpeakerAec, false).await.map_err(map)?;
                assert!(!fw.paths.enabled(Gate::SpeakerAec));
                assert_eq!(fw.sources, 0);
                assert_eq!(fw.sinks, [0; 5]);
            }
            {
                let port = aoc.open(2, &mb, 3, &s).map_err(map)?;
                let mut recognition = Firmware::new(ModelConfig::new(Service::Input));
                recognition.recognition.early = Some([0x23; 32]);
                let mut q = Echo {
                    s: &s,
                    port,
                    service: &table.services[2],
                    audio: &mut recognition,
                };
                let mut input = common::link(Service::Input);
                let mut received = None;
                let mut sink = |bytes: &[u8]| {
                    if let Event::Detection(v) = Event::parse(Service::Input, bytes).unwrap() {
                        received = Some(v);
                    }
                };
                let mut c = input.listen(&mut q, &mut buf, &mut sink).map_err(map)?;
                c.set_source_gain(&s, SourceGain::ChrePdm, -56)
                    .await
                    .map_err(map)?;
                c.chre_aec_timeout(&s, 250).await.map_err(map)?;
                let mut detector = Detector::new(Engine::Hotword);
                detector.write(&mut c, &s, 0).await.map_err(map)?;
                detector.load(&mut c, &s).await.map_err(map)?;
                detector.start(&mut c, &s).await.map_err(map)?;
                detector.close(&mut c, &s).await.map_err(map)?;
                assert_eq!(received.unwrap().payload, [0x23; 32]);
                assert_eq!(recognition.paths.gain[0], -56);
                assert_eq!(recognition.paths.timeout_ms, 250);
            }
            aoc.stop(&s, &mut manager).await.map_err(map)?;
            Ok(())
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    sweep(56, run);
}
fn sweep(expected: u64, run: impl Fn(&Removal) -> (Sim<Model>, Result<(), hw::Kind>)) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).next(), None);
    assert_eq!(plan.accesses(), expected);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}
