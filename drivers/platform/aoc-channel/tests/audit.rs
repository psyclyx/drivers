//! End-to-end paired AoC service queues, real mailbox and DMA ownership.
use aoc_channel::{
    Channel, Config as Policy, Controller as Mux, Endpoint, Flow, Lane, MAX_PACKET, Service, Slot,
    Step,
};
use aoc_channel_model::{Model as Firmware, ModelConfig};
const ENDPOINT: Endpoint = Endpoint {
    service: Service::Chre,
    lane: Lane::Wake,
};
use google_aoc::{Config, Controller, Image, Kind, Timeouts, regs::REQUEST};
use google_aoc_model::{Layout, Manager, Model, duplex, image, mailbox};

use hw::{Bound, time::ms};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

const IPC: usize = 256;

struct Echo<'a, P> {
    s: &'a Sim<Model>,
    port: P,
    service: &'a google_aoc_model::Service,
    firmware: &'a mut Firmware,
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
            assert!(self.firmware.send(ENDPOINT, &raw).unwrap());
            let mut buf = [0; 64];
            while let Some(n) = self.firmware.receive(ENDPOINT, &mut buf).unwrap() {
                assert!(self.service.up.send(mem, &buf[..n]));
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

    let quiet = ENDPOINT.sibling();
    let table = Layout::new(&[
        duplex(ENDPOINT.name(), Kind::Queue, 72, 4),
        duplex(quiet.name(), Kind::Queue, 72, 4),
    ]);
    let mut fw = Firmware::new(ModelConfig {
        echo: true,
        busy: 0,
    });
    let result = s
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

            let mut slots = [Slot::<60>::EMPTY; 4];
            let mut channels = [Channel::new(&mut slots, Flow::linux(1).unwrap()).map_err(map)?];
            let mut packet = [0; MAX_PACKET];
            let mut c = Mux::new(Policy::LINUX, &mut packet, &mut channels).map_err(map)?;
            c.start(&s).map_err(map)?;
            let id = {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut queue = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    firmware: &mut fw,
                };
                let id = c.open(&mut queue, &s, ENDPOINT, 0).await.map_err(map)?;
                let mut port = c.port(&mut queue, &s, id).map_err(map)?;
                if !port.try_send(b"sample").map_err(map)? {
                    return Err(hw::Kind::Device);
                }
                let mut dst = [0; 12];
                if port.try_recv(&mut dst).map_err(map)? != Some(6) {
                    return Err(hw::Kind::Device);
                }
                assert_eq!(&dst[..6], b"sample");
                id
            };
            assert!(fw.deliver(quiet, id, false, b"async"));
            s.with_bus(|bus| {
                let mut buf = [0; 64];
                let n = fw.receive(quiet, &mut buf).unwrap().unwrap();
                assert!(
                    table.services[1]
                        .up
                        .send(&mut bus.region_mut(DMA_BASE)[IPC..], &buf[..n])
                );
            });
            {
                let mut queue = aoc.open(1, &mb, 2, &s).map_err(map)?;
                let Step::Received(info) = c.pump(&mut queue, &s, quiet).map_err(map)? else {
                    return Err(hw::Kind::Device);
                };
                assert!(!info.wakes());
                assert_eq!(c.take_wakes(), 1);
            }
            {
                let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                let mut queue = Echo {
                    s: &s,
                    port,
                    service: &table.services[0],
                    firmware: &mut fw,
                };
                let mut dst = [0; 5];
                let mut port = c.port(&mut queue, &s, id).map_err(map)?;
                assert_eq!(port.try_recv(&mut dst).map_err(map)?, Some(5));
                assert_eq!(&dst, b"async");
                c.close(&mut queue, &s, id).await.map_err(map)?;
            }
            assert_eq!(fw.channels.len(), 0);
            c.stop(&s).map_err(map)?;
            aoc.stop(&s, &mut manager).await.map_err(map)?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(audit::sync(&trace, REQUEST).count(), 0);
    assert!(plan.accesses() > 12);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "k={k}"),
        }
    }
}
