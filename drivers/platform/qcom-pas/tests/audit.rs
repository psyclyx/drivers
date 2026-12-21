//! Real SCM conduit and shared-memory IRQ paths, each with removal.
use hw::{Barrier, DmaBuffer, Hal, Kind, time::ms};
use mdt::Segment;
use probe::{Faulty, Removal, audit};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, Route, regs::IPCC};
use qcom_pas::{Buffers, Config, Controller, Lines, Outcome, Ports, Signals, Smp2p, Stop};
use qcom_pas_model::{Firmware, Model as Monitor, Power};
use qcom_scm::{Config as ScmConfig, Controller as Scm, wire::EXT_BYTES};
use qcom_scm_model::{CONDUIT, Conduit, Model};
use qcom_smem::{Config as MemoryConfig, Controller as Smem, Target};
use qcom_smp2p::{Config as Pair, Controller as Endpoint, Edges, Entry, Name};
use qcom_smp2p_model::{Model as Transport, Peer, firmware};
use scm::service::Pas;
use sim::{DMA_BASE, Sim};
fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn secure(removal: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mmio = Faulty::new(s.mmio(), removal);
    let r = s
        .run_within(ms(100), async {
            let mut secure = Scm::new(
                Conduit::new(&s, mmio),
                s.alloc(EXT_BYTES, 64),
                ScmConfig::probe(2),
            );
            secure.start(&s).map_err(kind)?;
            let cfg = Config {
                vm: Some(9),
                ..Config::firmware(Pas(77))
            };
            let fw = Firmware::new(0, true, b"secure", 32);
            let image = s.alloc(4096, 4096);
            let mut scratch = [Segment::EMPTY];
            let plan = fw.plan(image.bus_addr().0, &mut scratch);
            let mut controller = Controller::new(
                Buffers {
                    image,
                    metadata: s.alloc(4096, 4096),
                    assignment: Some(s.alloc(192, 64)),
                    extra: &mut [],
                },
                cfg,
            )
            .unwrap();
            let mut ports = Ports {
                secure: &mut secure,
                power: &mut Power::default(),
                sideband: &mut Signals::default(),
            };
            assert!(controller.supported(ports.secure, &s).await.map_err(kind)?);
            controller.boot(&mut ports, &s, plan).await.map_err(kind)?;
            controller
                .shutdown(&mut ports, &s, Stop::Immediate)
                .await
                .map_err(kind)?;
            secure.stop(&s).map_err(kind)?;
            Ok(())
        })
        .expect("SCM hung");
    (s, r)
}
/// Remote processor raises the stop ack when it sees the control edge.
struct Responder<'a, T> {
    port: T,
    peer: Peer,
    s: &'a Sim<Transport>,
}
impl<T: ipc::Signals> ipc::Signals for Responder<'_, T> {
    type Error = T::Error;
    async fn take<H: Hal + ?Sized>(&mut self, h: &H) -> Result<u32, Self::Error> {
        self.port.take(h).await
    }
    fn update<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        mask: u32,
        value: u32,
    ) -> Result<u32, Self::Error> {
        let current = self.port.update(b, mask, value)?;
        assert_eq!(current & 0x10, 0x10);
        if current & 4 != 0 {
            self.peer.set("status", 7);
            self.s.with_bus(|bus| self.peer.publish(bus));
        }
        Ok(current)
    }
}
fn signaling(removal: &Removal) -> (Sim<Transport>, Result<(), Kind>) {
    let s = Sim::new(Transport::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), removal);
    let r = s
        .run_within(ms(1000), async {
            let mut memory = Smem::new(&m, s.alloc(16384, 4096), MemoryConfig::APPS).unwrap();
            s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2], 512));
            memory.start(&s).await.map_err(kind)?;
            let route = Route::new(3, 2);
            let mut ipc = Ipcc::new(&m, Protocol::MPROC).unwrap();
            ipc.start(&s).map_err(kind)?;
            ipc.enable(route, true).map_err(kind)?;
            let mut endpoint =
                Endpoint::new(ipc.doorbell(route).unwrap(), Pair::new(0, 2, 40, 41)).unwrap();
            let lines = Lines {
                ready: 1,
                handover: 2,
                stop_ack: 4,
                ..Lines::default()
            };
            let input = endpoint
                .watch(
                    Name::new(b"status").unwrap(),
                    Edges {
                        rising: lines.mask(),
                        falling: 0,
                        enabled: lines.mask(),
                    },
                )
                .unwrap();
            endpoint
                .start(&s, &mut memory, &[Entry::new(b"control", 0x10).unwrap()])
                .await
                .map_err(kind)?;
            let remote = memory
                .ensure(&s, Target::Remote(2), 40, 340)
                .await
                .map_err(kind)?;
            let mut peer = Peer::new(remote, 2, 0);
            peer.set("status", 3);
            s.with_device(|model, cx| {
                peer.publish(cx.bus());
                model.raise(route);
            });
            assert_eq!(
                ipc.irq_handle().unwrap().take_irq().map_err(kind)?,
                Some(route)
            );
            let output = endpoint.items().0.unwrap();
            let port = endpoint.port(&mut memory, input, 0).unwrap();
            let responder = Responder { port, peer, s: &s };
            let mut link = Smp2p::new(responder, lines, 4);
            let cfg = Config::processor(Pas(77));
            let fw = Firmware::new(0, true, b"processor", 16);
            let image = s.alloc(4096, 4096);
            let mut scratch = [Segment::EMPTY];
            let plan = fw.plan(image.bus_addr().0, &mut scratch);
            let mut c = Controller::new(
                Buffers {
                    image,
                    metadata: s.alloc(4096, 4096),
                    assignment: None,
                    extra: &mut [],
                },
                cfg,
            )
            .unwrap();
            let mut ports = Ports {
                secure: &mut Monitor::new(&s, cfg.pas, plan),
                power: &mut Power::default(),
                sideband: &mut link,
            };
            c.boot(&mut ports, &s, plan).await.map_err(kind)?;
            assert!(c.signals().contains(Signals::READY | Signals::HANDOVER));
            ports.sideband.latch(Signals::SHUTDOWN_ACK);
            assert_eq!(
                c.poll(&mut ports, &s).await.map_err(kind)?,
                Signals::SHUTDOWN_ACK
            );
            let outcome = c
                .shutdown(&mut ports, &s, Stop::Graceful)
                .await
                .map_err(kind)?;
            assert_eq!(outcome, Outcome::Acknowledged);
            assert_eq!(s.with_bus(|b| Peer::output(b, output, 0)), 0x10);
            endpoint.stop(&s, memory.memory().unwrap()).map_err(kind)?;
            ipc.stop(&s).map_err(kind)?;
            Ok(())
        })
        .expect("SMP2P hung");
    (s, r)
}
fn sweep<D: sim::Device>(
    name: &str,
    run: impl Fn(&Removal) -> (Sim<D>, Result<(), Kind>),
    map: hw::RegMap,
) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, map).count(), 0);
    assert_eq!(audit::sync(&records, map).count(), 0);
    assert!(plan.accesses() > 10);
    println!("{name} {} accesses", plan.accesses());
    for i in 0..=plan.accesses() {
        let fault = Removal::after(i);
        match run(&fault).1 {
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {i}"),
        }
    }
}
#[test]
fn audit_and_removal() {
    sweep("SCM", secure, CONDUIT);
    sweep("IMEM", records, qcom_pas::imem::IMEM);
    sweep("SMP2P", signaling, IPCC);
}

fn records(removal: &Removal) -> (Sim<qcom_pas_model::imem::Model>, Result<(), Kind>) {
    use qcom_pas::imem::{BYTES, Name, Table};
    let s = Sim::new(qcom_pas_model::imem::Model::new(2), DMA_BASE);
    let m = Faulty::new(s.mmio(), removal);
    let r = s
        .run_within(ms(100), async {
            let mut table = Table::new(m, 2 * BYTES).unwrap();
            table.start(&s).map_err(kind)?;
            let cfg = Config::firmware(Pas(77));
            let fw = Firmware::new(0, true, b"processor", 32);
            let image = s.alloc(4096, 4096);
            let mut scratch = [Segment::EMPTY];
            let plan = fw.plan(image.bus_addr().0, &mut scratch);
            let mut c = Controller::new(
                Buffers {
                    image,
                    metadata: s.alloc(4096, 4096),
                    assignment: None,
                    extra: &mut [],
                },
                cfg,
            )
            .unwrap();
            c.publish_record(&s, &mut table, Name::new(b"consumer").unwrap(), plan)
                .map_err(kind)?;
            let mut ports = Ports {
                secure: &mut Monitor::new(&s, cfg.pas, plan),
                power: &mut Power::default(),
                sideband: &mut Signals::default(),
            };
            c.boot(&mut ports, &s, plan).await.map_err(kind)?;
            c.shutdown(&mut ports, &s, Stop::Immediate)
                .await
                .map_err(kind)?;
            c.clear_record(&s, &mut table).map_err(kind)?;
            assert!(c.into_buffers().is_ok());
            Ok(())
        })
        .expect("IMEM hung");
    (s, r)
}
