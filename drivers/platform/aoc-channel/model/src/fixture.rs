//! Driver integration fixture for one host channel and one firmware
//! service model. Host packets traverse both production controllers,
//! DMA-backed service queues and the mailbox.
use crate::Model as Firmware;
use aoc_channel::{Channel, Config, Controller, Endpoint, Flow, MAX_PACKET, MAX_PAYLOAD, Slot};
use google_aoc::{Config as Boot, Controller as Aoc, Image, Kind as ServiceKind, Timeouts};
use google_aoc_model::{Layout, Manager, Model, Service, duplex, image, mailbox};
use hw::{Bound, Kind, time::ms};
use ipc::{BusError, Packet};
use probe::{Faulty, Removal};
use sim::{DMA_BASE, Sim};

const IPC: usize = 256;
struct Physical<'a, P, D> {
    s: &'a Sim<Model>,
    port: P,
    service: &'a Service,
    fw: Firmware,
    ep: Endpoint,
    peer: &'a mut D,
    pending: Option<Vec<u8>>,
}
impl<P, D: Packet> Physical<'_, P, D> {
    fn forward(&mut self) -> Result<bool, Kind> {
        if let Some(packet) = &self.pending {
            if !self.peer.try_send(packet).map_err(|e| e.bus_kind())? {
                return Ok(false);
            }
            self.pending = None;
        }
        Ok(true)
    }
}
impl<P: Packet, D: Packet> Packet for Physical<'_, P, D> {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        self.port.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        if !self.forward()? || !self.port.try_send(bytes).map_err(|e| e.bus_kind())? {
            return Ok(false);
        }
        let raw = self
            .s
            .with_bus(|bus| self.service.down.recv(&mut bus.region_mut(DMA_BASE)[IPC..]))
            .ok_or(Kind::Device)?;
        assert_eq!(raw, bytes);
        assert!(self.fw.send(self.ep, &raw)?);
        if let Some((_, _, packet)) = self.fw.sent.pop() {
            self.pending = Some(packet);
            self.forward()?;
        }
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.forward()?;
        let mut buf = [0; MAX_PACKET];
        if let Some((&id, binding)) = self.fw.channels.first_key_value()
            && !binding.blocked
            && let Some(n) = self
                .peer
                .try_recv(&mut buf[..MAX_PAYLOAD])
                .map_err(|e| e.bus_kind())?
        {
            let data = buf.get(..n).ok_or(Kind::Device)?;
            assert!(self.fw.deliver(self.ep, id, false, data));
        }
        if let Some(n) = self.fw.receive(self.ep, &mut buf)? {
            self.s.with_bus(|bus| {
                assert!(
                    self.service
                        .up
                        .send(&mut bus.region_mut(DMA_BASE)[IPC..], &buf[..n])
                );
            });
        }
        self.port.try_recv(dst).map_err(|e| e.bus_kind())
    }
}
/// Convert an integration error to the bus-level classification.
pub fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}

/// Boot one simulated AoC, open one numbered channel and exercise the
/// supplied packet client. The host closure can borrow the same Sim as
/// its HAL. Use an independent Sim and Removal for each fault position.
pub async fn exercise<D: Packet>(
    s: &Sim<Model>,
    plan: &Removal,
    endpoint: Endpoint,
    peer: &mut D,
    run: impl AsyncFnOnce(&mut dyn Packet<Error = aoc_channel::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut once = Some(run);
    boots(
        s,
        plan,
        endpoint,
        core::slice::from_mut(peer),
        async |_, port| (once.take().expect("one host invocation"))(port).await,
    )
    .await
}

/// Exercise a client across a watchdog, complete service teardown and
/// a fresh AoC boot on the same RAM and numbered channel controller.
/// The first call uses `peers[0]` with `fresh = false`. Leave any interrupted
/// exchange or subscription in place. On `fresh = true`, invalidate old
/// service state before starting work with `peers[1]`.
pub async fn restart<D: Packet>(
    s: &Sim<Model>,
    plan: &Removal,
    endpoint: Endpoint,
    peers: &mut [D; 2],
    run: impl AsyncFnMut(bool, &mut dyn Packet<Error = aoc_channel::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    boots(s, plan, endpoint, peers, run).await
}

async fn boots<D: Packet>(
    s: &Sim<Model>,
    plan: &Removal,
    endpoint: Endpoint,
    peers: &mut [D],
    mut run: impl AsyncFnMut(bool, &mut dyn Packet<Error = aoc_channel::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let table = Layout::new(&[duplex(
        endpoint.name(),
        ServiceKind::Queue,
        MAX_PACKET as u32 + 8,
        4,
    )]);
    let limit = Bound::new(ms(5), ms(1));
    let config = Boot {
        timeouts: Timeouts {
            power: limit,
            manager: limit,
            boot: limit,
        },
    };
    let mut aoc =
        Aoc::new(Faulty::new(s.mmio(), plan), s.alloc(16_384, 4096), config).map_err(kind)?;
    let bytes = image(IPC as u32);
    let irq = mailbox();
    let mb = gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
        .map_err(kind)?;
    let mut slots = vec![Slot::<MAX_PAYLOAD>::EMPTY; 4];
    let mut channels =
        [Channel::new(&mut slots, Flow::linux(2).ok_or(Kind::Invalid)?).map_err(kind)?];
    let mut scratch = [0; MAX_PACKET];
    let mut mux = Controller::new(Config::LINUX, &mut scratch, &mut channels).map_err(kind)?;
    let last = peers.len() - 1;
    for (index, peer) in peers.iter_mut().enumerate() {
        let mut manager = Manager::loaded(s, DMA_BASE, IPC, &table);
        aoc.stage(s, &Image::parse(&bytes).map_err(kind)?)
            .await
            .map_err(kind)?;
        aoc.start(s, &mut manager, &[]).await.map_err(kind)?;
        mux.start(s).map_err(kind)?;
        {
            let port = aoc.open(0, &mb, 1, s).map_err(kind)?;
            let mut phy = Physical {
                s,
                port,
                service: &table.services[0],
                fw: Firmware::default(),
                ep: endpoint,
                peer,
                pending: None,
            };
            let id = mux.open(&mut phy, s, endpoint, 0).await.map_err(kind)?;
            let mut port = mux.port(&mut phy, s, id).map_err(kind)?;
            assert_eq!(port.generation(), Some(index as u64 + 1));
            run(index != 0, &mut port).await?;
            if index == last {
                mux.close(&mut phy, s, id).await.map_err(kind)?;
                assert!(phy.fw.channels.is_empty());
            }
        }
        if index == last {
            mux.stop(s).map_err(kind)?;
        } else {
            aoc.watchdog(s);
            assert!(aoc.service(0).is_err());
        }
        aoc.stop(s, &mut manager).await.map_err(kind)?;
        if index != last {
            mux.after_reset(s);
        }
    }
    Ok(())
}

/// Sweep a complete boot, service exchange and shutdown across each
/// mailbox and power-request register boundary. All healthy accesses
/// are checked for DMA synchronization and publication ordering.
pub fn sweep(run: &impl AsyncFn(&Sim<Model>, &Removal) -> Result<(), Kind>) -> u64 {
    use google_aoc::regs::REQUEST;
    let session = |plan: &Removal| {
        let s = Sim::new(Model::default(), DMA_BASE);
        let result = s
            .run_within(ms(500), run(&s, plan))
            .expect("AoC client timed out");
        (s, result)
    };
    let plan = Removal::after(u64::MAX);
    let (s, result) = session(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(probe::audit::fences(&trace, REQUEST).count(), 0);
    assert_eq!(probe::audit::sync(&trace, REQUEST).count(), 0);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match session(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
    plan.accesses()
}
