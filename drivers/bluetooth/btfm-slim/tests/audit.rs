//! Verify the codec's cancellation boundaries through NGD and BAM.
//! The SLIMbus messages use the two SPS DMA pipes. The radio's audio
//! samples themselves travel on the configured DSP data slots.
mod common;
#[path = "audit/descriptors.rs"]
mod descriptors;
#[path = "common/sps.rs"]
mod sps;

use btfm_slim::{Controller, Invalid, State, Variant, regs::ENABLE};
use common::{FM, RX, TX, config, ifd, pgd};
use dma::bam::{Descriptor, Pipe};
use hw::{BusAddr, DmaBuffer, Mmio, time::us};
use qcom_bam_model::Fault;
use sim::Sim;
use slim_ngd::{State as BusState, Suspend};
use slim_ngd_model::{ModelConfig, Service, Stack};

const BASE: BusAddr = BusAddr(0xa_0010_0000);
const VARIANT: Variant = Variant::Cherokee3;

fn ready(s: &Sim<Stack>, host: &mut sps::Host<'_, impl Mmio>, peer: &mut Service) -> Controller {
    let mut c = Controller::new(config(VARIANT)).unwrap();
    s.run(host.start(peer, s)).unwrap();
    s.run(c.start(host, s)).unwrap();
    assert!(peer.active && host.power().active());
    c
}

fn idle(s: &Sim<Stack>) {
    s.with_device(|stack, _| {
        let bus = &stack.bam.target.bus;
        assert_eq!(bus.used(), 0);
        let device = bus.device(ifd()).unwrap();
        for params in [FM, RX, TX] {
            for &p in VARIANT.ports(params.dai) {
                assert_eq!(bus.port(pgd(), p as u8), None);
                let register = p.setup(params).enable.offset;
                assert_eq!(
                    device.values.get(&register).copied().unwrap_or_default() & ENABLE,
                    0
                );
            }
        }
    });
}

fn finish(s: &Sim<Stack>, mut host: sps::Host<'_, impl Mmio>, peer: &mut Service, cancel: bool) {
    idle(s);
    if cancel {
        let rx = ModelConfig::default().pipes.unwrap().rx;
        s.with_device(|m, _| m.bam.inject(Fault::Reset(rx)));
        let before = peer.calls.len();
        assert!(s.run_within(us(5), host.stop(peer, s)).is_none());
        assert_eq!(host.state(), BusState::Stopping);
        assert!(host.power().active() && peer.active);
        assert_eq!(peer.calls.len(), before);
        s.with_device(|m, _| {
            assert!(!m.bam.target.running());
            m.bam.release();
        });
    }
    s.run(host.stop(peer, s)).unwrap();
    assert_eq!(host.state(), BusState::Stopped);
    assert!(!host.power().active() && !peer.active);
    let (_, queues, _) = host.into_parts();
    let (engine, tx, rx) = queues.into_buffers();
    assert_eq!(engine.state(), qcom_bam::State::Stopped);
    for pipe in Pipe::BOTH {
        assert_eq!(engine.cursor(pipe).pending(), 0);
    }
    let fifos = engine.into_buffers();
    assert!(
        fifos
            .iter()
            .all(|b| b.shadow.iter().all(|d| *d == Descriptor::EMPTY))
    );
    let count = s.with_device(|m, _| m.bam.processed);
    let history = s.records();
    sps::check(&history);
    let payloads = [tx.bus_addr(), rx.unwrap().bus_addr()];
    let total: usize = fifos
        .iter()
        .zip(payloads)
        .enumerate()
        .map(|(i, (fifo, addr))| {
            descriptors::check(&history, Pipe::BOTH[i], fifo.dma.bus_addr(), addr)
        })
        .sum();
    assert_eq!(total, count);
}

#[test]
fn cancelled_before_consume_and_after_connect() {
    let pair = ModelConfig::default().pipes.unwrap();
    for held in [pair.tx, pair.rx] {
        let s = sps::world(BASE);
        let mmio = s.mmio();
        let mut rings = sps::RINGS;
        let mut host = sps::satellite(&s, &mmio, &mut rings, 36);
        let mut peer = Service::default();
        let mut c = ready(&s, &mut host, &mut peer);
        let before = s.with_device(|m, _| {
            m.bam.inject(Fault::Stall(held));
            m.bam.target.sent.len()
        });
        assert!(s.run_within(us(5), c.open(&mut host, &s, FM)).is_none());
        assert_eq!(c.pending(), Some(FM.dai));
        assert!(host.pending());
        assert_eq!(
            s.run(c.open(&mut host, &s, RX)),
            Err(Invalid::Pending.into())
        );
        assert!(
            s.run(host.suspend(&mut peer, &s, Suspend::Runtime))
                .is_err()
        );
        let sent = s.with_device(|m, _| {
            let remote = &m.bam.target;
            assert_eq!(remote.bus.port(pgd(), 5).is_some(), held == pair.rx);
            remote.sent.len()
        });
        if held == pair.tx {
            assert_eq!(sent, before);
            assert!(host.discard_reply().is_err());
        } else {
            assert!(sent > before);
        }
        assert!(s.run_within(us(5), host.drain(&s)).is_none());
        s.with_device(|m, _| {
            assert_eq!(m.bam.target.sent.len(), sent);
            m.bam.release();
        });
        assert_eq!(s.run(host.drain(&s)).unwrap().is_some(), held == pair.rx);
        assert!(!host.pending());
        assert_eq!(
            s.with_device(|m, _| m.bam.target.sent.len()),
            sent + usize::from(held == pair.tx)
        );
        s.run(c.close(&mut host, &s, FM.dai)).unwrap();
        idle(&s);
        s.run(c.open(&mut host, &s, FM)).unwrap();
        s.run(c.stop(&mut host, &s)).unwrap();
        finish(&s, host, &mut peer, true);
    }
}

#[test]
fn interrupted_suspend_retains_all_reservations() {
    let s = sps::world(BASE);
    let mmio = s.mmio();
    let mut rings = sps::RINGS;
    let mut host = sps::satellite(&s, &mmio, &mut rings, 36);
    let mut peer = Service::default();
    let mut c = ready(&s, &mut host, &mut peer);
    for params in [FM, RX, TX] {
        s.run(c.open(&mut host, &s, params)).unwrap();
    }
    let rx = ModelConfig::default().pipes.unwrap().rx;
    s.with_device(|m, _| m.bam.inject(Fault::Stall(rx)));
    assert!(s.run_within(us(5), c.suspend(&mut host, &s)).is_none());
    assert_eq!(c.state(), State::Suspending);
    assert!(c.pending().is_some() && host.pending());
    assert!(s.run(c.wake(&mut host, &s)).is_err());
    for params in [FM, RX, TX] {
        assert_eq!(c.path(params.dai).unwrap().0, params);
    }
    s.with_device(|m, _| m.bam.release());
    assert!(s.run(host.drain(&s)).unwrap().is_some());
    s.run(c.stop(&mut host, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    finish(&s, host, &mut peer, false);
}

#[test]
fn corrupt_connect_ack_keeps_the_remote_port_until_reset() {
    let s = sps::world(BASE);
    let mmio = s.mmio();
    let mut rings = sps::RINGS;
    let mut host = sps::satellite(&s, &mmio, &mut rings, 36);
    let mut peer = Service::default();
    let mut c = ready(&s, &mut host, &mut peer);
    let rx = ModelConfig::default().pipes.unwrap().rx;
    s.with_device(|m, _| m.bam.inject(Fault::Address(rx)));
    let from = s.records().len();
    assert!(s.run(c.open(&mut host, &s, FM)).is_err());
    assert!(host.pending());
    assert_eq!(c.pending(), Some(FM.dai));
    assert!(s.run(host.drain(&s)).is_err());
    assert!(s.run(c.stop(&mut host, &s)).is_err());
    assert!(host.power().active());
    assert_eq!(c.state(), State::Failed);
    assert!(c.path(FM.dai).is_some());
    // The satellite must be stopped and both DMA pipes reset before
    // reclaiming buffers. Reset the bus and radio separately.
    s.run(host.stop(&mut peer, &s)).unwrap();
    let (_, queues, _) = host.into_parts();
    let (engine, _, payload) = queues.into_buffers();
    assert_eq!(engine.state(), qcom_bam::State::Stopped);
    let received = payload.unwrap().bus_addr();
    let history = s.records();
    assert!(
        !history[from..]
            .iter()
            .any(|r| r.record.dma().is_some_and(|d| d.base == received))
    );
    s.with_device(|m, _| {
        let radio = &mut m.bam.target;
        assert!(radio.bus.port(pgd(), 5).is_some());
        radio.reset();
        radio.bus.device_mut(ifd()).unwrap().values.clear();
    });
    c.after_reset(&s);
    assert_eq!(c.state(), State::Stopped);
    assert!(c.pending().is_none() && c.path(FM.dai).is_none());
    idle(&s);
}

#[test]
fn retained_manager_sleep_has_no_message_dma() {
    let s = sps::world(BASE);
    let mmio = s.mmio();
    let mut rings = sps::RINGS;
    let mut host = sps::satellite(&s, &mmio, &mut rings, 36);
    let mut peer = Service::default();
    let mut c = ready(&s, &mut host, &mut peer);
    for params in [FM, TX] {
        s.run(c.open(&mut host, &s, params)).unwrap();
    }
    s.run(c.pause(&mut host, &s, TX.dai)).unwrap();
    s.run(c.suspend(&mut host, &s)).unwrap();
    let snapshot = host.take_irq().unwrap();
    let before = s.records().len();
    let count = s.with_device(|m, _| m.bam.processed);
    s.run(host.suspend(&mut peer, &s, Suspend::Deferred))
        .unwrap();
    assert_eq!(host.state(), BusState::Asleep);
    assert!(!peer.active);
    assert!(s.run(c.open(&mut host, &s, RX)).is_err());
    assert_eq!(
        s.run(host.resume(&mut peer, &s)),
        Ok(slim_ngd::Resume::Retained)
    );
    assert!(peer.active);
    assert!(host.on_irq(&s, snapshot).is_err());
    assert_eq!(s.with_device(|m, _| m.bam.processed), count);
    assert!(
        !s.records()[before..]
            .iter()
            .any(|r| r.record.dma().is_some())
    );
    s.run(c.wake(&mut host, &s)).unwrap();
    s.with_device(|m, _| {
        for params in [FM, TX] {
            for &number in c.config().channels.for_dai(params.dai) {
                let channel = m.bam.target.bus.channel(pgd(), number).unwrap();
                assert_eq!(channel.active, params == FM);
            }
        }
    });
    s.run(c.stop(&mut host, &s)).unwrap();
    finish(&s, host, &mut peer, false);
}
