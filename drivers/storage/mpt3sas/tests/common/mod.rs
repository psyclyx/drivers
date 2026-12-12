//! Shared scaffolding: a simulated world with the IOC model, the bring-up
//! sequence of the crate docs, and I/O helpers.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::time::ms;
use hw::{Bound, DmaBuffer, PciId, PciKey, Segment};
use mpt3sas::ctrl::{Config, Controller, Timeouts};
use mpt3sas::io::{Completion, Event, MessageUnit, Request, ScsiDone};
use mpt3sas::queue::Choice;
use mpt3sas::quirks::{VENDOR_LSI, id};
use mpt3sas::wire::config::{IocPage8, SasDevicePage0};
use mpt3sas::wire::event::DeviceChange;
use mpt3sas_model::{ModelConfig, Mpt3sasModel};
use scsi::Command;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<Mpt3sasModel>;
pub type Ctrl = Controller<SimMmio<Mpt3sasModel>>;
pub type Mu = MessageUnit<SimMmio<Mpt3sasModel>, SimDma<Mpt3sasModel>>;

/// A SAS3008 (MPI 2.5, IEEE SGLs).
pub const SAS3008: PciId = PciId::new(VENDOR_LSI, id::SAS3008);
/// A SAS2008 (MPI 2.0, MPI SGLs).
pub const SAS2008: PciId = PciId::new(VENDOR_LSI, id::SAS2008);

/// The host's clock at IOC Init.
pub const EPOCH_MS: u64 = 1_765_000_000_000;

/// Linux's configuration for a SAS3008.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(SAS3008)).expect("mpt3sas_pci_table binds 0097")
}

/// [`config`] with every bound short, for tests that let waits expire.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            reset_to_ready: Bound::new(ms(200), ms(10)),
            ioc_state: Bound::new(ms(200), ms(1)),
            handshake_start: Bound::new(ms(50), ms(1)),
            doorbell_ack: Bound::new(ms(50), ms(1)),
            handshake_word: Bound::new(ms(50), ms(1)),
            doorbell_free: Bound::new(ms(50), ms(1)),
            facts: Bound::new(ms(50), ms(1)),
            ioc_init: Bound::new(ms(100), ms(1)),
            mur_ack: Bound::new(ms(50), ms(1)),
            mur_ready: Bound::new(ms(100), ms(1)),
            diag_unlock: Bound::new(ms(100), ms(10)),
            diag_first_read: ms(1),
            diag_reset: Bound::new(Duration::from_secs(2), ms(10)),
            diag_ready: Bound::new(ms(200), ms(1)),
            coredump: Bound::new(ms(200), ms(10)),
            config: Bound::new(ms(50), ms(1)),
            event_notification: Bound::new(ms(50), ms(1)),
            port_enable: Bound::new(ms(200), ms(1)),
            task_mgmt: Bound::new(ms(50), ms(1)),
            ..Timeouts::LINUX
        },
        ..config()
    }
}

/// Sixteen slots, one reply queue, four chain segments.
pub const CHOICE: Choice = Choice {
    slots: 16,
    msix_vectors: 0,
    chains: 4,
};

pub fn world(m: ModelConfig) -> (S, Ctrl) {
    world_with(m, config())
}

#[allow(clippy::large_types_passed_by_value)] // the shape `Controller::new` takes
pub fn world_with(m: ModelConfig, cfg: Config) -> (S, Ctrl) {
    let sim = Sim::new(Mpt3sasModel::new(m), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), cfg).expect("attach");
    (sim, ctrl)
}

/// A message unit for `choice` over fresh memory.
pub fn unit(sim: &S, ctrl: &Ctrl, choice: Choice) -> Mu {
    let geo = ctrl.geometry(choice).expect("geometry");
    let requests = sim.alloc(geo.requests_bytes(), 64);
    let replies = sim.alloc(geo.replies_bytes(), 64);
    MessageUnit::new(ctrl.mmio_handle(), requests, replies, &geo).expect("message unit")
}

/// What a bring-up found.
pub struct Up {
    pub mu: Mu,
    pub page8: IocPage8,
    pub events: Vec<Event>,
    pub devices: Vec<SasDevicePage0>,
}

/// The crate docs' probe sequence, with the devices the discovery
/// events name read through SAS Device Page 0.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, choice: Choice) -> Up {
    sim.run(ctrl.make_ready(sim)).expect("ready");
    sim.run(ctrl.ioc_facts(sim)).expect("facts");
    sim.run(ctrl.port_facts(sim, 0)).expect("port facts");
    let mut mu = unit(sim, ctrl, choice);
    sim.run(ctrl.init(sim, &mut mu, EPOCH_MS)).expect("init");
    let mut events = Vec::new();
    let mut other = Vec::new();
    let mut sink = |c: Completion| match c {
        Completion::Event(e) => events.push(e),
        c => other.push(c),
    };
    sim.run(ctrl.event_notification(sim, &mut mu, &mut sink))
        .expect("event notification");
    let mut page = sim.alloc(4096, 4096);
    let page8 = sim
        .run(ctrl.ioc_page8(sim, &mut mu, &mut page, &mut sink))
        .expect("ioc page 8");
    sim.run(ctrl.port_enable(sim, &mut mu, &mut sink))
        .expect("port enable");
    assert!(other.is_empty(), "no I/O during bring-up: {other:?}");
    let mut devices = Vec::new();
    for e in &events {
        let Some(t) = e.topology() else { continue };
        for ch in t.changes() {
            if let DeviceChange::Added { handle, .. } = ch {
                let d = sim
                    .run(ctrl.sas_device_page0(sim, &mut mu, handle, &mut page, |_| {}))
                    .expect("sas device page 0");
                if d.usable() {
                    devices.push(d);
                }
            }
        }
    }
    Up {
        mu,
        page8,
        events,
        devices,
    }
}

/// Let the model complete what is in flight and scan every queue.
pub fn reap(sim: &S, mu: &mut Mu) -> Vec<Completion> {
    sim.advance(Duration::from_millis(1));
    let mut out = Vec::new();
    for q in 0..mu.geometry().reply_queues() {
        out.extend(mu.completions(sim, q));
    }
    out
}

/// The SCSI completions of a scan.
pub fn scsi(c: &[Completion]) -> Vec<ScsiDone> {
    c.iter()
        .filter_map(|c| match c {
            Completion::Scsi(d) => Some(*d),
            _ => None,
        })
        .collect()
}

/// Submit `cmd` to `handle` over `data` and wait for its completion.
pub fn run(sim: &S, mu: &mut Mu, handle: u16, cmd: Command, data: &[Segment]) -> ScsiDone {
    let smid = mu
        .submit(
            sim,
            &Request {
                dev_handle: handle,
                lun: 0,
                command: cmd,
                data,
                queue: 0,
            },
        )
        .expect("submit");
    let c = scsi(&reap(sim, mu));
    assert_eq!(c.len(), 1, "one completion: {c:?}");
    assert_eq!(c[0].smid, smid);
    c[0]
}

/// A buffer with `bytes` written and synced for the device.
pub fn filled(sim: &S, bytes: &[u8]) -> SimDma<Mpt3sasModel> {
    let mut b = sim.alloc(bytes.len(), 4096);
    b.write_bytes(0, bytes);
    b.sync_for_device(0, bytes.len());
    b
}

/// Read back `len` bytes of `b` after the device wrote them.
pub fn contents(b: &SimDma<Mpt3sasModel>, len: usize) -> Vec<u8> {
    b.sync_for_cpu(0, len);
    let mut v = vec![0u8; len];
    b.read_bytes(0, &mut v);
    v
}

pub fn pattern(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect()
}

/// `n` segments of `each` bytes over one buffer of `n * each` bytes.
pub fn split(buf: &SimDma<Mpt3sasModel>, n: usize, each: u32) -> Vec<Segment> {
    (0..n)
        .map(|i| Segment::new(buf.bus_addr().offset(u64::from(each) * i as u64), each))
        .collect()
}
