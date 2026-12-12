//! Shared scaffolding: a simulated world with the controller model, the
//! bring-up sequence of the crate docs, and I/O helpers.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::time::ms;
use hw::{Bound, DmaBuffer, PciId, PciKey, Segment};
use scsi::Command;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use smartpqi::ctrl::{CONTROLLER_MEMORY, Config, Controller, Heartbeat, Timeouts};
use smartpqi::io::{CONTROL_IDS, Completion, ErrorBuffer, IoQueue, Request};
use smartpqi::quirks::PQI;
use smartpqi::wire::ERROR_ELEMENT_BYTES;
use smartpqi::wire::bmic::{Device, LunList};
use smartpqi_model::{BAR_LEN, ModelConfig, PqiModel};

pub type S = Sim<PqiModel>;
pub type Dma = SimDma<PqiModel>;
pub type Ctrl = Controller<SimMmio<PqiModel>, Dma>;
pub type Q = IoQueue<SimMmio<PqiModel>, Dma>;
pub type Errs = ErrorBuffer<Dma>;

/// An Adaptec-branded SmartRAID (a listed subsystem).
pub const KEY: PciKey = PciKey::new(PQI).with_subsystem(PciId::new(0x9005, 0x0800));
/// Error buffer elements the tests give the firmware.
pub const ERRORS: u32 = 128;
/// Slots of the test queue.
pub const SLOTS: u32 = 32;
/// Chained descriptors per slot.
pub const CHAIN: u32 = 64;

/// Linux's configuration for the test controller.
pub fn config() -> Config {
    Config::for_pci(KEY, BAR_LEN).expect("pqi_pci_id_table binds 9005:028f")
}

/// [`config`] with every bound short, for tests that let waits expire.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            sis_ready: Bound::new(ms(500), ms(10)),
            sis_command: Bound::new(ms(200), ms(1)),
            sis_doorbell: Bound::new(ms(200), ms(1)),
            post_soft_reset: ms(100),
            pqi_mode_ready: Bound::new(ms(200), ms(1)),
            admin: Bound::new(ms(200), ms(1)),
            request: Bound::new(ms(200), ms(1)),
            health_check: ms(20),
            inbound_drain: Bound::new(ms(200), ms(1)),
            lun_reset: Bound::new(ms(200), ms(1)),
            lun_reset_retry: ms(10),
            pending_io: Bound::new(ms(300), ms(1)),
            pending_io_failed: ms(100),
            ..Timeouts::LINUX
        },
        ..config()
    }
}

pub fn world(m: ModelConfig) -> (S, Ctrl) {
    world_with(m, config())
}

#[allow(clippy::large_types_passed_by_value)] // the shape `Controller::new` takes
pub fn world_with(m: ModelConfig, cfg: Config) -> (S, Ctrl) {
    let sim = Sim::new(PqiModel::new(m), DMA_BASE);
    let mem = sim.alloc(CONTROLLER_MEMORY, 4096);
    let ctrl = Controller::new(sim.mmio(), mem, cfg).expect("attach");
    (sim, ctrl)
}

pub fn errors(sim: &S) -> Errs {
    ErrorBuffer::new(
        sim.alloc(ERRORS as usize * ERROR_ELEMENT_BYTES, 4096),
        ERRORS,
    )
    .expect("error buffer")
}

/// A queue over fresh memory on `vector`, ids from `first`.
pub fn queue(sim: &S, ctrl: &Ctrl, vector: u16, first: u16) -> Q {
    let geo = ctrl.geometry();
    let mem = sim.alloc(geo.layout(SLOTS, CHAIN).bytes(), 4096);
    IoQueue::new(ctrl.mmio_handle(), mem, &geo, SLOTS, CHAIN, vector, first).expect("queue")
}

/// What a bring-up left.
pub struct Up {
    pub q: Q,
    pub errs: Errs,
    pub buf: Dma,
    pub heartbeat: Heartbeat,
}

/// Up to PQI mode with control queues and the configuration table.
pub fn configure(sim: &S, ctrl: &mut Ctrl) -> (Errs, Dma) {
    sim.run(ctrl.handoff(sim)).expect("handoff");
    let errs = errors(sim);
    sim.run(ctrl.enter_pqi_mode(sim, &errs)).expect("PQI mode");
    let mut buf = sim.alloc(8192, 4096);
    sim.run(ctrl.report_device_capability(sim, &mut buf))
        .expect("capability");
    sim.run(ctrl.create_control_queues(sim))
        .expect("control queues");
    sim.run(ctrl.process_config_table(sim))
        .expect("config table");
    (errs, buf)
}

/// The crate docs' probe sequence.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> Up {
    let (errs, mut buf) = configure(sim, ctrl);
    let mut q = queue(sim, ctrl, 0, CONTROL_IDS);
    sim.run(ctrl.create_queue_group(sim, &mut q))
        .expect("queue group");
    let heartbeat = sim.run(ctrl.start(sim, 0)).expect("start");
    sim.run(ctrl.enable_events(sim, &errs, &mut buf))
        .expect("events");
    Up {
        q,
        errs,
        buf,
        heartbeat,
    }
}

/// The devices discovery finds, logical then physical.
pub fn discover(sim: &S, ctrl: &mut Ctrl, up: &mut Up) -> Vec<Device> {
    let mut out = Vec::new();
    for physical in [false, true] {
        let f = sim
            .run(ctrl.report_luns(sim, &up.errs, &mut up.buf, physical))
            .expect("report luns");
        up.buf.sync_for_cpu(0, up.buf.len());
        let mut b = vec![0u8; up.buf.len()];
        up.buf.read_bytes(0, &mut b);
        let l = LunList::new(&b[..], f);
        out.extend(l.iter().filter_map(Device::from_entry));
    }
    out
}

/// Let the model complete what is in flight and reap the queue.
pub fn reap(sim: &S, q: &mut Q, errs: &Errs) -> Vec<Completion> {
    sim.advance(Duration::from_millis(1));
    q.completions(sim, errs).collect()
}

/// Submit `req` and wait for its completion.
pub fn run(sim: &S, up: &mut Up, req: &Request<'_>) -> Completion {
    let tag = up.q.submit(sim, req).expect("submit");
    let c = reap(sim, &mut up.q, &up.errs);
    assert_eq!(c.len(), 1, "one completion: {c:?}");
    assert_eq!(c[0].tag, tag);
    c[0]
}

/// `command` to `device` over `data`.
pub fn io(sim: &S, up: &mut Up, device: &Device, command: Command, data: &[Segment]) -> Completion {
    run(sim, up, &Request::to(device, 0, 30, command, data))
}

/// A buffer with `bytes` written and synced for the device.
pub fn filled(sim: &S, bytes: &[u8]) -> Dma {
    let mut b = sim.alloc(bytes.len(), 4096);
    b.write_bytes(0, bytes);
    b.sync_for_device(0, bytes.len());
    b
}

/// Read back `len` bytes of `b` after the device wrote them.
pub fn contents(b: &Dma, len: usize) -> Vec<u8> {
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
