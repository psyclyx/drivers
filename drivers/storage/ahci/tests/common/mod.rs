//! Shared scaffolding for the scenario tests: a simulated world with the
//! HBA model, helpers to bring the HBA and a port up, to probe the device,
//! to run data-path commands, and small assertions over the access trace.
#![allow(dead_code, unreachable_pub, clippy::large_types_passed_by_value)]

use core::time::Duration;

use ahci::ctrl::{Config, Controller, Debounce, DebounceTiming, DeviceConfig, Timeouts};
use ahci::port::{Completion, Port, Segment, Slot};
use ahci::quirks::{self, PciKey, QEMU_ICH9};
use ahci::wire::ata::Command;
use ahci::wire::{DeviceClass, DeviceIdentity};
use ahci_model::{AhciModel, DiskConfig, ModelConfig};
use hw::Bound;
use sim::{DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

pub type S = Sim<AhciModel>;
pub type Ctrl = Controller<SimMmio<AhciModel>>;
pub type P = Port<SimMmio<AhciModel>, SimDma<AhciModel>>;

/// Fast debounce schedules matching [`fast`].
pub const FAST_DEBOUNCE: DebounceTiming = DebounceTiming {
    interval: Duration::from_micros(500),
    duration: Duration::from_millis(1),
    timeout: Duration::from_millis(20),
};

/// Linux's bounds scaled down so a failing scenario runs in milliseconds
/// of virtual time instead of minutes.
pub fn fast() -> Timeouts {
    let ms = Duration::from_millis;
    let t = Timeouts::LINUX;
    Timeouts {
        hba_reset: t.hba_reset.with_limit(ms(50)),
        handoff_initial: t.handoff_initial.with_limit(ms(5)),
        handoff_busy: t.handoff_busy.with_limit(ms(50)),
        engine_stop: t.engine_stop.with_limit(ms(20)),
        fis_rx_stop: Bound::new(ms(20), ms(1)),
        clo: t.clo.with_limit(ms(20)),
        resume_delay: ms(2),
        debounce: FAST_DEBOUNCE,
        debounce_hotplug: FAST_DEBOUNCE,
        wait_after_reset: ms(2),
        ready_poll: ms(1),
        reset_deadlines: [ms(60), ms(60), ms(120), ms(30)],
        reset_cool_down: ms(5),
        identify: [ms(20), ms(40), ms(80)],
        read_log: [ms(20), ms(20)],
        flush: [ms(20), ms(20), ms(40)],
        other: [ms(20), ms(40)],
        set_xfermode: ms(40),
        spinup: ms(50),
        io: ms(100),
        ..t
    }
}

pub fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::for_pci(PciKey::new(QEMU_ICH9)).expect("ICH9 is in the table")
    }
}

/// A simulation around a model built from `cfg` and a controller attached
/// with the ICH9 configuration.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(AhciModel::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("controller attaches");
    (sim, ctrl)
}

/// Handoff and HBA reset.
pub fn bring_up(sim: &S, ctrl: &Ctrl) {
    sim.run(ctrl.bios_handoff(sim)).expect("handoff");
    sim.run(ctrl.reset(sim)).expect("hba reset");
}

/// Allocate port memory per the controller's layout, build the port and
/// run `init`.
pub fn make_port(sim: &S, ctrl: &Ctrl, n: u8) -> P {
    let cfg = ctrl.port_config_with(n, 16).expect("port implemented");
    let l = cfg.layout;
    let cmd_list = sim.alloc(l.cmd_list_bytes(), 1024);
    let rx_fis = sim.alloc(l.rx_fis_bytes(), 256);
    let tables = sim.alloc(l.cmd_tables_bytes(), 128);
    let mut port = Port::new(cfg, sim.mmio(), cmd_list, rx_fis, tables).expect("port");
    sim.run(port.init(sim)).expect("port init");
    // Let the engines come up (the driver does not wait for CR/FR, as
    // Linux does not).
    settle(sim, Duration::from_millis(1));
    port
}

/// Hard reset the link, identify and configure the device.
pub fn probe(sim: &S, port: &mut P) -> (DeviceClass, DeviceIdentity, DeviceConfig) {
    let class = sim
        .run(port.reset_link(sim, Debounce::Normal))
        .expect("reset");
    let mut buf = sim.alloc(512, 512);
    let id = sim
        .run(port.identify(sim, &mut buf, class))
        .expect("identify");
    let dev = sim
        .run(port.configure(sim, &id, quirks::vendor::INTEL))
        .expect("configure");
    port.thaw();
    (class, id, dev)
}

/// A complete bring-up: world, HBA, port 0, probe.
pub fn ready(cfg: ModelConfig) -> (S, Ctrl, P, DeviceIdentity, DeviceConfig) {
    let (sim, ctrl) = world(cfg);
    bring_up(&sim, &ctrl);
    let mut port = make_port(&sim, &ctrl, 0);
    let (_, id, dev) = probe(&sim, &mut port);
    (sim, ctrl, port, id, dev)
}

pub fn alloc(sim: &S, len: usize) -> SimDma<AhciModel> {
    sim.alloc(len, 4096)
}

/// Fill `buf` with a byte pattern derived from `seed`.
pub fn fill(buf: &mut SimDma<AhciModel>, seed: u32) {
    let n = buf.len();
    let bytes: Vec<u8> = (0..n)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect();
    buf.write_bytes(0, &bytes);
}

pub fn read_all(buf: &SimDma<AhciModel>) -> Vec<u8> {
    let mut v = vec![0u8; buf.len()];
    buf.read_bytes(0, &mut v);
    v
}

/// Reserve a slot, issue, let the model react, and return the slot.
pub fn issue(sim: &S, port: &mut P, cmd: &Command, segs: &[Segment]) -> Slot {
    let slot = port.reserve().expect("free slot");
    port.issue(sim, slot, cmd, segs).expect("issue");
    sim.tick();
    slot
}

/// Let virtual time run until `port` reports at least `n` completions or
/// `budget` passes; return what completed.
pub fn wait_completions(sim: &S, port: &mut P, n: usize, budget: Duration) -> Vec<Completion> {
    let mut got = Vec::new();
    let deadline = sim.now() + budget;
    loop {
        sim.tick();
        got.extend(port.completions(sim));
        if got.len() >= n || sim.now() >= deadline {
            return got;
        }
        sim.advance(Duration::from_micros(20));
    }
}

/// Issue one command and wait for its completion.
pub fn run_cmd(sim: &S, port: &mut P, cmd: &Command, segs: &[Segment]) -> Completion {
    let slot = issue(sim, port, cmd, segs);
    let c = wait_completions(sim, port, 1, Duration::from_millis(50));
    assert_eq!(c.len(), 1, "expected one completion, got {c:?}");
    assert_eq!(c[0].slot, slot);
    c[0]
}

pub fn assert_ok(c: Completion) {
    assert!(c.is_ok(), "command failed: {c:?}");
}

#[allow(unused_imports)]
pub use sim::trace::find_write;

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

/// Let the model react to register writes or state changes made outside
/// `sim.run`, then advance virtual time by `d`.
pub fn settle(sim: &S, d: Duration) {
    sim.tick();
    sim.advance(d);
}

pub fn one_disk(disk: DiskConfig) -> ModelConfig {
    ModelConfig {
        disks: vec![Some(disk), None, None, None, None, None],
        ..ModelConfig::default()
    }
}

/// [`find_write`] at or after index `from`.
pub fn find_write_from(
    t: &[sim::Access],
    from: usize,
    offset: usize,
    pred: impl Fn(u64) -> bool,
) -> Option<usize> {
    find_write(t.get(from..)?, offset, pred).map(|i| i + from)
}

/// Does the trace hold no register write at all?
pub fn no_writes(t: &[sim::Access]) -> bool {
    !t.iter().any(|a| matches!(a, sim::Access::Write { .. }))
}

/// The first barrier in the trace.
pub fn first_fence(t: &[sim::Access]) -> Option<hw::Fence> {
    t.iter().find_map(|a| match a {
        sim::Access::Fence(f) => Some(*f),
        _ => None,
    })
}
