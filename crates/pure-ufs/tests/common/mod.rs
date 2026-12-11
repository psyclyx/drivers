//! Shared scaffolding for the scenario tests: a simulated world with the
//! UFS model, helpers to bring the controller and device up in legacy or
//! MCQ mode, and to run SCSI commands to completion.
#![allow(
    dead_code,
    unreachable_pub,
    clippy::missing_panics_doc,
    clippy::large_types_passed_by_value
)]

use core::time::Duration;

use pure_sim::{BusAddr, DmaBuffer, Sim, SimDma, SimMmio};
use pure_ufs::ctrl::{Config, Controller, DeviceInfo, McqQueues, Timeouts};
use pure_ufs::quirks::QEMU_UFS;
use pure_ufs::{Completion, HwQueue, Queue, Segment, Tag, TaskList, TransferList};
use pure_ufs_model::{ModelConfig, UfsModel};

#[allow(unused_imports)]
pub use pure_sim::trace::{count_writes, find_write, writes};

pub type S = Sim<UfsModel>;
pub type Ctrl = Controller<SimMmio<UfsModel>>;
pub type List = TransferList<S>;
pub type Tasks = TaskList<S>;
pub type Q = HwQueue<S>;

/// PRDT entries per command descriptor in the tests.
pub const PRDT: u16 = 8;

/// Linux's bounds, except the ones a failing scenario would otherwise
/// spend seconds of virtual time on.
pub fn fast_timeouts() -> Timeouts {
    Timeouts {
        query: Duration::from_millis(20),
        fdeviceinit: Duration::from_millis(20),
        clear_cmd: Duration::from_millis(10),
        ..Timeouts::LINUX
    }
}

pub fn config() -> Config {
    Config {
        timeouts: fast_timeouts(),
        use_mcq: false,
        ..Config::for_pci(QEMU_UFS).expect("QEMU UFS is in the table")
    }
}

pub fn mcq_config() -> Config {
    Config {
        use_mcq: true,
        ..config()
    }
}

pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(UfsModel::new(cfg), BusAddr(0x1000_0000));
    let ctrl = Controller::new(sim.mmio(), config).expect("controller attaches");
    (sim, ctrl)
}

pub fn make_list(sim: &S, ctrl: &Ctrl) -> List {
    let cfg = ctrl.list_config(PRDT).expect("legacy mode");
    let utrl = sim.alloc(cfg.utrl_bytes(), 1024);
    let ucds = sim.alloc(cfg.ucd_bytes(), 128);
    TransferList::new(cfg, sim.mmio(), utrl, ucds).expect("list")
}

pub fn make_tasks(sim: &S, ctrl: &Ctrl) -> Tasks {
    let n = ctrl.nutmrs();
    let buf = sim.alloc(TaskList::<S>::bytes(n), 1024);
    TaskList::new(n, ctrl.quirks(), sim.mmio(), buf).expect("tasks")
}

pub fn make_queues(sim: &S, ctrl: &Ctrl, n: u8, depth: u8) -> Vec<Q> {
    (0..n)
        .map(|i| {
            let c = ctrl
                .mcq_queue_config(i, i * depth, depth, PRDT)
                .expect("queue config");
            let sq = sim.alloc(c.sq_bytes(), 1024);
            let cq = sim.alloc(c.cq_bytes(), 1024);
            let ucds = sim.alloc(c.ucd_bytes(), 128);
            HwQueue::new(c, sim.mmio(), sq, cq, ucds).expect("queue")
        })
        .collect()
}

/// Legacy bring-up: enable, link startup, lists, NOP, fDeviceInit,
/// descriptors, gear up.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, list: &mut List, tasks: &mut Tasks) -> DeviceInfo {
    sim.run(ctrl.bring_up(sim, list, tasks)).expect("bring up")
}

pub fn ready(cfg: ModelConfig) -> (S, Ctrl, List, Tasks, DeviceInfo) {
    let (sim, mut ctrl) = world(cfg);
    let mut list = make_list(&sim, &ctrl);
    let mut tasks = make_tasks(&sim, &ctrl);
    let info = bring_up(&sim, &mut ctrl, &mut list, &mut tasks);
    (sim, ctrl, list, tasks, info)
}

pub fn ready_mcq(cfg: ModelConfig, n: u8, depth: u8) -> (S, Ctrl, Vec<Q>, Tasks, DeviceInfo) {
    let (sim, mut ctrl) = world_with(cfg, mcq_config());
    let mut qs = make_queues(&sim, &ctrl, n, depth);
    let mut tasks = make_tasks(&sim, &ctrl);
    let info = sim
        .run(ctrl.bring_up(&sim, &mut McqQueues { queues: &mut qs }, &mut tasks))
        .expect("mcq bring up");
    (sim, ctrl, qs, tasks, info)
}

pub fn alloc(sim: &S, len: usize) -> SimDma<UfsModel> {
    sim.alloc(len, 4096)
}

pub fn fill(buf: &mut SimDma<UfsModel>, seed: u32) {
    let n = buf.len();
    let bytes: Vec<u8> = (0..n)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect();
    buf.write_bytes(0, &bytes);
}

pub fn read_all(buf: &SimDma<UfsModel>) -> Vec<u8> {
    let mut v = vec![0u8; buf.len()];
    buf.read_bytes(0, &mut v);
    v
}

pub fn seg(buf: &SimDma<UfsModel>) -> Segment {
    Segment::new(buf.bus_addr(), buf.len() as u32)
}

/// Let virtual time run until `list` has `tag`'s completion or `budget`
/// passes.
pub fn wait_tag(sim: &S, list: &mut List, tag: Tag, budget: Duration) -> Option<Completion> {
    let deadline = sim.now() + budget;
    loop {
        sim.tick();
        if let Some(c) = list.take(sim, tag) {
            return Some(c);
        }
        if sim.now() >= deadline {
            return None;
        }
        sim.advance(Duration::from_micros(5));
    }
}

/// Drain `n` completions from `list` within `budget`.
pub fn wait_n(sim: &S, list: &mut List, n: usize, budget: Duration) -> Vec<Completion> {
    let mut got = Vec::new();
    let deadline = sim.now() + budget;
    loop {
        sim.tick();
        got.extend(list.completions(sim));
        if got.len() >= n || sim.now() >= deadline {
            return got;
        }
        sim.advance(Duration::from_micros(5));
    }
}

/// Drain `n` completions from a hardware queue within `budget`.
pub fn wait_q(sim: &S, q: &mut Q, n: usize, budget: Duration) -> Vec<Completion> {
    let mut got = Vec::new();
    let deadline = sim.now() + budget;
    loop {
        sim.tick();
        got.extend(q.completions(sim));
        if got.len() >= n || sim.now() >= deadline {
            return got;
        }
        sim.advance(Duration::from_micros(5));
    }
}

/// Reserve a tag, issue `cmd` to LU0 and wait for it.
pub fn run_scsi(
    sim: &S,
    list: &mut List,
    cmd: &pure_scsi::Command,
    segs: &[Segment],
) -> Completion {
    let tag = list.reserve().expect("free tag");
    list.issue(sim, tag, 0, cmd, false, segs).expect("issue");
    wait_tag(sim, list, tag, Duration::from_millis(5)).expect("completion")
}

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}
