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

use sim::{DMA_BASE, Device, DmaBuffer, Sim, SimDma, SimMmio};
use ufs::ctrl::{Config, Controller, DeviceInfo, McqQueues, Timeouts};
use ufs::quirks::QEMU_UFS;
use ufs::{
    Completion, DevCmdSlot, HwQueue, PciKey, Queue, Segment, Tag, TaskList, TransferList,
    utmrl_bytes,
};
use ufs_model::{ModelConfig, UfsModel};

#[allow(unused_imports)]
pub use sim::trace::{count_writes, find_write, writes};

pub type S = Sim<UfsModel>;
pub type Ctrl = Controller<SimMmio<UfsModel>>;
pub type M = SimMmio<UfsModel>;
pub type D = SimDma<UfsModel>;
pub type List = TransferList<M, D>;
pub type Dev = DevCmdSlot<D>;
pub type Tasks = TaskList<M, D>;
pub type Q = HwQueue<M, D>;

/// PRDT entries per command descriptor in the tests.
pub const PRDT: u16 = 8;

/// Linux's bounds, except the ones a failing scenario would otherwise
/// spend seconds of virtual time on.
pub fn fast() -> Timeouts {
    let t = Timeouts::LINUX;
    Timeouts {
        query: t.query.with_limit(ms(20)),
        io: ms(20),
        mcq: t.mcq.with_limit(ms(10)),
        fdeviceinit: t.fdeviceinit.with_limit(ms(20)),
        clear_cmd: t.clear_cmd.with_limit(ms(10)),
        ..Timeouts::LINUX
    }
}

pub fn config() -> Config {
    Config {
        timeouts: fast(),
        use_mcq: false,
        ..Config::for_pci(PciKey::new(QEMU_UFS)).expect("QEMU UFS is in the table")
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
    let sim = Sim::new(UfsModel::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), config).expect("controller attaches");
    (sim, ctrl)
}

pub fn make_list<T: Device, P>(
    sim: &Sim<T>,
    ctrl: &Controller<SimMmio<T>, P>,
) -> TransferList<SimMmio<T>, SimDma<T>> {
    let cfg = ctrl.list_config(PRDT).expect("legacy mode");
    let utrl = sim.alloc(cfg.utrl_bytes(), 1024);
    let ucds = sim.alloc(cfg.ucd_bytes(), 128);
    TransferList::new(cfg, sim.mmio(), utrl, ucds).expect("list")
}

pub fn make_tasks<T: Device, P>(
    sim: &Sim<T>,
    ctrl: &Controller<SimMmio<T>, P>,
) -> TaskList<SimMmio<T>, SimDma<T>> {
    let n = ctrl.nutmrs();
    let buf = sim.alloc(utmrl_bytes(n), 1024);
    TaskList::new(n, ctrl.quirks(), sim.mmio(), buf).expect("tasks")
}

pub fn make_dev<T: Device, P>(
    sim: &Sim<T>,
    ctrl: &Controller<SimMmio<T>, P>,
) -> DevCmdSlot<SimDma<T>> {
    ctrl.dev_cmd_slot(sim.alloc(Dev::BYTES, 128))
        .expect("dev slot")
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
pub fn bring_up(
    sim: &S,
    ctrl: &mut Ctrl,
    list: &mut List,
    dev: &mut Dev,
    tasks: &mut Tasks,
) -> DeviceInfo {
    sim.run(ctrl.bring_up(sim, list, dev, tasks))
        .expect("bring up")
}

pub fn ready(cfg: ModelConfig) -> (S, Ctrl, List, Dev, Tasks, DeviceInfo) {
    let (sim, mut ctrl) = world(cfg);
    let mut list = make_list(&sim, &ctrl);
    let mut dev = make_dev(&sim, &ctrl);
    let mut tasks = make_tasks(&sim, &ctrl);
    let info = bring_up(&sim, &mut ctrl, &mut list, &mut dev, &mut tasks);
    (sim, ctrl, list, dev, tasks, info)
}

pub fn ready_mcq(cfg: ModelConfig, n: u8, depth: u8) -> (S, Ctrl, Vec<Q>, Dev, Tasks, DeviceInfo) {
    let (sim, mut ctrl) = world_with(cfg, mcq_config());
    let mut qs = make_queues(&sim, &ctrl, n, depth);
    let mut dev = make_dev(&sim, &ctrl);
    let mut tasks = make_tasks(&sim, &ctrl);
    let info = sim
        .run(ctrl.bring_up(
            &sim,
            &mut McqQueues { queues: &mut qs },
            &mut dev,
            &mut tasks,
        ))
        .expect("mcq bring up");
    (sim, ctrl, qs, dev, tasks, info)
}

pub fn alloc<T: Device>(sim: &Sim<T>, len: usize) -> SimDma<T> {
    sim.alloc(len, 4096)
}

pub fn fill<T: Device>(buf: &mut SimDma<T>, seed: u32) {
    let n = buf.len();
    let bytes: Vec<u8> = (0..n)
        .map(|i| ((i as u32).wrapping_mul(2_654_435_761).wrapping_add(seed) >> 24) as u8)
        .collect();
    buf.write_bytes(0, &bytes);
}

pub fn read_all<T: Device>(buf: &SimDma<T>) -> Vec<u8> {
    let mut v = vec![0u8; buf.len()];
    buf.read_bytes(0, &mut v);
    v
}

pub fn seg<T: Device>(buf: &SimDma<T>) -> Segment {
    Segment::new(buf.bus_addr(), buf.len() as u32)
}

/// Let virtual time run until `list` has `tag`'s completion or `budget`
/// passes.
pub fn wait_tag<T: Device, X: hw::Mmio, B: DmaBuffer>(
    sim: &Sim<T>,
    list: &mut TransferList<X, B>,
    tag: Tag,
    budget: Duration,
) -> Option<Completion> {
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
pub fn run_scsi<T: Device, X: hw::Mmio>(
    sim: &Sim<T>,
    list: &mut TransferList<X, SimDma<T>>,
    cmd: &scsi::Command,
    segs: &[Segment],
) -> Completion {
    let tag = list.reserve().expect("free tag");
    list.issue(sim, tag, 0, cmd, false, segs).expect("issue");
    wait_tag(sim, list, tag, Duration::from_millis(5)).expect("completion")
}

pub use hw::time::ms;

pub type QSim = Sim<ufs_model::qcom::QcomModel>;
pub type QM = SimMmio<ufs_model::qcom::QcomModel>;
pub type QCtrl<R> = Controller<QM, ufs::qcom::Qcom<hw::Window<QM>, R>>;

pub fn qcom_cfg(m: &ufs_model::qcom::ModelConfig) -> ufs::qcom::Config {
    use ufs::platform::{Limits, Series};
    let limits = Limits {
        lanes: m.host.lanes as u8,
        hs_gear: 3,
        series: Series::B,
    };
    let mut cfg = ufs::qcom::Config::qmp_v3(m.rates, limits);
    cfg.reference_hz = Some(26_000_000);
    cfg.host.timeouts = fast();
    cfg
}

pub fn qunipro(
    s: &QSim,
    cfg: ufs::qcom::Config,
) -> QCtrl<impl ufs::qcom::Resources<ufs::qcom::Action> + use<>> {
    use ufs_model::qcom::{PHY, QcomModel};
    Controller::new_qcom(
        s.mmio(),
        hw::Window::new(s.mmio(), PHY),
        QcomModel::provider(s),
        cfg,
    )
    .unwrap()
}

pub fn with_ice(
    s: &QSim,
    cfg: ufs::qcom::Config,
) -> ufs::Result<QCtrl<impl ufs::qcom::Resources<ufs::qcom::Action> + use<>>> {
    use qcom_ice as ice;
    use ufs_model::qcom::{ICE, PHY, QcomModel};
    Controller::new_qcom_with_ice(
        s.mmio(),
        hw::Window::new(s.mmio(), PHY),
        ice::Engine::new(hw::Window::new(s.mmio(), ICE), ice::Config::LINUX),
        QcomModel::provider(s),
        cfg,
    )
}

pub fn round_trip<T: Device, X: hw::Mmio>(s: &Sim<T>, q: &mut TransferList<X, SimDma<T>>) {
    let mut payload = alloc(s, 8192);
    fill(&mut payload, 47);
    payload.sync_for_device(0, payload.len());
    let want = read_all(&payload);
    let segments = |buf: &SimDma<T>| {
        [
            Segment::new(buf.bus_addr(), 4096),
            Segment::new(buf.bus_addr_at(4096), 4096),
        ]
    };
    let c = run_scsi(
        s,
        q,
        &scsi::Command::write10(2, 2, false, 4096),
        &segments(&payload),
    );
    assert!(c.outcome(q.config().quirks).is_good(), "{c:?}");
    let back = alloc(s, 8192);
    let c = run_scsi(
        s,
        q,
        &scsi::Command::read10(2, 2, false, 4096),
        &segments(&back),
    );
    assert!(c.outcome(q.config().quirks).is_good(), "{c:?}");
    back.sync_for_cpu(0, back.len());
    assert_eq!(read_all(&back), want);
}

pub type ESim = Sim<ufs_model::exynos::ExynosModel>;
pub type EM = SimMmio<ufs_model::exynos::ExynosModel>;
pub type ED = SimDma<ufs_model::exynos::ExynosModel>;
pub type ECtrl<R> = Controller<EM, ufs::exynos::Exynos<hw::Window<EM>, R>>;

pub fn exynos_cfg(m: &ufs_model::exynos::ModelConfig) -> ufs::exynos::Config {
    use ufs::{
        exynos::{Config, DescriptorMode},
        platform::{Limits, Series},
    };
    let limits = Limits {
        lanes: m.host.lanes as u8,
        hs_gear: 4,
        series: Series::B,
    };
    let mut cfg = Config::embedded(m.mclk, m.reference, limits, m.fixed_prdt);
    cfg.coherent = m.coherent;
    if m.kdn {
        cfg.descriptor = DescriptorMode::Kdn;
    }
    cfg.host.timeouts = fast();
    cfg
}

pub fn exynos(
    s: &ESim,
    cfg: ufs::exynos::Config,
) -> ECtrl<impl ufs::exynos::Resources<ufs::exynos::Action> + use<>> {
    use ufs_model::exynos::{ExynosModel, HCI, PMA, UNIPRO};
    let map = |offset| hw::Window::new(s.mmio(), offset);
    let windows = ufs::exynos::Windows {
        hci: map(HCI),
        unipro: map(UNIPRO),
        pma: map(PMA),
    };
    Controller::new_exynos(s.mmio(), windows, ExynosModel::provider(s), cfg).unwrap()
}

pub fn exynos_tasks<R>(s: &ESim, c: &ECtrl<R>) -> TaskList<hw::Window<EM>, ED> {
    let n = c.nutmrs();
    TaskList::new_exynos(
        n,
        c.quirks(),
        hw::Window::new(s.mmio(), 0),
        hw::Window::new(s.mmio(), ufs_model::exynos::HCI),
        s.alloc(utmrl_bytes(n), 1024),
    )
    .unwrap()
}
