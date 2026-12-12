//! Shared scaffolding for the scenario tests: a simulated world with the
//! controller model, helpers to bring the controller up and to build I/O
//! queue pairs, and small assertions over the access trace.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::Bound;
use hw::PciKey;
use nvme::ctrl::{Config, Controller, Timeouts};
use nvme::io::{Completion, IoQueuePair};
use nvme::prp::{PageSize, Prps, build_contiguous_prps};
use nvme::quirks::PciId;
use nvme_model::{ModelConfig, NvmeModel};
use nvme_spec::nvm::ReadWrite;
use nvme_spec::{ControllerIdentity, Status};
use sim::{DMA_BASE, DmaBuffer, Sim, SimDma, SimMmio};

pub type S = Sim<NvmeModel>;
pub type Ctrl = Controller<SimMmio<NvmeModel>, SimDma<NvmeModel>>;
pub type Pair = IoQueuePair<SimMmio<NvmeModel>, SimDma<NvmeModel>>;

pub const QEMU_ID: PciId = PciId::new(0x1b36, 0x0010);

/// A simulation with a model built from `cfg` and a controller attached
/// with Linux's default configuration for a QEMU-like PCI id.
pub fn world(cfg: ModelConfig) -> (S, Ctrl) {
    world_with(cfg, config())
}

pub fn world_with(cfg: ModelConfig, config: Config) -> (S, Ctrl) {
    let sim = Sim::new(NvmeModel::new(cfg), DMA_BASE);
    let ctrl = attach(&sim, config).expect("controller attaches");
    (sim, ctrl)
}

pub fn attach(sim: &S, config: Config) -> Result<Ctrl, nvme::Error> {
    let depth = config.admin_queue_depth as usize;
    let align = 1u64 << config.page_shift;
    let asq = sim.alloc(depth * 64, align);
    let acq = sim.alloc(depth * 16, align);
    Controller::new(sim.mmio(), asq, acq, config)
}

/// Enable, identify, negotiate `want` queue pairs and arm AEN. Returns the
/// identity and the number of pairs granted.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, want: u16) -> (ControllerIdentity, u16) {
    sim.run(ctrl.enable(sim)).expect("enable");
    let mut idbuf = sim.alloc(4096, 4096);
    let id = sim
        .run(ctrl.identify_controller(sim, &mut idbuf))
        .expect("identify");
    let granted = sim
        .run(ctrl.set_io_queue_count(sim, want))
        .expect("set queue count");
    sim.run(ctrl.configure_async_events(sim)).expect("aen");
    (id, granted)
}

/// Allocate memory for and create I/O queue pair `qid` with vector `qid`.
pub fn make_pair(sim: &S, ctrl: &mut Ctrl, qid: u16, depth: Option<u32>) -> Pair {
    let mut geo = ctrl.geometry();
    if let Some(d) = depth {
        geo = geo.with_depth(d);
    }
    let align = ctrl.page_size().bytes();
    let sq = sim.alloc(geo.sq_bytes(), align);
    let cq = sim.alloc(geo.cq_bytes(), align);
    let mut pair = IoQueuePair::new(qid, sq, cq, ctrl.mmio_handle(), &geo).expect("pair");
    sim.run(ctrl.create_io_queue_pair(sim, &mut pair, Some(qid)))
        .expect("create pair");
    pair
}

/// A data buffer plus a PRP list page, and the PRPs describing `len` bytes
/// of it starting at `offset`.
pub struct Transfer {
    pub data: SimDma<NvmeModel>,
    pub list: SimDma<NvmeModel>,
    pub prps: Prps,
}

pub fn transfer(sim: &S, offset: usize, len: usize) -> Transfer {
    let data = sim.alloc(offset + len, 4096);
    let mut list = sim.alloc(4 * 4096, 4096);
    let prps = build_contiguous_prps(
        PageSize::SHIFT_4K,
        data.bus_addr().offset(offset as u64),
        len,
        Some(&mut list),
    )
    .expect("prps");
    Transfer { data, list, prps }
}

/// Submit, let the model run, and collect every completion.
pub fn run_io(sim: &S, pair: &mut Pair, cmd: &nvme_spec::Sqe) -> Vec<Completion> {
    pair.submit(sim, cmd).expect("queue not full");
    sim.tick();
    pair.completions(sim).collect()
}

pub fn drain(sim: &S, pair: &mut Pair) -> Vec<Completion> {
    sim.tick();
    pair.completions(sim).collect()
}

pub fn read_cmd(nsid: u32, slba: u64, nlb: u32, prps: Prps) -> nvme_spec::Sqe {
    prps.apply(ReadWrite::new(nsid, slba, nlb).read().unwrap())
}

pub fn write_cmd(nsid: u32, slba: u64, nlb: u32, prps: Prps) -> nvme_spec::Sqe {
    prps.apply(ReadWrite::new(nsid, slba, nlb).write().unwrap())
}

pub fn assert_ok(c: &[Completion], cid: u16) {
    assert_eq!(c.len(), 1, "expected one completion, got {c:?}");
    assert_eq!(c[0].cid, cid);
    assert_eq!(c[0].status, Status::SUCCESS, "{:?}", c[0]);
}

#[allow(unused_imports)]
pub use sim::trace::find_write;

#[allow(unused_imports)]
pub use hw::time::ms;

/// Linux's configuration for the QEMU-like PCI id the model answers to.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(QEMU_ID)).expect("nvme binds every class-matched function")
}

/// [`config`] with `timeouts`' admin bound shortened to `admin`, for
/// tests that let commands time out.
pub fn fast(admin: Duration) -> Config {
    Config {
        timeouts: Timeouts {
            admin: Bound::new(admin, admin / 10),
            ..Timeouts::LINUX
        },
        ..config()
    }
}

pub fn assert_no_completions(sim: &S, pair: &mut Pair) {
    let c = drain(sim, pair);
    assert!(c.is_empty(), "unexpected completions {c:?}");
}
