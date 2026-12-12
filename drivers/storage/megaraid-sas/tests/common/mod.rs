//! Shared scaffolding: a simulated world with the controller model, the
//! bring-up sequence of the crate docs, and an I/O helper.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::time::ms;
use hw::{Bound, DmaBuffer, PciId, PciKey, Segment};
use megaraid_sas::ctrl::{Config, Controller, Timeouts};
use megaraid_sas::io::{Completion, IoQueue, Request, Target, frame_pool_bytes};
use megaraid_sas::quirks::{LSI_LOGIC, id};
use megaraid_sas::transport::Mfi;
use megaraid_sas::wire::dcmd::LD_LIST_SIZE;
use megaraid_sas::wire::{CtrlInfo, TargetSet};
use megaraid_sas_model::{MegasasModel, ModelConfig};
use scsi::Command;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<MegasasModel>;
pub type Ctrl = Controller<Mfi<SimMmio<MegasasModel>, SimDma<MegasasModel>>>;
pub type Q = IoQueue<SimMmio<MegasasModel>, SimDma<MegasasModel>>;

/// QEMU's `megasas-gen2`.
pub const GEN2: PciId = PciId::new(LSI_LOGIC, id::SAS0079GEN2);

/// Linux's configuration for the gen2 id.
pub fn config() -> Config {
    Config::for_pci(PciKey::new(GEN2)).expect("megasas_pci_table binds 0079")
}

/// [`config`] with every bound short, for tests that let waits expire.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            fw_state: Bound::new(ms(500), ms(1)),
            polled: Bound::new(ms(500), ms(1)),
            fault_check: ms(10),
            reset_wait: Bound::new(ms(200), ms(5)),
            diag_settle: ms(1),
            diag_write_enable: Bound::new(ms(100), ms(1)),
            diag_reset_settle: ms(1),
            diag_reset: Bound::new(Duration::from_secs(5), ms(10)),
            ocr_settle: ms(10),
            ocr_quiesce: ms(20),
            kill_settle: ms(1),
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
    let sim = Sim::new(MegasasModel::new(m), DMA_BASE);
    let frame = sim.alloc(256, 256);
    let ctrl = Controller::new(sim.mmio(), frame, cfg).expect("attach");
    (sim, ctrl)
}

/// A queue of `slots` over fresh memory.
pub fn queue(sim: &S, ctrl: &Ctrl, slots: u32) -> Q {
    let geo = ctrl.geometry();
    let frames = sim.alloc(frame_pool_bytes(slots), 256);
    let reply = sim.alloc(geo.reply_queue_bytes(), 64);
    IoQueue::new(ctrl.mmio_handle(), frames, reply, &geo, slots).expect("queue")
}

/// What a bring-up found.
pub struct Up {
    pub q: Q,
    pub info: CtrlInfo,
    pub pds: TargetSet,
    pub lds: TargetSet,
}

/// The crate docs' probe sequence.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, slots: u32) -> Up {
    sim.run(ctrl.make_ready(sim)).expect("ready");
    let mut q = queue(sim, ctrl, slots);
    sim.run(ctrl.init_firmware(sim, q.reset())).expect("init");
    let mut buf = sim.alloc(LD_LIST_SIZE.max(8192), 4096);
    let info = sim.run(ctrl.ctrl_info(sim, &mut buf)).expect("ctrl info");
    ctrl.start(sim).expect("start");
    let pds = sim.run(ctrl.pd_list(sim, &mut buf)).expect("pd list");
    let lds = sim.run(ctrl.ld_list(sim, &mut buf)).expect("ld list");
    Up { q, info, pds, lds }
}

/// Let the model complete what is in flight and reap the queue.
pub fn reap(sim: &S, q: &mut Q) -> Vec<Completion> {
    sim.advance(Duration::from_millis(1));
    q.completions(sim).collect()
}

/// Submit `cmd` to `target` over `data` and wait for its completion.
pub fn run(sim: &S, q: &mut Q, target: Target, cmd: Command, data: &[Segment]) -> Completion {
    let tag = q
        .submit(
            sim,
            &Request {
                target,
                lun: 0,
                command: cmd,
                data,
            },
        )
        .expect("submit");
    let c = reap(sim, q);
    assert_eq!(c.len(), 1, "one completion: {c:?}");
    assert_eq!(c[0].tag, tag);
    c[0]
}

/// A buffer with `bytes` written and synced for the device.
pub fn filled(sim: &S, bytes: &[u8]) -> SimDma<MegasasModel> {
    let mut b = sim.alloc(bytes.len(), 4096);
    b.write_bytes(0, bytes);
    b.sync_for_device(0, bytes.len());
    b
}

/// Read back `len` bytes of `b` after the device wrote them.
pub fn contents(b: &SimDma<MegasasModel>, len: usize) -> Vec<u8> {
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

// ---------------------------------------------------------------------------
// Fusion
// ---------------------------------------------------------------------------

use megaraid_sas::FusionGeometry;
use megaraid_sas::fusion::{FusionQueue, FusionQueues, QueueShape};
use megaraid_sas::quirks::AdapterType;
use megaraid_sas::transport::{FIRST_QUEUE_SMID, FUSION_CONTROL_BYTES, Fusion, SMID_HEAD_BYTES};

pub type FCtrl = Controller<Fusion<SimMmio<MegasasModel>, SimDma<MegasasModel>>>;
pub type FQ = FusionQueue<SimMmio<MegasasModel>, SimDma<MegasasModel>>;

/// A device id of each Fusion generation.
pub fn fusion_id(a: AdapterType) -> PciId {
    PciId::new(
        LSI_LOGIC,
        match a {
            AdapterType::Thunderbolt => id::FUSION,
            AdapterType::Invader => id::INVADER,
            AdapterType::Ventura => id::VENTURA,
            AdapterType::Aero => 0x10e2,
            AdapterType::Mfi => id::SAS0079GEN2,
        },
    )
}

/// Linux's configuration for a Fusion generation.
pub fn fusion_config(a: AdapterType) -> Config {
    Config::for_pci(PciKey::new(fusion_id(a))).expect("megasas_pci_table binds it")
}

/// [`fusion_config`] with [`fast`]'s bounds.
pub fn fusion_fast(a: AdapterType) -> Config {
    Config {
        timeouts: fast().timeouts,
        ..fusion_config(a)
    }
}

/// A Fusion controller over the model. The request pool head is the last
/// allocation, so queue frames allocated next land at SMID 2 onwards.
#[allow(clippy::large_types_passed_by_value)]
pub fn fusion_world(m: ModelConfig, cfg: Config) -> (S, FCtrl) {
    let sim = Sim::new(MegasasModel::new(m), DMA_BASE);
    let control = sim.alloc(FUSION_CONTROL_BYTES, 4096);
    let head = sim.alloc(SMID_HEAD_BYTES, 256);
    let ctrl = Controller::fusion(sim.mmio(), head, control, cfg).expect("attach");
    (sim, ctrl)
}

/// Queues of `slots` each on reply queues `0..n`, placed after the pool
/// head (allocate nothing between `fusion_world`/`make_ready` and this).
pub fn fusion_queues(sim: &S, ctrl: &FCtrl, n: u8, slots: u32) -> Vec<FQ> {
    let geo = ctrl.geometry().expect("READY");
    let mut frames = Vec::new();
    let mut smid = FIRST_QUEUE_SMID;
    for _ in 0..n {
        let f = sim.alloc(FusionGeometry::frames_bytes(slots), 256);
        assert_eq!(f.bus_addr(), geo.frames_at(smid), "frames placed");
        frames.push(f);
        smid += slots as u16;
    }
    let replies: Vec<_> = (0..n)
        .map(|_| sim.alloc(geo.reply_queue_bytes(), 16))
        .collect();
    frames
        .into_iter()
        .zip(replies)
        .enumerate()
        .map(|(i, (f, r))| {
            let sgl = sim.alloc(FusionGeometry::sgl_bytes(slots), 64);
            let shape = QueueShape {
                msix: i as u8,
                slots,
                timeout_s: 90,
            };
            FusionQueue::new(ctrl.mmio_handle(), f, sgl, r, &geo, shape).expect("queue")
        })
        .collect()
}

/// What a Fusion bring-up found.
pub struct FUp {
    pub qs: Vec<FQ>,
    pub info: CtrlInfo,
    pub pds: TargetSet,
    pub lds: TargetSet,
}

/// The crate docs' Fusion probe sequence with `n` reply queues.
pub fn fusion_bring_up(sim: &S, ctrl: &mut FCtrl, n: u8, slots: u32) -> FUp {
    sim.run(ctrl.make_ready(sim)).expect("ready");
    let mut qs = fusion_queues(sim, ctrl, n, slots);
    let mut all = FusionQueues::new(&mut qs, true);
    sim.run(ctrl.init_firmware(sim, all.reset()))
        .expect("IOC INIT");
    all.set_atomic(ctrl.atomic_descriptors());
    let mut buf = sim.alloc(LD_LIST_SIZE.max(8192), 4096);
    let info = sim.run(ctrl.ctrl_info(sim, &mut buf)).expect("ctrl info");
    ctrl.start(sim).expect("start");
    let pds = sim.run(ctrl.pd_list(sim, &mut buf)).expect("pd list");
    let lds = sim.run(ctrl.ld_list(sim, &mut buf)).expect("ld list");
    FUp { qs, info, pds, lds }
}

/// Submit on `q` and wait for its completion.
pub fn frun(sim: &S, q: &mut FQ, target: Target, cmd: Command, data: &[Segment]) -> Completion {
    let tag = q
        .submit(
            sim,
            &Request {
                target,
                lun: 0,
                command: cmd,
                data,
            },
        )
        .expect("submit");
    sim.advance(Duration::from_millis(1));
    let c: Vec<_> = q.completions(sim).collect();
    assert_eq!(c.len(), 1, "one completion: {c:?}");
    assert_eq!(c[0].tag, tag);
    c[0]
}
