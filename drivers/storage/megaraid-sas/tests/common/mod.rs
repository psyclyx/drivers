//! Shared scaffolding: a simulated world with the controller model, the
//! bring-up sequence of the crate docs, and an I/O helper.
#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::time::ms;
use hw::{Bound, DmaBuffer, PciId, PciKey, Segment};
use megaraid_sas::ctrl::{Config, Controller, Timeouts};
use megaraid_sas::io::{Completion, IoQueue, Request, Target, frame_pool_bytes};
use megaraid_sas::quirks::{LSI_LOGIC, id};
use megaraid_sas::wire::dcmd::LD_LIST_SIZE;
use megaraid_sas::wire::{CtrlInfo, TargetSet};
use megaraid_sas_model::{MegasasModel, ModelConfig};
use scsi::Command;
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<MegasasModel>;
pub type Ctrl = Controller<SimMmio<MegasasModel>, SimDma<MegasasModel>>;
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
