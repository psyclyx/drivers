//! `probe` audits over the driver's own bring-up and I/O, and a surprise
//! removal at every register access of attach and bring-up.
//!
//! * Fences and syncs: the controller is brought up, an I/O queue pair is
//!   created, a block is written and read back; `probe::audit::fences` and
//!   `probe::audit::sync` must find nothing against [`nvme::regs::NVME`].
//! * Removal: the register block is wrapped in `probe::Faulty` with
//!   `GoneAfter { accesses: k }` for every `k` up to the access count of a
//!   clean bring-up. Every run must end in `Error::Gone` (or `Ok` when the
//!   only accesses lost were writes the driver never needed to read back),
//!   within a bounded virtual time, without a panic.

mod common;

use core::cell::Cell;
use core::time::Duration;

use common::*;
use hw::Kind;
use hw::regmap::Width;
use nvme::ctrl::Controller;
use nvme::io::IoQueuePair;
use nvme::prp::{PageSize, build_contiguous_prps};
use nvme::regs::NVME;
use nvme_model::{ModelConfig, NvmeModel};
use probe::fault::{Faulty, GoneAfter, Plan};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(NVME).span(t, from.saturating_sub(4), to));
}

/// Bring-up, an I/O pair, a block written and read back the way a block
/// layer does it (data synced for the device after filling, for the CPU
/// before reading), then the pair deleted and the controller shut down.
fn scenario() -> Vec<Stamped> {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);

    let mut t = transfer(&sim, 0, 512);
    let block: Vec<u8> = (0..512u32).map(|i| (i * 7) as u8).collect();
    t.data.write_bytes(0, &block);
    t.data.sync_for_device(0, 512);
    assert_ok(
        &run_io(&sim, &mut pair, &write_cmd(1, 5, 1, t.prps).with_cid(1)),
        1,
    );

    let back = transfer(&sim, 0, 512);
    assert_ok(
        &run_io(&sim, &mut pair, &read_cmd(1, 5, 1, back.prps).with_cid(2)),
        2,
    );
    back.data.sync_for_cpu(0, 512);
    let mut got = vec![0u8; 512];
    back.data.read_bytes(0, &mut got);
    assert_eq!(got, block);

    sim.run(ctrl.delete_io_queue_pair(&sim, &mut pair))
        .expect("delete pair");
    sim.run(ctrl.shutdown(&sim)).expect("shutdown");
    sim.records()
}

#[test]
fn bring_up_io_and_shutdown_are_fenced() {
    let t = scenario();
    let unfenced: Vec<_> = audit::fences(&t, NVME).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "nvme: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_io_and_shutdown_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, NVME).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "nvme: DMA accesses without cache maintenance");
}

/// `GoneAfter` that also counts the reads the vanished device answered
/// (with all ones): a run that lost none may legitimately succeed.
struct Removal {
    gone: GoneAfter,
    lost_reads: Cell<u64>,
}

impl Plan for Removal {
    fn read(&self, n: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        if n >= self.gone.accesses {
            self.lost_reads.set(self.lost_reads.get() + 1);
        }
        self.gone.read(n, offset, width, device)
    }
    fn write(&self, n: u64, offset: usize, width: Width, value: u64) -> Option<u64> {
        self.gone.write(n, offset, width, value)
    }
}

/// Every bound a bring-up can wait on is far below this; a run that
/// outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

/// Attach, enable, identify, negotiate queues, arm AEN and create an I/O
/// pair with the device gone after `k` register accesses. Returns the
/// outcome, the accesses made and the reads lost.
fn removed_after(k: u64) -> (Result<(), nvme::Error>, u64, u64) {
    let sim = Sim::new(NvmeModel::new(ModelConfig::default()), DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        Removal {
            gone: GoneAfter { accesses: k },
            lost_reads: Cell::new(0),
        },
    );
    let cfg = config();
    let depth = cfg.admin_queue_depth as usize;
    let align = 1u64 << cfg.page_shift;
    let r = within(&sim, HANG, async {
        let asq = sim.alloc(depth * 64, align);
        let acq = sim.alloc(depth * 16, align);
        let mut ctrl = Controller::new(&regs, asq, acq, cfg)?;
        ctrl.enable(&sim).await?;
        let mut id = sim.alloc(4096, 4096);
        ctrl.identify_controller(&sim, &mut id).await?;
        ctrl.set_io_queue_count(&sim, 1).await?;
        ctrl.configure_async_events(&sim).await?;
        let geo = ctrl.geometry();
        let page = ctrl.page_size().bytes();
        let (sq, cq) = (
            sim.alloc(geo.sq_bytes(), page),
            sim.alloc(geo.cq_bytes(), page),
        );
        let mut pair = IoQueuePair::new(1, sq, cq, ctrl.mmio_handle(), &geo)?;
        ctrl.create_io_queue_pair(&sim, &mut pair, Some(1)).await?;
        // A first I/O proves the pair works; its doorbell is the last
        // access a clean run makes before polling.
        let data = sim.alloc(4096, 4096);
        let prps =
            build_contiguous_prps(PageSize::SHIFT_4K, data.bus_addr(), 512, nvme::prp::NoList)?;
        pair.submit(&sim, &read_cmd(1, 0, 1, prps).with_cid(9))
            .expect("empty queue");
        Ok(())
    });
    let r =
        r.unwrap_or_else(|| panic!("nvme: bring-up with the device gone after {k} accesses hung"));
    (r, regs.accesses(), regs.plan().lost_reads.get())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 20, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "nvme: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "nvme: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}

/// [`Sim::run`] with a deadline: `None` if `fut` is still pending when
/// virtual time passes `limit` (the driver would have hung).
fn within<F: Future>(sim: &S, limit: Duration, fut: F) -> Option<F::Output> {
    let deadline = sim.sleep(limit);
    sim.run(async {
        let mut fut = core::pin::pin!(fut);
        let mut deadline = core::pin::pin!(deadline);
        core::future::poll_fn(|cx| {
            if let core::task::Poll::Ready(v) = fut.as_mut().poll(cx) {
                return core::task::Poll::Ready(Some(v));
            }
            if deadline.as_mut().poll(cx).is_ready() {
                return core::task::Poll::Ready(None);
            }
            core::task::Poll::Pending
        })
        .await
    })
}
