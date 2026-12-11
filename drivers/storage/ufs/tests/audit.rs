//! `probe` audits over the driver's own bring-up and I/O, and a surprise
//! removal at every register access of attach and bring-up.
//!
//! * Fences and syncs: the controller and device are brought up (legacy
//!   list and MCQ), a block is written and read back, LU0's unit
//!   descriptor is read, a logical unit reset goes through the UTMRL, and
//!   the controller is stopped; `probe::audit::fences` and
//!   `probe::audit::sync` must find nothing against [`ufs::regs::UFS`].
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
use probe::fault::{Faulty, GoneAfter, Plan};
use probe::{Stamped, audit, decode};
use scsi::Command;
use sim::{DMA_BASE, DmaBuffer, Sim};
use ufs::ctrl::{Controller, McqQueues};
use ufs::regs::UFS;
use ufs::{DevCmdSlot, HwQueue, Queue, Quirks, TaskList, TransferList, utmrl_bytes};
use ufs_model::{ModelConfig, UfsModel};

const BS: u32 = 4096;

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(UFS).span(t, from.saturating_sub(4), to));
}

fn check(t: &[Stamped]) {
    let unfenced: Vec<_> = audit::fences(t, UFS).collect();
    for u in &unfenced {
        show(t, u, u.dma, u.write);
    }
    let unsynced: Vec<_> = audit::sync(t, UFS).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(t, u, from, to);
    }
    assert_eq!(
        unfenced,
        [],
        "ufs: register writes not ordered after DMA writes"
    );
    assert_eq!(unsynced, [], "ufs: DMA accesses without cache maintenance");
}

/// Legacy: bring-up, a block written and read back the way a block layer
/// does it (synced for the device after filling, for the CPU before
/// reading), a descriptor read, an LU reset, stop.
#[test]
fn legacy_bring_up_io_and_stop_are_fenced_and_synced() {
    let (sim, mut ctrl, mut list, mut dev, mut tasks, _info) = ready(ModelConfig::default());
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 11);
    out.sync_for_device(0, 4096);
    let want = read_all(&out);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::write10(3, 1, false, BS),
        &[seg(&out)],
    );
    assert!(c.outcome(Quirks::NONE).is_good(), "{c:?}");
    let back = alloc(&sim, 4096);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::read10(3, 1, false, BS),
        &[seg(&back)],
    );
    assert!(c.outcome(Quirks::NONE).is_good(), "{c:?}");
    back.sync_for_cpu(0, 4096);
    assert_eq!(read_all(&back), want);

    sim.run(ctrl.read_unit_desc(&sim, &mut dev, &mut list, 0))
        .expect("unit descriptor");
    sim.run(ctrl.lu_reset(&sim, &mut tasks, 0))
        .expect("lu reset");
    sim.run(ctrl.stop(&sim)).expect("stop");
    check(&sim.records());
}

/// MCQ: the same over two hardware queues.
#[test]
fn mcq_bring_up_io_and_stop_are_fenced_and_synced() {
    let (sim, mut ctrl, mut qs, mut dev, _tasks, _info) = ready_mcq(ModelConfig::mcq(), 2, 8);
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 5);
    out.sync_for_device(0, 4096);
    let want = read_all(&out);
    let t = qs[1].reserve().unwrap();
    qs[1]
        .issue(
            &sim,
            t,
            0,
            &Command::write10(9, 1, false, BS),
            false,
            &[seg(&out)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[1], 1, ms(1));
    assert!(c[0].outcome(Quirks::NONE).is_good());
    let back = alloc(&sim, 4096);
    let t = qs[0].reserve().unwrap();
    qs[0]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(9, 1, false, BS),
            false,
            &[seg(&back)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[0], 1, ms(1));
    assert!(c[0].outcome(Quirks::NONE).is_good());
    back.sync_for_cpu(0, 4096);
    assert_eq!(read_all(&back), want);

    sim.run(ctrl.read_unit_desc(&sim, &mut dev, &mut qs[0], 0))
        .expect("unit descriptor");
    sim.run(ctrl.stop(&sim)).expect("stop");
    check(&sim.records());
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

/// Attach and bring up (legacy or MCQ) with the device gone after `k`
/// register accesses. Returns the outcome, the accesses made and the
/// reads lost.
fn removed_after(k: u64, mcq: bool) -> (Result<(), ufs::Error>, u64, u64, Vec<String>) {
    let model = if mcq {
        ModelConfig::mcq()
    } else {
        ModelConfig::default()
    };
    let sim = Sim::new(UfsModel::new(model), DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        Removal {
            gone: GoneAfter { accesses: k },
            lost_reads: Cell::new(0),
        },
    );
    let cfg = if mcq { mcq_config() } else { config() };
    let r = within(&sim, HANG, async {
        let mut ctrl = Controller::new(&regs, cfg)?;
        let n = ctrl.nutmrs();
        let mut tasks = TaskList::new(n, ctrl.quirks(), &regs, sim.alloc(utmrl_bytes(n), 1024))?;
        let mut dev = ctrl.dev_cmd_slot(sim.alloc(DevCmdSlot::<D>::BYTES, 128))?;
        if mcq {
            let mut qs = Vec::new();
            for i in 0..2u8 {
                let c = ctrl.mcq_queue_config(i, i * 8, 8, PRDT)?;
                let (sq, cq) = (sim.alloc(c.sq_bytes(), 1024), sim.alloc(c.cq_bytes(), 1024));
                qs.push(HwQueue::new(
                    c,
                    &regs,
                    sq,
                    cq,
                    sim.alloc(c.ucd_bytes(), 128),
                )?);
            }
            ctrl.bring_up(
                &sim,
                &mut McqQueues { queues: &mut qs },
                &mut dev,
                &mut tasks,
            )
            .await?;
        } else {
            let lc = ctrl.list_config(PRDT)?;
            let utrl = sim.alloc(lc.utrl_bytes(), 1024);
            let ucds = sim.alloc(lc.ucd_bytes(), 128);
            let mut list = TransferList::new(lc, &regs, utrl, ucds)?;
            ctrl.bring_up(&sim, &mut list, &mut dev, &mut tasks).await?;
        }
        Ok::<(), ufs::Error>(())
    });
    let r =
        r.unwrap_or_else(|| panic!("ufs: bring-up with the device gone after {k} accesses hung"));
    let logs = sim
        .logs()
        .into_iter()
        .map(|(l, m)| format!("{l:?} {m}"))
        .collect();
    (r, regs.accesses(), regs.plan().lost_reads.get(), logs)
}

fn sweep(mcq: bool) {
    let (r, clean, lost, _) = removed_after(u64::MAX, mcq);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 20, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost, logs) = removed_after(k, mcq);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "ufs: gone after {k} of {clean} accesses (mcq {mcq}): {e:?}\n{logs:#?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "ufs: gone after {k} of {clean} accesses (mcq {mcq}), {lost} reads of all ones, and Ok\n{logs:#?}"
            ),
        }
    }
}

#[test]
fn surprise_removal_during_legacy_bring_up_is_gone() {
    sweep(false);
}

#[test]
fn surprise_removal_during_mcq_bring_up_is_gone() {
    sweep(true);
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
