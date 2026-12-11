//! `probe` audits over the driver's own bring-up and I/O, and a surprise
//! removal at every register access of attach and bring-up.
//!
//! * Fences and syncs: HBA handoff and reset, port init, link reset,
//!   IDENTIFY, configure, then a DMA and an NCQ write each read back;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`ahci::regs::AHCI`].
//! * Removal: the register block is wrapped in `probe::Faulty` with
//!   `GoneAfter { accesses: k }` for every `k` up to the access count of a
//!   clean bring-up. Every run must end in `Error::Gone` (or `Ok` when the
//!   only accesses lost were writes), within a bounded virtual time,
//!   without a panic.

mod common;

use core::cell::Cell;
use core::time::Duration;

use ahci::ctrl::{Controller, Debounce};
use ahci::port::{Port, Segment};
use ahci::quirks;
use ahci::regs::AHCI;
use ahci::wire::ata;
use ahci_model::{AhciModel, ModelConfig};
use common::*;
use hw::Kind;
use hw::regmap::Width;
use probe::fault::{Faulty, GoneAfter, Plan};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(AHCI).span(t, from.saturating_sub(12), to)
    );
}

/// Bring-up, then a DMA write and an NCQ write each read back the way a
/// block layer does it (synced for the device after filling, for the CPU
/// before reading).
fn scenario() -> Vec<Stamped> {
    let (sim, _ctrl, mut port, _id, dev) = ready(ModelConfig::default());
    assert!(dev.ncq);
    let mut wbuf = alloc(&sim, 4096);
    let rbuf = alloc(&sim, 4096);
    let w = [Segment::new(wbuf.bus_addr(), 4096)];
    let r = [Segment::new(rbuf.bus_addr(), 4096)];

    fill(&mut wbuf, 7);
    let expect = read_all(&wbuf);
    wbuf.sync_for_device(0, 4096);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::write_dma(100, 8, dev.lba48).unwrap(),
        &w,
    ));
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_dma(100, 8, dev.lba48).unwrap(),
        &r,
    ));
    rbuf.sync_for_cpu(0, 4096);
    assert_eq!(read_all(&rbuf), expect);

    fill(&mut wbuf, 9);
    let expect = read_all(&wbuf);
    wbuf.sync_for_device(0, 4096);
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::write_fpdma(300, 8, false).unwrap(),
        &w,
    ));
    assert_ok(run_cmd(
        &sim,
        &mut port,
        &ata::read_fpdma(300, 8).unwrap(),
        &r,
    ));
    rbuf.sync_for_cpu(0, 4096);
    assert_eq!(read_all(&rbuf), expect);
    sim.records()
}

#[test]
fn bring_up_and_io_are_fenced() {
    let t = scenario();
    let unfenced: Vec<_> = audit::fences(&t, AHCI).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "ahci: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_and_io_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, AHCI).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "ahci: DMA accesses without cache maintenance");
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

/// Every bound a bring-up can wait on (with Linux's timeouts) is far
/// below this; a run that outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

/// Attach, hand off, reset the HBA, init port 0, reset the link, identify
/// and configure the device, with the device gone after `k` register
/// accesses. Linux's timeouts, not the shortened test ones, so the bounds
/// are the real ones. Returns the outcome, the accesses made and the
/// reads lost.
fn removed_after(k: u64) -> (Result<(), ahci::Error>, u64, u64) {
    let sim = Sim::new(AhciModel::new(ModelConfig::default()), DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        Removal {
            gone: GoneAfter { accesses: k },
            lost_reads: Cell::new(0),
        },
    );
    let cfg = ahci::ctrl::Config::for_pci(quirks::PciKey::new(quirks::QEMU_ICH9)).unwrap();
    let r = within(&sim, HANG, async {
        let ctrl = Controller::new(&regs, cfg)?;
        ctrl.bios_handoff(&sim).await?;
        ctrl.reset(&sim).await?;
        let pcfg = ctrl.port_config_with(0, 16)?;
        let l = pcfg.layout;
        let (list, fis, tables) = (
            sim.alloc(l.cmd_list_bytes(), 1024),
            sim.alloc(l.rx_fis_bytes(), 256),
            sim.alloc(l.cmd_tables_bytes(), 128),
        );
        let mut port = Port::new(pcfg, &regs, list, fis, tables)?;
        port.init(&sim).await?;
        let class = port.reset_link(&sim, Debounce::Normal).await?;
        let mut id = sim.alloc(512, 512);
        let identity = port.identify(&sim, &mut id, class).await?;
        port.configure(&sim, &identity, quirks::vendor::INTEL)
            .await?;
        Ok::<(), ahci::Error>(())
    });
    let r =
        r.unwrap_or_else(|| panic!("ahci: bring-up with the device gone after {k} accesses hung"));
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
                "ahci: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "ahci: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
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
