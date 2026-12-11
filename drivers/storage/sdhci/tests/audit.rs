//! `probe` audits over the driver's own bring-up and data path, and a
//! surprise removal at every register access of attach and bring-up.
//!
//! * Fences and syncs: host bring-up, SD attach, an ADMA2 write and
//!   read-back, and the same over SDMA on a host without an ADMA table;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`sdhci::regs::SDHCI`].
//! * Removal: the register block is wrapped in `probe::Faulty` with
//!   `GoneAfter { accesses: k }` for every `k` up to the access count of a
//!   clean attach (`add_host` + SD attach + one block read). Every run must
//!   end in `Error::Gone` (or `Ok` when the only accesses lost were writes
//!   the driver never needed to read back), within a bounded virtual time,
//!   without a panic.

mod common;

use core::cell::Cell;
use core::time::Duration;

use common::*;
use hw::Kind;
use hw::regmap::Width;
use probe::fault::{Faulty, GoneAfter, Plan};
use probe::{Stamped, audit, decode};
use sdhci::card;
use sdhci::regs::SDHCI;
use sdhci::{Controller, Segment};
use sdhci_model::{ModelConfig, SdhciModel, cap};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(SDHCI).span(t, from.saturating_sub(4), to)
    );
}

/// Write `n` blocks at `lba` and read them back, the way a block layer
/// does it: synced for the device after filling, for the CPU before reading.
fn round_trip(sim: &S, ctrl: &mut Ctrl, c: &card::Card, lba: u64, n: u16) {
    let len = usize::from(n) * 512;
    let mut w = alloc(sim, len);
    let want = fill(&mut w, u32::from(n));
    w.sync_for_device(0, len);
    let ws = [Segment::new(w.bus_addr(), len as u32)];
    sim.run(card::io::write(ctrl, sim, c, lba, n, &ws))
        .expect("write");
    let r = alloc(sim, len);
    let rs = [Segment::new(r.bus_addr(), len as u32)];
    sim.run(card::io::read(ctrl, sim, c, lba, n, &rs))
        .expect("read");
    r.sync_for_cpu(0, len);
    assert_eq!(read_all(&r), want);
}

/// ADMA2: host bring-up, SD attach, a multi-block round trip and a single
/// block one.
fn adma_scenario() -> Vec<Stamped> {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    assert!(ctrl.info().use_adma);
    round_trip(&sim, &mut ctrl, &c, 64, 16);
    round_trip(&sim, &mut ctrl, &c, 7, 1);
    sim.records()
}

/// SDMA: a host without 64-bit support and no ADMA table.
fn sdma_scenario() -> Vec<Stamped> {
    let model = ModelConfig {
        caps: ModelConfig::default().caps & !cap::BIT64,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_sdma(model, config());
    assert!(ctrl.info().use_sdma);
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .expect("attach");
    round_trip(&sim, &mut ctrl, &c, 100, 8);
    sim.records()
}

fn assert_fenced(t: &[Stamped]) {
    let unfenced: Vec<_> = audit::fences(t, SDHCI).collect();
    for u in &unfenced {
        show(t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "sdhci: register writes not ordered after DMA writes"
    );
}

fn assert_synced(t: &[Stamped]) {
    let unsynced: Vec<_> = audit::sync(t, SDHCI).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "sdhci: DMA accesses without cache maintenance"
    );
}

#[test]
fn adma_bring_up_and_io_are_fenced() {
    assert_fenced(&adma_scenario());
}

#[test]
fn adma_bring_up_and_io_are_synced() {
    assert_synced(&adma_scenario());
}

#[test]
fn sdma_bring_up_and_io_are_fenced() {
    assert_fenced(&sdma_scenario());
}

#[test]
fn sdma_bring_up_and_io_are_synced() {
    assert_synced(&sdma_scenario());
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

/// Every bound a bring-up can wait on (Linux's, not the scaled-down test
/// ones) is far below this; a run that outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

/// Which card a removal sweep brings up.
#[derive(Clone, Copy)]
enum Slot {
    /// An SD card (CMD8, ACMD41, SCR, CMD6).
    Sd,
    /// An eMMC device (CMD1, EXT_CSD, bus width switch).
    Emmc,
}

/// Attach, `add_host`, card attach and one block read with the device
/// gone after `k` register accesses, under Linux's own bounds. Returns the
/// outcome, the accesses made and the reads lost.
fn removed_after(slot: Slot, k: u64) -> (Result<(), sdhci::Error>, u64, u64) {
    let model = match slot {
        Slot::Sd => ModelConfig::default(),
        Slot::Emmc => with_card(sdhci_model::CardConfig::mmc(1 << 15)),
    };
    let sim = Sim::new(SdhciModel::new(model), DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        Removal {
            gone: GoneAfter { accesses: k },
            lost_reads: Cell::new(0),
        },
    );
    let mut cfg = sdhci::Config::for_pci(sdhci::quirks::sdhci_key(QEMU_SDHCI)).expect("class row");
    if let Slot::Emmc = slot {
        cfg.board.caps |= sdhci::HostCaps::BIT_DATA_8 | sdhci::HostCaps::NONREMOVABLE;
    }
    let r = within(&sim, HANG, async {
        let table = sim.alloc(4096, 4096);
        let mut ctrl = Controller::new(&regs, Some(table), cfg)?;
        ctrl.add_host(&sim).await?;
        let mut s = sim.alloc(512, 512);
        let c = match slot {
            Slot::Sd => card::sd::attach(&mut ctrl, &sim, &mut s).await?,
            Slot::Emmc => card::mmc::attach(&mut ctrl, &sim, &mut s).await?,
        };
        let r = sim.alloc(512, 4096);
        let rs = [Segment::new(r.bus_addr(), 512)];
        card::io::read(&mut ctrl, &sim, &c, 0, 1, &rs).await?;
        Ok::<(), sdhci::Error>(())
    });
    let r =
        r.unwrap_or_else(|| panic!("sdhci: bring-up with the device gone after {k} accesses hung"));
    (r, regs.accesses(), regs.plan().lost_reads.get())
}

fn check(slot: Slot, k: u64, clean: u64) {
    let (r, _, lost) = removed_after(slot, k);
    match r {
        Err(e) => assert_eq!(
            e.kind(),
            Kind::Gone,
            "sdhci: gone after {k} of {clean} accesses: {e:?}"
        ),
        Ok(()) => assert_eq!(
            lost, 0,
            "sdhci: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
        ),
    }
}

fn sweep(slot: Slot) {
    let (r, clean, lost) = removed_after(slot, u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 50, "bring-up made {clean} accesses");
    eprintln!("sdhci: clean bring-up makes {clean} register accesses");
    for k in 0..=clean {
        check(slot, k, clean);
    }
}

#[test]
fn surprise_removal_during_sd_bring_up_is_gone() {
    sweep(Slot::Sd);
}

#[test]
fn surprise_removal_during_emmc_bring_up_is_gone() {
    sweep(Slot::Emmc);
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

/// Regression: with a manual CMD23 (Auto CMD23 broken) the main command
/// went out after the CMD23 completed, through a path that programmed
/// `ADMA_ADDRESS` but never wrote the descriptor table, so the controller
/// walked whatever the previous request (or nothing) had left there.
/// Linux's `sdhci_send_command()` for the main command runs
/// `sdhci_prepare_data()`, which builds the table; the pure driver now
/// builds it once in `issue`, before any register write.
#[test]
fn manual_cmd23_with_adma_builds_the_table() {
    let mut cfg = config();
    cfg.board.quirks2 |= sdhci::Quirks2::ACMD23_BROKEN;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    assert!(ctrl.info().use_adma && !ctrl.info().auto_cmd23);
    bring_up(&sim, &mut ctrl);
    let mut s = scratch(&sim);
    let c = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut s))
        .expect("attach");
    assert!(c.can_cmd23(true));
    round_trip(&sim, &mut ctrl, &c, 0, 4);
    round_trip(&sim, &mut ctrl, &c, 32, 3);
    assert!(sim.with_device(|d, _| d.card().unwrap().seen[23]) >= 4);
    assert_fenced(&sim.records());
    assert_synced(&sim.records());
}

/// Regression: a successful data transfer read `COMMAND` on every
/// completion; Linux reads it only on a CRC error (`sdhci_data_irq()`'s
/// `&&`). One MMIO read less per request, and one fewer place an all-ones
/// read could be mistaken for data.
#[test]
fn successful_transfer_does_not_read_command() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    sim.clear_trace();
    let r = alloc(&sim, 1024);
    let rs = [Segment::new(r.bus_addr(), 1024)];
    sim.run(card::io::read(&mut ctrl, &sim, &c, 0, 2, &rs))
        .expect("read");
    let t = sim.records();
    assert_eq!(
        probe::query::reads(&t, sdhci::regs::COMMAND.offset).count(),
        0
    );
}

/// Regression: a voltage switch on a vanished controller reported
/// `VoltageSwitchFailed` (its `HOST_CONTROL2` read-back was all ones);
/// it is `Gone`.
#[test]
fn voltage_switch_on_a_vanished_controller_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|d, _| d.vanish());
    let r = sim.run(ctrl.start_signal_voltage_switch(&sim, sdhci::SignalVoltage::V330));
    assert_eq!(r, Err(sdhci::Error::Gone));
    assert!(ctrl.is_dead());
}

/// The device leaves the bus at the `nth` read (counting from 1) of
/// `offset`: that read and everything after it see all ones.
struct GoneAtRead {
    offset: usize,
    nth: Cell<u32>,
    gone: Cell<bool>,
}

impl Plan for GoneAtRead {
    fn read(&self, _: u64, offset: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        if offset == self.offset {
            self.nth.set(self.nth.get().saturating_sub(1));
            if self.nth.get() == 0 {
                self.gone.set(true);
            }
        }
        if self.gone.get() {
            probe::record::width_mask(width)
        } else {
            device()
        }
    }
    fn write(&self, _: u64, _: usize, _: Width, value: u64) -> Option<u64> {
        (!self.gone.get()).then_some(value)
    }
}

/// Regression: a command whose response registers read all ones (the
/// controller vanished between its interrupt and the response read)
/// completed `Ok` with an all-ones response, which SD attach then decoded
/// as a CSD and failed with `BadRegister(Csd)`. A response word of all
/// ones now makes the completion check `INT_STATUS`; all ones there too
/// is `Gone` (Linux `sdhci_irq()`'s `intmask == 0xffffffff`).
#[test]
fn all_ones_response_from_a_vanished_controller_is_gone() {
    let sim = Sim::new(SdhciModel::new(ModelConfig::default()), DMA_BASE);
    let regs = Faulty::new(
        sim.mmio(),
        GoneAtRead {
            // The second word of the second R2 response: CMD9's CSD (CMD2's
            // CID is the first), the last register read before the decode.
            offset: sdhci::regs::RESPONSE.offset + 4,
            nth: Cell::new(2),
            gone: Cell::new(false),
        },
    );
    let (mut ctrl, mut s) = (
        Controller::new(&regs, Some(sim.alloc(4096, 4096)), config()).expect("attach"),
        sim.alloc(512, 512),
    );
    let r = sim.run(async {
        ctrl.add_host(&sim).await?;
        card::sd::attach(&mut ctrl, &sim, &mut s).await.map(|_| ())
    });
    assert_eq!(r, Err(sdhci::Error::Gone));
    assert!(regs.plan().gone.get());
}
