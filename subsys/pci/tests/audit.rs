//! Surprise removal at every access of bring-up and of a driver's attach.
//!
//! The core does no DMA, so `probe::audit::{fences, sync}` have nothing to
//! check here (every access is a configuration read or write through the
//! ECAM window, or an MSI-X table store); the bring-up test below asserts
//! that, so a DMA path added later is audited from day one.
//!
//! The removal sweep wraps the ECAM window (and the MSI-X table, on one
//! shared access counter: one device leaving the bus) in `probe::Faulty`
//! with a plan that goes all ones after `k` accesses, for every `k` up to
//! the count of a clean run of
//!
//! * `Controller::bring_up` (enumerate, assign, program, enable bridges),
//!   then
//! * what an NVMe driver's probe does to its function: D0, memory decode,
//!   bus mastering, MSI-X, AER reporting (Linux `pci_enable_device()`,
//!   `pci_set_master()`, `pci_alloc_irq_vectors()`, `pci_aer_init()`).
//!
//! Enumeration cannot tell a removed function from an empty slot (Linux
//! `pci_bus_read_dev_vendor_id()` reads both as absent), so bring-up may
//! succeed with fewer functions; what it must never do is record a
//! function or a BAR that is not there. Every step after it that reads
//! all ones must say `Gone`. Nothing may panic or hang.

mod common;

use core::cell::Cell;
use core::time::Duration;

use common::*;
use hw::regmap::Width;
use hw::{ArrayMmio, Kind, MsiMsg, MsixTable};
use pci::bus::{Bdf, ConfigSpace, Ecam};
use pci::ctrl::Controller;
use pci::topology::{Bar, Function};
use pci::wire::pm::PowerState;
use pci_model::ModelConfig;
use probe::fault::{Faulty, Plan};
use probe::{Record, audit};
use sim::{DMA_BASE, Sim};

#[test]
fn bring_up_does_no_dma_and_is_trivially_fenced() {
    let (sim, _ctrl, _ids, _topo) = std_world();
    let t = sim.records();
    assert!(t.iter().all(|s| !matches!(s.record, Record::Dma(_))));
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    assert_eq!(audit::sync(&t, &[]).count(), 0);
}

/// All ones after `at` accesses, counted across every wrapper sharing
/// this plan; counts the reads the vanished device answered.
struct Removal {
    at: u64,
    n: Cell<u64>,
    lost_reads: Cell<u64>,
}

impl Removal {
    fn new(at: u64) -> Self {
        Self {
            at,
            n: Cell::new(0),
            lost_reads: Cell::new(0),
        }
    }
    fn tick(&self) -> bool {
        let n = self.n.get();
        self.n.set(n + 1);
        n >= self.at
    }
}

impl Plan for Removal {
    fn read(&self, _: u64, _: usize, width: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.tick() {
            self.lost_reads.set(self.lost_reads.get() + 1);
            match width {
                Width::W8 => 0xff,
                Width::W16 => 0xffff,
                Width::W32 => 0xffff_ffff,
                Width::W64 => u64::MAX,
            }
        } else {
            device()
        }
    }
    fn write(&self, _: u64, _: usize, _: Width, value: u64) -> Option<u64> {
        (!self.tick()).then_some(value)
    }
}

/// What enumeration learns about a function, without the addresses and
/// bus numbers assignment chooses.
fn shape(f: &Function) -> impl PartialEq + core::fmt::Debug {
    let bars = f.bars.map(|b| match b {
        Bar::Res(r) => Some((r.kind, r.size)),
        Bar::Unused | Bar::UpperHalf => None,
    });
    (
        f.header.id,
        f.header.class,
        f.header.header_type,
        f.header.multifunction,
        f.header.subsystem,
        bars,
        f.rom.map(|r| r.res.size),
        f.pcie,
        f.cfg_size,
        f.caps,
        f.mpss,
        f.bridge.map(|b| (b.io_window, b.pref_window, b.hotplug)),
    )
}

const HANG: Duration = Duration::from_secs(600);

struct Run {
    /// Bring-up's outcome and the shapes of the functions it recorded.
    bring_up: Result<Vec<String>, pci::Error>,
    /// The attach's outcome, if the NVMe endpoint was found.
    attach: Option<Result<(), pci::Error>>,
    /// Reads lost during the attach.
    attach_lost: u64,
    accesses: u64,
}

fn run(k: u64) -> Run {
    let (m, _) = std_model(ModelConfig::default());
    let len = m.ecam_len();
    let sim = Sim::new(m, DMA_BASE);
    let plan = Removal::new(k);
    let ecam = Ecam::with_len(Faulty::new(sim.mmio(), &plan), len);
    let ctrl = Controller::new(&ecam, config()).expect("attach touches nothing");
    let table_regs = ArrayMmio::<32>::new();
    let table_regs = Faulty::new(&table_regs, &plan);
    let mut topo = Topo::new();
    let bring_up = within(&sim, HANG, ctrl.bring_up(&sim, &mut topo))
        .unwrap_or_else(|| panic!("pci: bring-up with the device gone after {k} accesses hung"));
    let bring_up = bring_up.map(|_| topo.iter().map(|f| format!("{:?}", shape(f))).collect());
    let mut attach = None;
    let before = plan.lost_reads.get();
    if bring_up.is_ok()
        && let Some(f) = topo.find_bdf(Bdf::new(4, 0, 0))
    {
        let d = ctrl.device(f);
        let r = within(&sim, HANG, async {
            d.set_power_state(&sim, PowerState::D0).await?;
            d.enable(true, false);
            d.set_master(true);
            let cap = d.msix_cap()?;
            let table = MsixTable::new(&table_regs, cap.table_size.min(8));
            d.msix_enable(
                &table,
                &[MsiMsg {
                    address: 0xfee0_0000,
                    data: 0x40,
                }],
            )?;
            d.aer_enable_reporting()
        })
        .unwrap_or_else(|| panic!("pci: attach with the device gone after {k} accesses hung"));
        attach = Some(r);
    }
    Run {
        bring_up,
        attach,
        attach_lost: plan.lost_reads.get() - before,
        accesses: plan.n.get(),
    }
}

#[test]
fn surprise_removal_during_bring_up_and_attach() {
    let clean = run(u64::MAX);
    let shapes = clean.bring_up.clone().expect("clean bring-up");
    assert_eq!(clean.attach, Some(Ok(())));
    let total = clean.accesses;
    assert!(total > 100, "{total} accesses");
    for k in 0..total {
        let r = run(k);
        match &r.bring_up {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "pci: gone after {k}/{total}: {e:?}"),
            Ok(found) => {
                for s in found {
                    assert!(
                        shapes.contains(s),
                        "pci: gone after {k}/{total}: recorded a function that is not there: {s}"
                    );
                }
            }
        }
        match r.attach {
            Some(Err(e)) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "pci: attach gone after {k}/{total}: {e:?}"
            ),
            Some(Ok(())) => assert_eq!(
                r.attach_lost, 0,
                "pci: attach gone after {k}/{total} lost {} reads and returned Ok",
                r.attach_lost
            ),
            None => {}
        }
    }
}

/// [`Sim::run`] with a deadline: `None` if `fut` is still pending when
/// virtual time passes `limit`.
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

/// A hotplug port that itself leaves (a Thunderbolt switch's downstream
/// port when the dock is unplugged) at access `k` of: attach the slot,
/// clear latched events, enable notification, power the slot off and on
/// again (`pcie_init()`, `pciehp_enable_slot()` after `remove_board()`).
fn slot_run(k: u64) -> (Result<(), pci::Error>, u64, u64) {
    let (m, ids) = std_model(ModelConfig::default());
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let _ = ids;
    let port = *topo.find_bdf(Bdf::new(0, 2, 0)).expect("slot port");
    let plan = Removal::new(k);
    let ecam = Ecam::with_len(
        Faulty::new(sim.mmio(), &plan),
        (ctrl.space().buses() as usize) << 20,
    );
    let r = within(&sim, HANG, async {
        let mut sp = pci::hotplug::SlotPort::new(
            ecam.function(port.bdf),
            port.pcie.expect("pcie"),
            *ctrl.timeouts(),
        )?;
        sp.init();
        sp.enable_notification(&sim, true).await?;
        sp.disable_slot(&sim).await?;
        let mut pfd = false;
        sp.enable_slot(&sim, &mut pfd).await
    })
    .unwrap_or_else(|| panic!("pci: slot with the port gone after {k} accesses hung"));
    (r, plan.n.get(), plan.lost_reads.get())
}

#[test]
fn surprise_removal_of_a_hotplug_port() {
    let (r, total, lost) = slot_run(u64::MAX);
    r.expect("clean slot cycle");
    assert!(total > 20, "{total} accesses");
    assert_eq!(lost, 0);
    for k in 0..total {
        match slot_run(k) {
            (Err(e), _, _) => {
                assert_eq!(
                    e.kind(),
                    Kind::Gone,
                    "pci: slot gone after {k}/{total}: {e:?}"
                );
            }
            (Ok(()), _, lost) => assert_eq!(
                lost, 0,
                "pci: slot gone after {k}/{total}, Ok with {lost} lost reads"
            ),
        }
    }
}

/// Regression (removal sweep): MSI-X programming and AER enabling on a
/// function that reads all ones returned `Ok` having written nothing.
#[test]
fn msix_and_aer_on_a_departed_function_are_gone() {
    let (sim, ctrl, _ids, topo) = std_world();
    let f = topo.find_bdf(Bdf::new(4, 0, 0)).expect("nvme");
    let ecam = Ecam::with_len(
        Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 0 }),
        (ctrl.space().buses() as usize) << 20,
    );
    let d = pci::Device::new(ecam.function(f.bdf), f, *ctrl.timeouts());
    let regs = ArrayMmio::<32>::new();
    let table = MsixTable::new(&regs, 8);
    let msg = MsiMsg {
        address: 0xfee0_0000,
        data: 0x40,
    };
    assert_eq!(d.msix_enable(&table, &[msg]), Err(pci::Error::Gone));
    assert_eq!(d.aer_enable_reporting(), Err(pci::Error::Gone));
    assert_eq!(
        sim.run(d.set_power_state(&sim, PowerState::D0)),
        Err(pci::Error::Gone)
    );
}
