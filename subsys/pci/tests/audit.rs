//! Surprise removal at every access of bring-up and of a driver's attach.
//!
//! The core does no DMA, so `probe::audit::{fences, sync}` have nothing to
//! check here (every access is a configuration read or write through the
//! ECAM window, or an MSI-X table store); the bring-up test below asserts
//! that, so a DMA path added later is audited from day one.
//!
//! The removal sweep wraps the ECAM window and the MSI-X table in
//! `probe::Faulty` over one `probe::fault::Removal` (a shared access
//! counter: one device leaving the bus) that goes all ones after `k`
//! accesses, for every `k` up to the count of a clean run of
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

use core::time::Duration;

use common::*;
use hw::{ArrayMmio, Kind, MsiMsg, MsixTable};
use pci::bus::{Bdf, ConfigSpace, Ecam};
use pci::ctrl::Controller;
use pci::regs::PCI_EXP_DEVCTL;
use pci::topology::{Bar, Function};
use pci::wire::pm::PowerState;
use pci_model::ModelConfig;
use probe::fault::{Faulty, Removal, Stuck};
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
    let plan = Removal::after(k);
    let ecam = Ecam::with_len(Faulty::new(sim.mmio(), &plan), len);
    let ctrl = Controller::new(&ecam, config()).expect("attach touches nothing");
    let table_regs = ArrayMmio::<32>::new();
    let table_regs = Faulty::new(&table_regs, &plan);
    let mut topo = Topo::new();
    let bring_up = sim
        .run_within(HANG, ctrl.bring_up(&sim, &mut topo))
        .unwrap_or_else(|| panic!("pci: bring-up with the device gone after {k} accesses hung"));
    let bring_up = bring_up.map(|_| topo.iter().map(|f| format!("{:?}", shape(f))).collect());
    let mut attach = None;
    let before = plan.lost_reads();
    if bring_up.is_ok()
        && let Some(f) = topo.find_bdf(Bdf::new(4, 0, 0))
    {
        let d = ctrl.device(f);
        let r = sim
            .run_within(HANG, async {
                d.set_power_state(&sim, PowerState::D0).await?;
                d.enable(true, false)?;
                d.set_master(true)?;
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
        attach_lost: plan.lost_reads() - before,
        accesses: plan.accesses(),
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
    let plan = Removal::after(k);
    let ecam = Ecam::with_len(
        Faulty::new(sim.mmio(), &plan),
        (ctrl.space().buses() as usize) << 20,
    );
    let r = sim
        .run_within(HANG, async {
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
    (r, plan.accesses(), plan.lost_reads())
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

/// Regression (Phase 5): `enable`, `set_master` and `intx` wrote an
/// all-ones `PCI_COMMAND` back with their bit changed (every decode,
/// SERR# and INTx-disable on, should the function answer again) and
/// returned as if it had worked; MPS/MRRS did the same to `DEVCTL`
/// (setting `BCR_FLR`). Each is now `Gone` with nothing written.
#[test]
fn command_register_rmw_on_an_all_ones_function_is_gone_and_writes_nothing() {
    let (sim, ctrl, ids, topo) = std_world();
    let f = topo.find_bdf(Bdf::new(4, 0, 0)).expect("nvme");
    let len = (ctrl.space().buses() as usize) << 20;
    let cmd = peek(&sim, ids.nvme, 4, 2);
    // The command register (and DEVCTL) read all ones; writes still land.
    let devctl = usize::from(f.pcie.expect("pcie").at(PCI_EXP_DEVCTL));
    let at = |reg: usize| (4 << 20) | reg;
    let stuck = (
        Stuck {
            offset: at(4),
            mask: 0xffff,
            value: 0xffff,
        },
        Stuck {
            offset: at(devctl),
            mask: 0xffff,
            value: 0xffff,
        },
    );
    let ecam = Ecam::with_len(Faulty::new(sim.mmio(), stuck), len);
    let d = pci::Device::new(ecam.function(f.bdf), f, *ctrl.timeouts());
    let devctl_before = peek(&sim, ids.nvme, devctl as u16, 2);
    assert_eq!(d.enable(true, true), Err(pci::Error::Gone));
    assert_eq!(d.set_master(false), Err(pci::Error::Gone));
    assert_eq!(d.intx(false), Err(pci::Error::Gone));
    assert_eq!(d.disable(), Err(pci::Error::Gone));
    assert_eq!(d.set_mps(128), Err(pci::Error::Gone));
    assert_eq!(d.set_readrq(128), Err(pci::Error::Gone));
    assert_eq!(peek(&sim, ids.nvme, 4, 2), cmd);
    assert_eq!(peek(&sim, ids.nvme, devctl as u16, 2), devctl_before);
}

/// A link wait on a port that left the bus is `Gone` at once, and (since
/// it became `wait::bit` over `ConfigMmio`) reports the wait as finding
/// the device gone, where it used to report the all-ones read as `Ready`.
#[test]
fn link_wait_on_a_departed_port_is_gone_at_once() {
    let (sim, ctrl, _ids, topo) = std_world();
    let f = topo.find_bdf(Bdf::new(3, 0, 0)).expect("downstream port");
    let ecam = Ecam::with_len(
        Faulty::new(sim.mmio(), probe::fault::GoneAfter { accesses: 0 }),
        (ctrl.space().buses() as usize) << 20,
    );
    let port = pci::Device::new(ecam.function(f.bdf), f, *ctrl.timeouts());
    let t0 = sim.now();
    assert_eq!(
        sim.run(port.wait_for_link(&sim, true)),
        Err(pci::Error::Gone)
    );
    assert_eq!(sim.run(port.retrain_link(&sim)), Err(pci::Error::Gone));
    assert_eq!(sim.now(), t0);
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.contains("LinkActive") && e.contains("found the device gone")),
        "{ev:?}"
    );
    assert!(!ev.iter().any(|e| e.contains("ready after")), "{ev:?}");
}

/// Regression (cohesion inbox): `SlotPort::check_link` treated an all-ones
/// `LNKSTA` (and the presence wait an all-ones `SLTSTA`) as "not yet", so a
/// hotplug port that left the bus waited out the whole link bound and
/// reported `LinkDown`. Both waits are `wait::bit` over `ConfigMmio` now:
/// `Gone` at once, the wait reported as finding the device gone.
#[test]
fn slot_link_check_on_a_departed_port_is_gone_at_once() {
    let (m, _ids) = std_model(ModelConfig::default());
    let (sim, ctrl) = world(m);
    let topo = bring_up(&sim, &ctrl);
    let port = *topo.find_bdf(Bdf::new(0, 2, 0)).expect("slot port");
    let sp = pci::hotplug::SlotPort::new(
        ctrl.function(port.bdf),
        port.pcie.expect("pcie"),
        *ctrl.timeouts(),
    )
    .expect("slot");
    sim.with_device(|d, _| d.vanish());
    let t0 = sim.now();
    assert_eq!(sim.run(sp.check_link(&sim)), Err(pci::Error::Gone));
    let spent = sim.now().since(t0);
    let t = ctrl.timeouts();
    assert!(
        spent < t.link.limit + t.link_settle + t.presence.poll,
        "waited {spent:?} on a port that is gone"
    );
    let ev = sim.events();
    assert!(
        ev.iter().any(|e| e.contains("found the device gone")),
        "{ev:?}"
    );
    assert!(!ev.iter().any(|e| e.contains("Ignored")), "{ev:?}");
}
