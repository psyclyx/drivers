//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up.
//!
//! * Fences and syncs: the whole bring-up (PCIe reset, MHI boot, QMI, CE
//!   setup, HTC, WMI) and a WMI command round trip, against the crate's
//!   map (`ath11k::regs::ATH11K`; MHI's own registers are not in it, so
//!   every write to them counts as a doorbell) must leave no findings.
//! * Removal: BAR0 is wrapped in `probe::Faulty` with a shared
//!   `Removal::after(k)`; every run under `Sim::run_within` ends `Gone`,
//!   or `Ok` having lost no read.

#![allow(clippy::many_single_char_names, clippy::large_types_passed_by_value)]

mod common;

use core::cell::RefCell;
use core::time::Duration;

use ath11k::ce::ring_bytes;
use ath11k::ctrl::Controller;
use ath11k::hal::CeRing;
use ath11k::htc::Htc;
use ath11k::link::Link;
use ath11k::qmi_link::{QmiLink, SCRATCH, SLOT};
use ath11k::quirks::HwRev;
use ath11k::regs::ATH11K;
use ath11k::{Error, Rx};
use ath11k_model::{Ath11kModel, pci_config};
use common::*;
use hw::regmap::Width;
use hw::{Kind, Mmio};
use mhi::host::{CMD_ELEMENTS, CtxLayout};
use mhi::ring::{ring_align, ring_bytes as mhi_ring_bytes};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

/// The bring-up and one WMI round trip, over any register handle.
async fn scenario<M: Mmio + Clone>(
    sim: &S,
    ctrl: &mut Controller<M, Dma, 2>,
    fw: &mut Fw,
) -> Result<[u8; 6], Error> {
    let mc = sim.with_device(|d, _| d.config().clone());
    ctrl.init_pci(&pci_config(&mc));
    ctrl.identify(sim)?;
    ctrl.power_up(sim, &mut fw.image()).await?;
    let chip = ctrl.chip().unwrap();
    let t = ctrl.config().mhi.controller;
    let n = t.channel(20).unwrap().num_elements;
    let ring = || sim.alloc(mhi_ring_bytes(n), ring_align(n));
    let pool = || sim.alloc(SLOT * n as usize, 64);
    let mut q = QmiLink::new(
        t,
        ring(),
        ring(),
        pool(),
        pool(),
        SLOT,
        chip.qmi_service_ins_id,
    )?;
    let mut scratch = vec![0u8; SCRATCH];
    ctrl.qmi_bring_up(sim, &mut q, &mut fw.files.fw(), &mut scratch)
        .await?;
    let mut l = Link::new(Htc::new(chip, 1)?);
    for (ce, a) in chip.host_ce.iter().enumerate() {
        let ce = ce as u8;
        if a.src_nentries != 0 {
            let n = a.src_nentries.next_power_of_two();
            let staging = (sim.alloc(n as usize * 2048, 8), 2048);
            l.add_tx(ctrl.tx_pipe(
                sim,
                ce,
                sim.alloc(ring_bytes(CeRing::Src, n), 8),
                Some(staging),
            )?);
        }
        if a.dest_nentries != 0 {
            let n = a.dest_nentries.next_power_of_two();
            let dst = sim.alloc(ring_bytes(CeRing::Dst, n), 8);
            let st = sim.alloc(ring_bytes(CeRing::Status, n), 8);
            let pool = sim.alloc(n as usize * a.src_sz_max as usize, 8);
            l.add_rx(ctrl.rx_pipe(sim, ce, dst, st, pool)?);
        }
    }
    let mut buf = vec![0u8; 4096];
    let eid = ctrl.htc_bring_up(sim, &mut l, &mut buf).await?;
    let mut ignore = |_: Rx, _: &[u8]| {};
    let ready = ctrl
        .wmi_init(sim, &mut l, eid, &[], &mut buf, &mut ignore)
        .await?;
    let m = ctrl.mmio().clone();
    l.wmi_send(
        sim,
        &m,
        eid,
        0x5001,
        &[(0x100, &[9, 9, 9, 9])],
        fast().wmi_send,
        &mut buf,
        &mut ignore,
    )
    .await?;
    l.wmi_event(sim, &m, 0x5001, fast().wmi_event, &mut buf, &mut ignore)
        .await?;
    Ok(ready.mac_addr)
}

fn new_sim(rev: HwRev) -> (S, ath11k::Config) {
    let cfg = model(rev);
    let config = config_for(&cfg);
    (Sim::new(Ath11kModel::new(cfg), DMA_BASE), config)
}

fn controller<M: Mmio + Clone>(sim: &S, mmio: M, config: ath11k::Config) -> Controller<M, Dma, 2> {
    let c = config.mhi.controller;
    let ctx = sim.alloc(CtxLayout::of(c).len, 64);
    let cmd = sim.alloc(mhi_ring_bytes(CMD_ELEMENTS), ring_align(CMD_ELEMENTS));
    let ers = core::array::from_fn(|i| {
        let n = c.events[i].num_elements;
        sim.alloc(mhi_ring_bytes(n), ring_align(n))
    });
    Controller::new(mmio, ctx, cmd, ers, config).unwrap()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(ATH11K).span(t, from.saturating_sub(6), to)
    );
}

fn audited(rev: HwRev) {
    let (sim, config) = new_sim(rev);
    let mut ctrl = controller(&sim, sim.mmio(), config);
    let mut fw = Fw::load(&sim);
    sim.run(scenario(&sim, &mut ctrl, &mut fw)).unwrap();
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, ATH11K).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "ath11k: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, ATH11K).collect();
    for u in &unsynced {
        eprintln!("{u:?}");
    }
    assert_eq!(
        unsynced,
        [],
        "ath11k: DMA accesses without cache maintenance"
    );
}

#[test]
fn qca6390_bring_up_passes_the_fence_and_sync_audits() {
    audited(HwRev::Qca6390Hw20);
}

#[test]
fn qcn9074_bring_up_passes_the_fence_and_sync_audits() {
    audited(HwRev::Qcn9074Hw10);
}

#[test]
fn wcn7850_bring_up_passes_the_fence_and_sync_audits() {
    audited(HwRev::Wcn7850Hw20);
}

#[test]
fn peach_bring_up_passes_the_fence_and_sync_audits() {
    audited(HwRev::PeachHw20);
}

/// Records the offset of every read made after the removal.
struct LostReads<'a> {
    removal: &'a Removal,
    at: RefCell<Vec<usize>>,
}

impl Plan for LostReads<'_> {
    fn read(&self, _: u64, offset: usize, _: Width, device: impl FnOnce() -> u64) -> u64 {
        if self.removal.is_gone() {
            self.at.borrow_mut().push(offset);
        }
        device()
    }
}

/// Far beyond every bound the scenario waits under.
const HANG: Duration = Duration::from_secs(120);

fn removed_after(rev: HwRev, k: u64) -> (Result<[u8; 6], Error>, u64, Vec<usize>) {
    let (sim, config) = new_sim(rev);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let mut ctrl = controller(&sim, &regs, config);
    let mut fw = Fw::load(&sim);
    let r = sim
        .run_within(HANG, scenario(&sim, &mut ctrl, &mut fw))
        .unwrap_or_else(|| panic!("ath11k: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

#[test]
fn surprise_removal_at_every_access_is_gone() {
    sweep(HwRev::Qca6390Hw20);
}

#[test]
fn surprise_removal_of_peach_at_every_access_is_gone() {
    sweep(HwRev::PeachHw20);
}

fn sweep(rev: HwRev) {
    let (clean, n, lost) = removed_after(rev, u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    eprintln!("ath11k: the clean scenario makes {n} register accesses");
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(rev, k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(lost, [], "gone after {k} of {n}: Ok having read all ones");
                assert_eq!(v, clean);
                assert!(k + 4 > n, "gone after {k} of {n}: finished early");
                finished += 1;
            }
        }
    }
    // Only a removal after the last read may go unnoticed: the scenario
    // ends with writes nothing reads back (the status-ring tail and the
    // receive replenish doorbells).
    assert!(finished <= 4, "{finished} runs finished");
}
