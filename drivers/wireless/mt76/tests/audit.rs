//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up, a command and a data round trip.
//!
//! * Fences and syncs: bring-up (rings programmed, event buffers offered,
//!   the firmware downloaded through staging slots), a command and its
//!   answer, a frame out and its echo in, and stop must give no finding
//!   against [`mt76::regs::MT76`].
//! * Removal: BAR0 is wrapped in `probe::Faulty` with one shared
//!   `Removal::after(k)` for every `k` up to the clean run's access count;
//!   the controller and both data rings use it. Each run, under
//!   `Sim::run_within`, ends `Gone`, or `Ok` having lost no read.

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use hw::regmap::Width;
use hw::{DmaBuffer, Kind, Mmio, Segment};
use mt76::ctrl::{Controller, Firmware};
use mt76::queue::{RxRing, TxRing};
use mt76::regs::MT76;
use mt76::wire::mcu::Cmd;
use mt76_model::{ModelConfig, Mt76Model, firmware_files, pci_config};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

/// What the scenario returns: the register value read through the
/// firmware and the echoed frame.
type Up = (u32, Vec<u8>);

/// Bring-up, `CE_QUERY(REG_READ)`, a two-segment frame out and back, stop.
async fn scenario<M: Mmio + Clone>(sim: &S, regs: M) -> mt76::Result<Up> {
    let mcfg = ModelConfig::default();
    let config = config_for(&mcfg);
    let bufs = mcu_buffers(sim, &config.geometry, true);
    let mut ctrl = Controller::new(regs.clone(), bufs, config)?;
    ctrl.init_pci(&pci_config(&mcfg));
    let l = config.chip.layout;
    let mut tx = TxRing::new(
        sim.alloc(TX_COUNT as usize * 16, 16),
        regs.clone(),
        l.tx_data.regs(),
        TX_COUNT,
    )?;
    let mut rx = RxRing::new(
        sim.alloc(RX_COUNT as usize * 16, 16),
        regs.clone(),
        l.rx_data.regs(),
        RX_COUNT,
    )?;
    let rx_bufs = sim.alloc(RX_COUNT as usize * RX_BUF as usize, 16);
    let (patch, ram) = firmware_files();
    let fw = Firmware {
        patch: &patch,
        ram: &ram,
    };
    ctrl.start(sim, &mut tx, &mut rx, &fw).await?;
    for i in 0..4u32 {
        let seg = Segment::new(rx_bufs.bus_addr_at(i as usize * RX_BUF as usize), RX_BUF);
        rx.post(seg)?;
    }
    rx.kick(sim);
    let (v, _) = ctrl
        .mcu(sim, Cmd::REG_READ, &[4, 0, 0, 0, 0, 0, 0, 0], &mut |_| {})
        .await?;

    // A frame: a descriptor-sized header and a payload, in DMA memory the
    // caller filled and synced, as the MAC layer would.
    let mut hdr = sim.alloc(64, 4);
    hdr.write_bytes(0, &[0x11; 64]);
    hdr.sync_for_device(0, 64);
    let mut body = sim.alloc(500, 4);
    let payload: Vec<u8> = (0..500u32).map(|i| i as u8).collect();
    body.write_bytes(0, &payload);
    body.sync_for_device(0, 500);
    let tok = tx.push(&[
        Segment::new(hdr.bus_addr(), 64),
        Segment::new(body.bus_addr(), 500),
    ])?;
    tx.kick(sim);
    let mut echoed = Vec::new();
    for _ in 0..1000 {
        sim.sleep(Duration::from_micros(10)).await;
        let r = tx.reclaim()?;
        let _ = r.covers(tok.last);
        if let Some(f) = rx.take(sim) {
            let off = f.slot.0 as usize * RX_BUF as usize;
            let n = f.done.len as usize;
            rx_bufs.sync_for_cpu(off, n);
            echoed = vec![0u8; n];
            rx_bufs.read_bytes(off, &mut echoed);
            break;
        }
    }
    ctrl.stop(sim, &mut tx, &mut rx).await?;
    Ok((v, echoed))
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(MT76).span(t, from.saturating_sub(4), to));
}

#[test]
fn bring_up_command_and_data_pass_the_fence_and_sync_audits() {
    let sim = Sim::new(Mt76Model::new(ModelConfig::default()), DMA_BASE);
    let (v, echoed) = sim.run(scenario(&sim, sim.mmio())).unwrap();
    assert_eq!(v, 4 ^ 0x5a5a_5a5a);
    assert_eq!(echoed.len(), 564);
    assert_eq!(&echoed[..64], &[0x11; 64]);
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, MT76).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "mt76: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, MT76).collect();
    for u in &unsynced {
        eprintln!("{u}");
    }
    assert_eq!(unsynced, [], "mt76: DMA accesses without cache maintenance");
}

/// Records the offset of every read made after the removal (the reads
/// the shared [`Removal`] answers with all ones).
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

/// Far beyond every bound the scenario waits under: a run that outlives
/// it is a hang.
const HANG: Duration = Duration::from_secs(60);

fn removed_after(k: u64) -> (mt76::Result<Up>, u64, Vec<usize>) {
    let sim = Sim::new(Mt76Model::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = sim
        .run_within(HANG, scenario(&sim, &regs))
        .unwrap_or_else(|| panic!("mt76: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

/// Findings it pinned: a removal during `stop` used to surface as the
/// ignored idle-poll timeout; `stop` now reports `Gone` before ignoring.
#[test]
fn surprise_removal_at_every_access_is_gone() {
    let (clean, n, lost) = removed_after(u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 200, "the scenario made {n} accesses");
    eprintln!("mt76: the clean scenario makes {n} register accesses");
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(lost, [], "gone after {k} of {n}: Ok having read all ones");
                assert_eq!(v, clean, "gone after {k}: Ok, differently");
                finished += 1;
            }
        }
    }
    // Only removals after the last read may go unnoticed.
    assert!(finished <= 8, "{finished} runs finished");
}
