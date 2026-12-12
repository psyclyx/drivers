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
use hw::RegMap;
use hw::regmap::Width;
use hw::{DmaBuffer, Kind, Mmio, Segment};
use mt76::ctrl::{Controller, Firmware};
use mt76::queue::{Band1, RxRing, TxRing};
use mt76::regs::MT76;
use mt76::regs::ap::MT7915;
use mt76::wire::mcu::Cmd;
use mt76_model::{
    ModelConfig, Mt76Model, cb_firmware, firmware_files, pci_config, phy_firmware, wa_firmware,
};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

/// What the scenario returns: the register value read through the
/// firmware, the echoed frame, and band 1's echo (empty without band 1).
type Up = (u32, Vec<u8>, Vec<u8>);

/// Bring-up, `CE_QUERY(REG_READ)`, a two-segment frame out and back, stop.
/// With `dbdc` (MT7915 family): the second function paired when the model
/// has one, band 1's rings brought up, and a frame out and back on band 1
/// with its transmit-free event.
async fn scenario<M: Mmio + Clone>(
    sim: &S,
    regs: M,
    mcfg: ModelConfig,
    dbdc: bool,
) -> mt76::Result<Up> {
    let config = config_for(&mcfg);
    let bufs = mcu_buffers(sim, &config.geometry, config.chip);
    let mut ctrl = Controller::new(regs.clone(), bufs, config)?;
    ctrl.init_pci(&pci_config(&mcfg));
    if dbdc && mcfg.second_function {
        let hif2 = hw::Window::new(regs.clone(), mt76_model::HIF2_BAR);
        assert!(ctrl.pair_hif2(&hif2, 1)?);
    }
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
    let wa = wa_firmware();
    let (cb, phy) = (cb_firmware(), phy_firmware());
    let fw = Firmware {
        cb_patch: &cb,
        phy_ram: &phy,
        ..Firmware::with_wa(&patch, &ram, &wa)
    };
    let mut band1 = match ctrl.band1_layout() {
        Some(b) if dbdc => Some(Band1 {
            tx: TxRing::new(
                sim.alloc(TX_COUNT as usize * 16, 16),
                regs.clone(),
                b.tx.regs(),
                TX_COUNT,
            )?,
            rx: RxRing::new(
                sim.alloc(RX_COUNT as usize * 16, 16),
                regs.clone(),
                b.rx.regs(),
                RX_COUNT,
            )?,
        }),
        _ => None,
    };
    let b1_bufs = sim.alloc(4 * RX_BUF as usize, 16);
    ctrl.start(sim, &mut tx, &mut rx, band1.as_mut(), &fw)
        .await?;
    if let Some(b) = band1.as_mut() {
        for i in 0..4u32 {
            let seg = Segment::new(b1_bufs.bus_addr_at(i as usize * RX_BUF as usize), RX_BUF);
            b.rx.post(seg)?;
        }
        b.rx.kick(sim);
    }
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
    // Band 1: the payload out on its transmit ring, back on its receive
    // ring, and the WA's transmit-free event on MT_RXQ_BAND1_WA.
    let mut band1_echo = Vec::new();
    if let Some(b) = band1.as_mut() {
        let tok = b.tx.push(&[Segment::new(body.bus_addr(), 300)])?;
        b.tx.kick(sim);
        let mut freed = false;
        for _ in 0..1000 {
            sim.sleep(Duration::from_micros(10)).await;
            let _ = b.tx.reclaim()?.covers(tok.last);
            while let Some(ib) = ctrl.poll_mcu(sim) {
                freed |= matches!(ib, mt76::Inbound::Packet(_));
            }
            if band1_echo.is_empty()
                && let Some(f) = b.rx.take(sim)
            {
                let off = f.slot.0 as usize * RX_BUF as usize;
                let n = f.done.len as usize;
                b1_bufs.sync_for_cpu(off, n);
                band1_echo = vec![0u8; n];
                b1_bufs.read_bytes(off, &mut band1_echo);
            }
            if freed && !band1_echo.is_empty() {
                break;
            }
        }
    }
    ctrl.stop(sim, &mut tx, &mut rx, band1.as_mut()).await?;
    Ok((v, echoed, band1_echo))
}

fn show(t: &[Stamped], map: RegMap, what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(map).span(t, from.saturating_sub(4), to));
}

/// The fence and sync audits over one chip's scenario, against `map`.
fn audit_clean(mcfg: ModelConfig, map: RegMap, dbdc: bool) -> Up {
    let name = mcfg.device_id;
    let sim = Sim::new(Mt76Model::new(mcfg.clone()), DMA_BASE);
    let up = sim.run(scenario(&sim, sim.mmio(), mcfg, dbdc)).unwrap();
    assert_eq!(up.1.len(), 564);
    assert_eq!(&up.1[..64], &[0x11; 64]);
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, map).collect();
    for u in &unfenced {
        show(&t, map, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "mt76 {name:04x}: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, map).collect();
    for u in &unsynced {
        eprintln!("{u}");
    }
    assert_eq!(
        unsynced,
        [],
        "mt76 {name:04x}: DMA accesses without cache maintenance"
    );
    assert_eq!(
        sim.with_device(|m, _| m.log().rejected.clone()),
        [] as [&str; 0]
    );
    up
}

#[test]
fn bring_up_command_and_data_pass_the_fence_and_sync_audits() {
    let (v, _, _) = audit_clean(ModelConfig::default(), MT76, false);
    assert_eq!(v, 4 ^ 0x5a5a_5a5a);
}

#[test]
fn mt7915_and_mt7916_pass_the_audits() {
    audit_clean(ModelConfig::mt7915(), MT7915, false);
    audit_clean(ModelConfig::mt7916(), MT7915, false);
}

/// Band 1 up (MT7915 on one function, MT7916, MT7915 with its second
/// function): its rings, the WA's transmit-free ring and a frame round
/// trip pass too.
#[test]
fn band1_passes_the_audits() {
    let payload: Vec<u8> = (0..300u32).map(|i| i as u8).collect();
    for mcfg in [
        ModelConfig::mt7915(),
        ModelConfig::mt7916(),
        ModelConfig {
            second_function: true,
            ..ModelConfig::mt7915()
        },
    ] {
        let (_, _, b1) = audit_clean(mcfg, MT7915, true);
        assert_eq!(b1, payload);
    }
}

#[test]
fn mt7925_passes_the_audits() {
    audit_clean(ModelConfig::mt7925(), MT76, false);
}

#[test]
fn mt7927_and_mt7928_pass_the_audits() {
    audit_clean(ModelConfig::mt7927(), MT76, false);
    audit_clean(ModelConfig::mt7928(), MT76, false);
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

fn removed_after(mcfg: &ModelConfig, dbdc: bool, k: u64) -> (mt76::Result<Up>, u64, Vec<usize>) {
    let sim = Sim::new(Mt76Model::new(mcfg.clone()), DMA_BASE);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = sim
        .run_within(HANG, scenario(&sim, &regs, mcfg.clone(), dbdc))
        .unwrap_or_else(|| panic!("mt76: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

/// A removal at every register access of `mcfg`'s scenario ends `Gone`,
/// or `Ok` having lost no read.
fn sweep(mcfg: &ModelConfig, dbdc: bool) {
    let (clean, n, lost) = removed_after(mcfg, dbdc, u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 200, "the scenario made {n} accesses");
    eprintln!(
        "mt76 {:04x}: the clean scenario makes {n} register accesses",
        mcfg.device_id
    );
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(mcfg, dbdc, k);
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

/// Findings it pinned: a removal during `stop` used to surface as the
/// ignored idle-poll timeout; `stop` now reports `Gone` before ignoring.
#[test]
fn surprise_removal_at_every_access_is_gone() {
    sweep(&ModelConfig::default(), false);
}

#[test]
fn surprise_removal_at_every_access_is_gone_mt7915() {
    sweep(&ModelConfig::mt7915(), false);
}

#[test]
fn surprise_removal_at_every_access_is_gone_mt7916() {
    sweep(&ModelConfig::mt7916(), false);
}

#[test]
fn surprise_removal_at_every_access_is_gone_mt7925() {
    sweep(&ModelConfig::mt7925(), false);
}

/// With band 1 up on an MT7915 with its second function: the band 1 rings,
/// the PCIe1 copies and `MT_INT1_*` are in the sweep too.
#[test]
fn surprise_removal_at_every_access_is_gone_mt7915_band1() {
    sweep(
        &ModelConfig {
            second_function: true,
            ..ModelConfig::mt7915()
        },
        true,
    );
}

#[test]
fn surprise_removal_at_every_access_is_gone_mt7927() {
    sweep(&ModelConfig::mt7927(), false);
}

#[test]
fn surprise_removal_at_every_access_is_gone_mt7928() {
    sweep(&ModelConfig::mt7928(), false);
}
