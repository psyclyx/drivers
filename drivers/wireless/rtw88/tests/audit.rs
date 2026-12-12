//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up and a round of real work.
//!
//! * Fences and syncs: bring-up (rings programmed, power on, the firmware
//!   download through the reserved page and DDMA, the TX FIFO and H2C
//!   queue, the general/PHY-DM H2C packets), a frame out and back with
//!   its reclaim, an H2C mailbox command and an H2C packet, audited
//!   against the register map ([`rtw88::regs::RTW88`]): no findings.
//! * Removal: every register block (the controller's and each ring's
//!   handle) is wrapped in `probe::Faulty` with one shared
//!   `Removal::after(k)` for every `k` up to the clean run's access count.
//!   Each run, under `Sim::run_within`, ends `Gone`, or `Ok` having lost
//!   no read. The 8051 path (RTL8723D) and the probe (the e-fuse dump
//!   included) are swept the same way.

#![allow(clippy::large_types_passed_by_value)]

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use hw::regmap::Width;
use hw::{DmaBuffer, Kind, Mmio, Segment};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use rtw88::Config;
use rtw88::ctrl::Controller;
use rtw88::regs::RTW88;
use rtw88::rx::RxNext;
use rtw88::wire::h2c;
use rtw88::wire::txdesc::TxDesc;
use rtw88_model::{ModelConfig, Rtw88Model, firmware_for};
use sim::{DMA_BASE, Sim};

/// What the scenario returns: the firmware version string, the echoed
/// frame, the slots reclaimed.
type Up = (String, Vec<u8>, u16);

/// Allocate the rings (as a kernel's open does); bring up; a frame out and
/// back, reclaimed; one mailbox command and one H2C packet.
async fn scenario<RM: Mmio + Clone>(sim: &S, regs: RM, config: Config) -> rtw88::Result<Up> {
    let mut ctrl = Controller::new(regs.clone(), config)?;
    let mut rings = rings_with(sim, regs, &config);
    let plans = rings.plans();
    let fw = firmware_for(config.chip);
    let Rings {
        rsvd,
        h2cq,
        beq,
        rxq,
        ..
    } = &mut rings;
    let v = ctrl.bring_up(sim, &plans, rsvd, h2cq, &fw).await?;
    // A frame: the caller fills and syncs its buffer, as a network stack would.
    let bytes: Vec<u8> = (0..300u32).map(|i| i as u8).collect();
    let mut buf = sim.alloc(300, 8);
    buf.write_bytes(0, &bytes);
    buf.sync_for_device(0, 300);
    let desc = TxDesc {
        tx_pkt_size: 300,
        offset: config.chip.tx_pkt_desc_sz,
        ls: true,
        ..TxDesc::default()
    };
    beq.transmit(&desc, Segment::new(buf.bus_addr(), 300))?;
    beq.kick(sim);
    let reclaimed = beq.reclaim()?.count;
    let mut echoed = Vec::new();
    rxq.poll(sim, 64)?;
    while let RxNext::Buf(b) = rxq.next_buf() {
        if b.packet.is_ok_and(|p| !p.c2h) {
            echoed = vec![0u8; usize::from(b.packet.map_or(0, |p| p.len))];
            rxq.read(&b, 0, &mut echoed);
        }
        rxq.release(&b);
    }
    rxq.publish(sim);
    ctrl.h2c_command(sim, &h2c::command(0x61, &[1]).unwrap())
        .await?;
    if config.chip.is_3081() {
        ctrl.submit_h2c_packet(sim, h2cq, h2c::pkt::IQK, &[1, 2, 3, 4])?;
    }
    Ok((v.to_string(), echoed, reclaimed))
}

fn fresh(cfg: ModelConfig) -> (S, Config) {
    let config = config_for(&cfg);
    (Sim::new(Rtw88Model::new(cfg), DMA_BASE), config)
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(RTW88).span(t, from.saturating_sub(4), to)
    );
}

fn audits_pass(cfg: ModelConfig) {
    let name = cfg.chip.name;
    let (sim, config) = fresh(cfg);
    let (_, echoed, reclaimed) = sim.run(scenario(&sim, sim.mmio(), config)).unwrap();
    assert_eq!((echoed.len(), reclaimed), (300, 1), "{name}");
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, RTW88).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "{name}: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, RTW88).collect();
    for u in &unsynced {
        eprintln!("{u:?}");
    }
    assert_eq!(
        unsynced,
        [],
        "{name}: DMA accesses without cache maintenance"
    );
}

#[test]
fn bring_up_and_traffic_pass_the_fence_and_sync_audits() {
    audits_pass(ModelConfig::rtl8822b());
    audits_pass(ModelConfig::rtl8723d());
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

/// Far beyond every bound the scenario waits under: a run that outlives it is a hang.
const HANG: Duration = Duration::from_secs(60);

fn removed_after(cfg: &ModelConfig, k: u64) -> (rtw88::Result<Up>, u64, Vec<usize>) {
    let (sim, config) = fresh(cfg.clone());
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = sim
        .run_within(HANG, scenario(&sim, &regs, config))
        .unwrap_or_else(|| panic!("rtw88: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

fn sweep(cfg: &ModelConfig) {
    let name = cfg.chip.name;
    let (clean, n, lost) = removed_after(cfg, u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 200, "the scenario made {n} accesses");
    eprintln!("{name}: the clean scenario makes {n} register accesses");
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(cfg, k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "{name}: gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(
                    lost,
                    [],
                    "{name}: gone after {k} of {n}: Ok having read all ones"
                );
                assert_eq!(v, clean, "{name}: gone after {k}: Ok, differently");
                finished += 1;
            }
        }
    }
    // Only a removal after the last read may go unnoticed.
    assert!(finished <= 8, "{name}: {finished} runs finished");
}

#[test]
fn surprise_removal_at_every_access_is_gone() {
    sweep(&ModelConfig::rtl8822b());
}

#[test]
fn surprise_removal_on_the_8051_path_is_gone() {
    sweep(&ModelConfig::rtl8723d());
}

/// The probe (e-fuse dump included) under a removal at access `k`.
fn probe_removed_after(k: u64) -> (rtw88::Result<[u8; 6]>, u64, Vec<usize>) {
    let cfg = ModelConfig::rtl8821c();
    let (sim, config) = fresh(cfg);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = sim
        .run_within(HANG, async {
            let mut ctrl = Controller::new(&regs, config)?;
            let mut rings = rings_with(&sim, &regs, &config);
            let plans = rings.plans();
            let fw = firmware_for(config.chip);
            let mut phy = vec![0u8; 512];
            let mut log = vec![0u8; 512];
            let p = ctrl
                .probe(&sim, &plans, &mut rings.rsvd, &fw, &mut phy, &mut log)
                .await?;
            Ok(p.efuse.mac_addr)
        })
        .unwrap_or_else(|| panic!("rtw88: probe gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

fn probe_clean() -> u64 {
    let (r, n, lost) = probe_removed_after(u64::MAX);
    r.expect("clean probe");
    assert_eq!(lost, Vec::<usize>::new());
    n
}

#[test]
fn surprise_removal_during_probe_is_gone() {
    let n = probe_clean();
    eprintln!("RTL8821CE: the clean probe makes {n} register accesses");
    for k in 0..=n {
        let (r, _, lost) = probe_removed_after(k);
        if let Err(e) = r {
            assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}");
        } else {
            assert_eq!(
                lost,
                Vec::<usize>::new(),
                "gone after {k} of {n}: Ok having read all ones"
            );
        }
    }
}
