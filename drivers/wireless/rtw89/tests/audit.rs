//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up and a round of real work, on each of the
//! three register layouts.
//!
//! * Fences and syncs: bring-up (power, DLE, PCIe pre-init, the firmware
//!   download through the FWCMD ring), a frame out and back with its
//!   release report, and an H2C with its done-ack, audited against the
//!   chip's register map (`ChipInfo::regs`: `AX`, `AX_V1`, `BE`), for an
//!   RTL8852B, an RTL8852C and an RTL8922A: no findings.
//! * Removal: every register block (the controller's and each ring's
//!   handle) is wrapped in `probe::Faulty` with one shared
//!   `Removal::after(k)` for every `k` up to the clean run's access count.
//!   Each run, under `Sim::run_within`, ends `Gone`, or `Ok` having lost
//!   no read.

#![allow(clippy::large_types_passed_by_value)]

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use hw::regmap::RegMap;
use hw::regmap::Width;
use hw::{DmaBuffer, Kind, Mmio, Segment};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use rtw89::ctrl::Controller;
use rtw89::wire::txwd::{TxDesc, TxwdFormat};
use rtw89::{Config, RxNext};
use rtw89_model::{ModelConfig, Rtw89Model, pci_config, test_firmware_for};
use sim::{DMA_BASE, Sim};

/// What the scenario returns: the firmware minor version, the echoed frame,
/// the release reports seen.
type Up = (u8, Vec<u8>, usize);

/// Power on; then allocate the rings (as a kernel's open does); prepare,
/// download, start; a frame out and back, released; one H2C with its ack.
async fn scenario<RM: Mmio + Clone>(
    sim: &S,
    regs: RM,
    config: Config,
    model: &ModelConfig,
) -> rtw89::Result<Up> {
    let pci = pci_config(model);
    let mut ctrl = Controller::new(regs.clone(), config)?;
    ctrl.power_on(sim).await?;
    let mut rings = rings_with(sim, regs, &config);
    let plans = rings.plans();
    ctrl.prepare(sim, &plans).await?;
    let v = ctrl
        .download_firmware(sim, &mut rings.fwcmd, &test_firmware_for(config.chip))
        .await?;
    ctrl.start(sim, &pci).await?;
    // A frame: the caller fills and syncs its buffer, as a network stack would.
    let bytes: Vec<u8> = (0..300u32).map(|i| i as u8).collect();
    let mut buf = sim.alloc(300, 8);
    buf.write_bytes(0, &bytes);
    buf.sync_for_device(0, 300);
    let desc = TxDesc {
        wd_page: true,
        pkt_size: 300,
        ..TxDesc::default()
    };
    let mut body = [0u8; 32];
    if config.chip.txwd == TxwdFormat::V0 {
        body[..24].copy_from_slice(&desc.encode_v0());
    } else {
        body.copy_from_slice(&desc.encode_v1());
    }
    let n = config.chip.txwd.body_size();
    rings
        .ach0
        .transmit(&body[..n], Segment::new(buf.bus_addr(), 300))?;
    rings.ach0.kick(sim);
    let mut echoed = Vec::new();
    rings.rxq.poll(sim)?;
    if let RxNext::Buf(b) = rings.rxq.next_buf()? {
        echoed = vec![0u8; usize::from(b.len)];
        rings.rxq.read(&b, 0, &mut echoed);
        rings.rxq.release(&b);
    }
    rings.rxq.publish(sim);
    let mut released = 0;
    let Rings {
        rpq,
        ach0,
        fwcmd,
        rxq,
    } = &mut rings;
    let mut err = None;
    rpq.release_reports(sim, |r| match ach0.on_release(&r) {
        Ok(_) => released += 1,
        Err(e) => err = Some(e),
    })?;
    if let Some(e) = err {
        return Err(e);
    }
    ctrl.h2c_command(sim, fwcmd, rxq, 1, 8, 1, &[1, 2, 3, 4], |_, _| {})
        .await?;
    Ok((v.minor, echoed, released))
}

fn fresh(cfg: &ModelConfig) -> (S, Config) {
    let config = config_for(cfg);
    (Sim::new(Rtw89Model::new(cfg.clone()), DMA_BASE), config)
}

/// Every chip row with a bring-up: the AX layout, RTL8852C's HAXI layout,
/// RTL8922A's BE MAC and PCIe.
fn chips() -> [ModelConfig; 3] {
    [
        ModelConfig::rtl8852b(),
        ModelConfig::rtl8852c(),
        ModelConfig::rtl8922a(),
    ]
}

fn show(map: RegMap, t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(map).span(t, from.saturating_sub(4), to));
}

#[test]
fn bring_up_and_traffic_pass_the_fence_and_sync_audits() {
    for m in chips() {
        audited(&m);
    }
}

fn audited(m: &ModelConfig) {
    let (sim, config) = fresh(m);
    let map = config.chip.regs();
    let (_, echoed, released) = sim.run(scenario(&sim, sim.mmio(), config, m)).unwrap();
    assert_eq!((echoed.len(), released), (300, 1), "{}", config.chip.name);
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, map).collect();
    for u in &unfenced {
        show(map, &t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "rtw89: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, map).collect();
    for u in &unsynced {
        eprintln!("{u:?}");
    }
    assert_eq!(
        unsynced,
        [],
        "rtw89: DMA accesses without cache maintenance"
    );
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

fn removed_after(m: &ModelConfig, k: u64) -> (rtw89::Result<Up>, u64, Vec<usize>) {
    let (sim, config) = fresh(m);
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let r = sim
        .run_within(HANG, scenario(&sim, &regs, config, m))
        .unwrap_or_else(|| panic!("rtw89: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

#[test]
fn surprise_removal_at_every_access_is_gone() {
    for m in chips() {
        removal_sweep(&m);
    }
}

fn removal_sweep(m: &ModelConfig) {
    let (clean, n, lost) = removed_after(m, u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 200, "the scenario made {n} accesses");
    eprintln!(
        "rtw89 {}: the clean scenario makes {n} register accesses",
        m.chip.name
    );
    let mut finished = 0;
    for k in 0..=n {
        let (r, _, lost) = removed_after(m, k);
        match r {
            Err(e) => assert_eq!(e.kind(), Kind::Gone, "gone after {k} of {n}: {e:?}"),
            Ok(v) => {
                assert_eq!(lost, [], "gone after {k} of {n}: Ok having read all ones");
                assert_eq!(v, clean, "gone after {k}: Ok, differently");
                finished += 1;
            }
        }
    }
    // Only a removal after the last read may go unnoticed: the clean run's
    // trailing register writes (the RXQ index) are lost harmlessly.
    let (sim, config) = fresh(m);
    sim.run(scenario(&sim, sim.mmio(), config, m)).unwrap();
    let t = sim.trace();
    let last_read = t
        .iter()
        .rposition(|a| matches!(a, sim::Access::Read { .. }))
        .unwrap();
    let trailing = t[last_read..]
        .iter()
        .filter(|a| matches!(a, sim::Access::Write { .. }))
        .count();
    assert!(
        finished <= trailing + 1,
        "{finished} runs finished, {trailing} trailing writes"
    );
}
