//! `probe`'s audits over the driver, and a surprise removal at every
//! register access of bring-up and a client exchange.
//!
//! * Fences and syncs: MEI moves every byte through the circular-buffer
//!   window registers (no DMA: the DMA ring is not implemented), so both
//!   auditors must find nothing against [`mei::regs::MEI`]; they guard
//!   against a future path that hands the ME host memory unfenced.
//! * Removal: the register block is wrapped in `probe::Faulty` with a
//!   shared `Removal::after(k)` for every `k` up to the clean run's access
//!   count. Each run, under `Sim::run_within`, ends `Gone`, or `Ok` with
//!   the clean run's result having lost no read.

mod common;

use core::cell::RefCell;
use core::time::Duration;

use common::*;
use hw::Kind;
use hw::regmap::Width;
use mei::ctrl::Controller;
use mei::regs::MEI;
use mei::{Inbound, Version};
use mei_model::{ECHO_UUID, MeiModel, ModelConfig, pci_config};
use probe::fault::{Faulty, Plan, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};

/// What the scenario returns: the version and the echoed bytes.
type Up = (Version, Vec<u8>);

/// `mei_start()`, then a connection to the echo client, a message out and
/// its answer back, a D0i3 round trip, and the disconnect.
async fn scenario<M: hw::Mmio>(sim: &S, ctrl: &mut Controller<M, 8>) -> mei::Result<Up> {
    let mut ignore = |_: Inbound<'_>| {};
    let v = ctrl.start(sim).await?;
    let mut c = ctrl.open(&ECHO_UUID)?;
    ctrl.connect(sim, &mut c, &mut ignore).await?;
    let msg: Vec<u8> = (0..600u32).map(|i| i as u8).collect();
    ctrl.send(sim, &mut c, &msg, &mut ignore).await?;
    let mut buf = vec![0u8; 1024];
    let n = ctrl.recv(sim, &mut c, &mut buf, &mut ignore).await?;
    ctrl.d0i3_enter(sim, &mut ignore).await?;
    ctrl.d0i3_exit(sim).await?;
    ctrl.disconnect(sim, &mut c, &mut ignore).await?;
    ctrl.close(c);
    buf.truncate(n);
    Ok((v, buf))
}

fn sim_and_config() -> (S, mei::Config, sim::pci::ConfigBytes) {
    let cfg = ModelConfig::default();
    let config = config_for(&cfg);
    let pci = pci_config(&cfg);
    (Sim::new(MeiModel::new(cfg), DMA_BASE), config, pci)
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(MEI).span(t, from.saturating_sub(4), to));
}

#[test]
fn bring_up_and_an_exchange_pass_the_fence_and_sync_audits() {
    let (sim, config, pci) = sim_and_config();
    let mut ctrl = Controller::<_, 8>::new(sim.mmio(), config);
    ctrl.init_pci(&pci);
    let (v, echoed) = sim.run(scenario(&sim, &mut ctrl)).unwrap();
    assert_eq!(v, Version::HOST);
    assert_eq!(echoed.len(), 600);
    let t = sim.records();
    let unfenced: Vec<_> = audit::fences(&t, MEI).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "mei: register writes not ordered after DMA writes"
    );
    let unsynced: Vec<_> = audit::sync(&t, MEI).collect();
    assert_eq!(unsynced, [], "mei: DMA accesses without cache maintenance");
}

/// Records the offset of every read made after the removal (the reads the
/// shared [`Removal`] answers with all ones).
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

fn removed_after(k: u64) -> (mei::Result<Up>, u64, Vec<usize>) {
    let (sim, config, pci) = sim_and_config();
    let removal = Removal::after(k);
    let lost = LostReads {
        removal: &removal,
        at: RefCell::new(Vec::new()),
    };
    let regs = Faulty::new(sim.mmio(), (&lost, &removal));
    let mut ctrl = Controller::<_, 8>::new(&regs, config);
    ctrl.init_pci(&pci);
    let r = sim
        .run_within(HANG, scenario(&sim, &mut ctrl))
        .unwrap_or_else(|| panic!("mei: gone after {k} accesses hung"));
    let at = lost.at.take();
    (r, removal.accesses(), at)
}

/// Findings it pinned: none yet (the payload read is followed by an
/// `H_CSR` presence check, so all-ones message bytes are never decoded).
#[test]
fn surprise_removal_at_every_access_is_gone() {
    let (clean, n, lost) = removed_after(u64::MAX);
    let clean = clean.expect("clean run");
    assert_eq!(lost, []);
    assert!(n > 100, "the scenario made {n} accesses");
    eprintln!("mei: the clean scenario makes {n} register accesses");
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
    // Only a removal after the last access may go unnoticed.
    assert!(finished <= 1, "{finished} runs finished");
}
