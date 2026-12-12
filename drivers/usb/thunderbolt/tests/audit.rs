//! `probe` audits over the driver's own bring-up, and a surprise removal
//! at every register access of it.
//!
//! * Fences and syncs: the NHI is reset, the control channel started,
//!   the host router configured and reset, a USB4 dock and a Thunderbolt
//!   3 device (bonded, TMU, link controller) enumerated from their plug
//!   events with the dock's USB3 tunnel, both PCIe tunnels approved, a
//!   DisplayPort tunnel to a monitor on the Thunderbolt 3 device, then the
//!   dock unplugged and its tunnels torn down; `probe::audit::fences`
//!   and `probe::audit::sync` must find nothing against
//!   [`thunderbolt::regs::NHI`].
//! * Removal: the register block is wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   bring-up. Every run must end in `Error::Gone` (or `Ok` having lost no
//!   reads), within a bounded virtual time, without a panic.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use hw::time::ms;
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, Sim};
use thunderbolt::cm::Domain;
use thunderbolt::ctl::{Ctl, DESC_BYTES, FRAMES_BYTES};
use thunderbolt::ctrl::Controller;
use thunderbolt::regs::NHI;
use thunderbolt::wire::Route;
use thunderbolt_model::{DeviceSpec, ModelConfig, Monitor, ThunderboltModel, pci_config};

fn config() -> ModelConfig {
    ModelConfig {
        devices: vec![(1, DeviceSpec::dock()), (3, DeviceSpec::tbt3())],
        ..ModelConfig::default()
    }
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(NHI).span(t, from.saturating_sub(4), to));
}

fn scenario() -> Vec<Stamped> {
    let cfg = config();
    let pci = pci_config(&cfg);
    let mut w = world(cfg);
    bring_up(&mut w, &pci);
    for port in [1, 3] {
        let id = w
            .dom
            .find(Route::ROOT.downstream(port).unwrap())
            .expect("device");
        w.sim
            .run(w.dom.authorize(&w.sim, &mut w.ctl, id))
            .expect("authorize");
    }
    let tr = Route::ROOT.downstream(3).unwrap();
    w.sim
        .with_device(|m, _| m.connect_monitor(tr, 7, Monitor::HBR2_X4));
    let c = settle(&mut w);
    assert_eq!(c.tunnels_up, 1, "{c:?}");
    w.sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    let c = settle(&mut w);
    assert_eq!((c.removed, c.tunnels_down), (1, 2), "{c:?}");
    assert_clean(&w);
    w.ctl.stop(&mut w.nhi).expect("stop");
    w.nhi.shutdown(&w.sim);
    w.sim.records()
}

#[test]
fn bring_up_tunnels_and_unplug_are_fenced() {
    let t = scenario();
    let unfenced: Vec<_> = audit::fences(&t, NHI).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "thunderbolt: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_tunnels_and_unplug_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, NHI).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "thunderbolt: DMA accesses without cache maintenance"
    );
}

/// Every bound a bring-up can wait on is far below this; a run that
/// outlives it is a hang.
const HANG: Duration = Duration::from_secs(600);

/// Attach, reset, start the channel and the connection manager,
/// enumerate the dock and the Thunderbolt 3 device (whose monitor gets a
/// DP tunnel), and approve both, with the NHI gone after `k` register
/// accesses.
fn removed_after(k: u64) -> (Result<(), thunderbolt::error::Error>, u64, u64) {
    let cfg = config();
    let pci = pci_config(&cfg);
    let config = fast_config(&cfg);
    let sim = Sim::new(ThunderboltModel::new(cfg), DMA_BASE);
    let tr = Route::ROOT.downstream(3).unwrap();
    sim.with_device(|m, _| m.connect_monitor(tr, 7, Monitor::HBR2_X4));
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let mut nhi = Controller::new(&regs, config)?;
        nhi.init_pci(&sim, &pci).await?;
        nhi.reset(&sim).await?;
        let mut ctl = Ctl::new(
            &regs,
            sim.alloc(DESC_BYTES, 4096),
            sim.alloc(DESC_BYTES, 4096),
            sim.alloc(FRAMES_BYTES, 4096),
            &config,
        )?;
        ctl.start(&sim, &mut nhi)?;
        let mut dom: Domain<8, 12, 8> = Domain::new(&config);
        dom.start(&sim, &mut ctl, config.host_reset).await?;
        sim.sleep(ms(10)).await;
        dom.process(&sim, &mut ctl).await?;
        for port in [1, 3] {
            let id = dom
                .find(Route::ROOT.downstream(port).unwrap())
                .ok_or(thunderbolt::error::Invalid::Router(0))?;
            dom.authorize(&sim, &mut ctl, id).await?;
        }
        if k == u64::MAX {
            let dp = dom
                .tunnels()
                .filter(|t| t.kind == thunderbolt::tunnel::Kind::Dp && t.active)
                .count();
            assert_eq!(
                (dp, dom.tunnels().count()),
                (1, 4),
                "the clean run tunnels DP"
            );
        }
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("thunderbolt: bring-up with the NHI gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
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
                "thunderbolt: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "thunderbolt: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}
