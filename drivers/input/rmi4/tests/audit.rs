//! `probe`'s audits with the pad behind the controller that laptops have
//! it on (`halos-i2c-i801` over its model), and the controller's registers
//! going away at every access of the bring-up.

mod common;

use common::{CLICKPAD, finger};
use core::time::Duration;

use hw::{Kind, PciKey};
use i2c::Client;
use i2c_i801::{Config as I801Config, Controller};
use i2c_i801_model::{I801Model, ICH9_SMBUS, SimPci};
use probe::fault::{Faulty, Removal};
use rmi4::{ADDR, Report, Rmi4};
use rmi4_model::{ModelConfig, Rmi4Model};
use sim::{DMA_BASE, Sim};

type S = Sim<I801Model>;

const HANG: Duration = Duration::from_secs(600);

fn world() -> S {
    let mut m = I801Model::q35();
    let pad = Rmi4Model::new(ModelConfig::clickpad());
    m.bus_mut().attach(ADDR, pad);
    Sim::new(m, DMA_BASE)
}

/// Controller, pad, and one report with two fingers.
fn up<M: hw::Mmio>(sim: &S, regs: M) -> Result<Report, Kind> {
    let r = sim.run_within(HANG, async {
        let cfg = I801Config::for_pci(PciKey::new(ICH9_SMBUS)).unwrap();
        let mut bus = Controller::new(regs, SimPci(sim.clone()), cfg).map_err(|e| e.kind())?;
        bus.init_pci(sim).map_err(|e| e.kind())?;
        let mut pad = Rmi4::new(Client::new(ADDR), CLICKPAD).unwrap();
        pad.start(&mut bus, sim).await.map_err(|e| e.kind())?;
        sim.with_device(|m, _| {
            let pad = m.bus_mut().target_mut::<Rmi4Model>(ADDR).unwrap();
            pad.touch(&[finger(10, 20), finger(30, 40)]);
            assert!(pad.take_attention());
        });
        pad.attention(&mut bus, sim).await.map_err(|e| e.kind())
    });
    r.expect("rmi4: bring-up hung")
}

#[test]
fn the_audits_find_nothing() {
    let sim = world();
    let r = up(&sim, sim.mmio()).expect("bring-up");
    let t = r.touches.unwrap();
    assert_eq!(t.iter().flatten().count(), 2);
    let all = sim.records();
    let map = i2c_i801::regs::I801;
    assert_eq!(probe::audit::fences(&all, map).collect::<Vec<_>>(), []);
    assert_eq!(probe::audit::sync(&all, map).collect::<Vec<_>>(), []);
}

#[test]
fn a_controller_that_goes_away_is_gone() {
    let removed = |k| {
        let sim = world();
        let removal = Removal::after(k);
        let r = up(&sim, Faulty::new(sim.mmio(), &removal));
        (r, removal.accesses(), removal.lost_reads())
    };
    let (clean, n, _) = removed(u64::MAX);
    let clean = clean.expect("clean bring-up");
    // All accesses of the first transfers, and then one in seven.
    for k in (0..300).chain((300..n).step_by(7)) {
        match removed(k) {
            (Err(e), ..) => assert_eq!(e, Kind::Gone, "after {k} of {n}"),
            (Ok(r), _, lost) => assert_eq!((r, lost), (clean, 0), "after {k} of {n}"),
        }
    }
}
