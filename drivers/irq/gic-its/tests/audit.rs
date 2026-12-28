//! Fences, cache maintenance, removal at each access, and `Send`.
mod common;
use common::*;
use gic_its::{Config, Error, Event, Its, Lpis, Result, Target};
use gic_its_model::{PHYS, Parts, RD_BASE};
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, Mmio, NopHal, Window, dma::HostDma};
use probe::fault::{Faulty, GoneAfter};

fn all<M: Mmio + Copy>(sim: &S, m: M) -> Result<()> {
    let mut w = up(sim, m)?;
    let mut d = w.device(sim, 0x1400, 4)?;
    let mut e = w.event(sim, &d, 2, 1)?;
    run(sim, w.its.move_event(sim, &mut e, 0))?;
    let one = lpis(m, Config::new(PHYS), 0)?;
    run(sim, one.invalidate(sim, e.lpi()))?;
    run(sim, w.its.suspend(sim))?;
    run(sim, w.its.resume(sim))?;
    run(sim, w.its.unmap_event(sim, &mut e))?;
    run(sim, w.its.unmap_device(sim, &mut d))?;
    run(sim, w.its.stop(sim))
}
fn parts() -> Parts {
    Parts {
        inside: 1,
        lpis_on: Some(true),
        ..Parts::default()
    }
}
#[test]
fn audit() {
    let sim = sim(parts());
    let mmio = sim.mmio();
    all(&sim, &mmio).unwrap();
    assert_eq!(faults(&sim).len(), 0);
    let t = sim.records();
    let map = gic_its::regs::gits::GITS;
    assert_eq!(probe::audit::fences(&t, map).count(), 0);
    assert_eq!(probe::audit::sync(&t, map).count(), 0);
}
#[test]
fn removal() {
    let try_all = |k: u64| {
        let sim = sim(parts());
        let m = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
        let r = all(&sim, &m);
        (r, m.accesses())
    };
    let (r, n) = try_all(u64::MAX);
    r.unwrap();
    println!("{n} accesses");
    // The last reads are of the stop, and only writes follow.
    let mut lost = 0;
    for k in 0..n {
        match try_all(k).0 {
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            Ok(()) => lost += 1,
        }
    }
    assert_eq!(lost, 3);
}
#[test]
fn futures_are_send() {
    type Host = HostDma<Vec<u8>>;
    let hal = NopHal::new();
    let mut its: Its<_, Host, 8, 2> = Its::new(ZeroMmio, Config::new(PHYS));
    let show = |what: &str, n: usize| println!("{what} {n} bytes");
    {
        let f = its.probe(&hal);
        assert_send(&f);
        show("probe", size_of_val(&f));
    }
    let itt = HostDma::new(vec![0; 256], BusAddr(0x1000));
    let mut d = its.device(1, 2, itt).unwrap();
    {
        let f = its.map_device(&hal, &mut d);
        assert_send(&f);
        show("map_device", size_of_val(&f));
    }
    let mut e = Event::new(0, 8192);
    {
        let f = its.map_event(&hal, &d, &mut e, 0);
        assert_send(&f);
        show("map_event", size_of_val(&f));
    }
    {
        let t = Target {
            address: 0,
            processor: 0,
        };
        let f = its.map_collection(&hal, 0, t);
        assert_send(&f);
        show("map_collection", size_of_val(&f));
    }
    {
        let f = its.resume(&hal);
        assert_send(&f);
        show("resume", size_of_val(&f));
    }
    let sim = sim(Parts::default());
    let r = Lpis::<_, Host>::new(Window::new(sim.mmio(), RD_BASE), Config::new(PHYS));
    let mut lpis = r.unwrap();
    let f = lpis.disable(&hal);
    show("disable", size_of_val(&f));
}
