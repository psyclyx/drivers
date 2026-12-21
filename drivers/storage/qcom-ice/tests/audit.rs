//! Control registers only. Host DMA is audited in the UFS and SDHCI suites.
mod common;

use common::*;
use hw::{
    Mmio, NopHal,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use qcom_ice::{Config, Engine, Error, Profile, regs};
use qcom_ice_model::HOST;

#[test]
fn registers_never_publish_dma() {
    let (sim, mut e) = bring_up();
    e.stop(&sim).unwrap();
    let t = sim.records();
    assert!(audit::fences(&t, regs::ICE).next().is_none());
    assert!(audit::sync(&t, regs::ICE).next().is_none());
}

fn run(k: u64) -> (qcom_ice::Result<()>, u64, u64) {
    let (s, _) = world();
    let removal = Removal::after(k);
    let m = Faulty::new(s.mmio(), &removal);
    let r = s
        .run_within(ms(10), async {
            let mut engine = Engine::new(
                &m,
                Config {
                    timeouts: fast(),
                    ..Config::LINUX
                },
            );
            Profile::discover(&m.window(HOST))?;
            engine.start(&s).await?;
            engine.stop(&s)
        })
        .expect("bounded ICE startup");
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn removal_at_every_capability_enable_and_mask_access() {
    let (r, count, lost) = run(u64::MAX);
    r.unwrap();
    assert_eq!(lost, 0);
    assert!(count >= 12);
    eprintln!("ICE removal {count} accesses");
    for i in 0..count {
        let (r, _, lost) = run(i);
        match r {
            Ok(()) => assert_eq!(lost, 0, "at {i}/{count}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {i}/{count}"),
        }
    }
}

#[test]
fn start_is_send() {
    let mut e = Engine::new(ZeroMmio, Config::LINUX);
    let f = e.start(&NopHal);
    assert_send(&f);
    eprintln!("ICE start {} bytes", core::mem::size_of_val(&f));
}
