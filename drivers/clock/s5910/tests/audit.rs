//! GPIO controller and SPMI bus integration with probe audits.
mod common;
use common::*;
use hw::{Kind, time::ms};
use probe::Removal;
use s5910::{Config, Controller};
use s5910_model::{Model, ModelConfig};
use spmi_bitbang_model::{
    Model as Wires,
    fixture::{self, kind},
};
fn run(plan: &Removal, full: bool) -> Result<(), Kind> {
    let s = fixture::world();
    let mut peer = Wires::default();
    Model::attach(&mut peer.bus, SID, ModelConfig::default()).unwrap();
    let result = s
        .run_within(
            ms(8),
            fixture::exercise(&s, plan, &mut peer, async |b| {
                let mut c = Controller::new(Config::new(SID, &ON[1..], &OFF)).map_err(kind)?;
                if full {
                    let observation = c.restart(b, &s).await.map_err(kind)?;
                    assert_eq!(observation.before, 0);
                    assert_eq!(observation.after, 0x12);
                    c.shutdown(b, &s).await.map_err(kind)?;
                } else {
                    c.turn_on(b, &s).await.map_err(kind)?;
                }
                Ok(())
            }),
        )
        .expect("bounded clock sequence");
    fixture::verify(&s);
    if result.is_ok() {
        assert_eq!(peer.errors, 0);
        assert_eq!(peer.history.len(), if full { 6 } else { 2 });
    }
    result
}
#[test]
fn clocked_restart() {
    run(&Removal::after(u64::MAX), true).unwrap();
}
#[test]
fn surprise_removal_at_every_access() {
    let clean = Removal::after(u64::MAX);
    run(&clean, false).unwrap();
    println!("GPIO integration {} accesses", clean.accesses());
    for k in 0..=clean.accesses() {
        let plan = Removal::after(k);
        let result = run(&plan, false);
        assert_eq!(
            result,
            if plan.lost_reads() == 0 {
                Ok(())
            } else {
                Err(Kind::Gone)
            },
            "k={k}"
        );
    }
}
