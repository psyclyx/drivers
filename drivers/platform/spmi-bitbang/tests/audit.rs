//! Bit-level integration with the Exynos GPIO adapter, audits and
//! removal after each register access.
mod common;
use common::page;
use hw::{Kind, time::ms};
use probe::Removal;
use spmi_bitbang_model::{
    Model,
    fixture::{self, kind},
};
use spmi_model::Ram;
fn run(plan: &Removal) -> Result<(), Kind> {
    let s = fixture::world();
    let mut m = Model::default();
    let p = page();
    m.bus.attach(p, Ram::default());
    let result = s
        .run_within(
            ms(4),
            fixture::exercise(&s, plan, &mut m, async |port| {
                p.write(port, &s, 0xb9, &[0x2d]).await.map_err(kind)?;
                let value = p.byte(port, &s, 0xb9).await.map_err(kind)?;
                assert_eq!(value, 0x2d);
                Ok(())
            }),
        )
        .expect("bounded SPMI command");
    fixture::verify(&s);
    if result.is_ok() {
        assert!(m.released());
        assert_eq!(m.errors, 0);
        assert_eq!(m.history.len(), 2);
    }
    result
}
#[test]
fn surprise_removal_at_every_access() {
    let clean = Removal::after(u64::MAX);
    run(&clean).unwrap();
    println!("GPIO integration {} accesses", clean.accesses());
    assert!(clean.accesses() > 500);
    for k in 0..=clean.accesses() {
        let plan = Removal::after(k);
        let result = run(&plan);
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
