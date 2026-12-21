//! SPMI and Exynos GPIO integration. Check all access boundaries.
mod common;
use common::*;
use cp_pmic::{Config, Controller};
use cp_pmic_model::Model;
use hw::{Kind, time::ms};
use probe::Removal;
use spmi_bitbang_model::{
    Model as Wires,
    fixture::{self, kind},
};
fn run(plan: &Removal) -> Result<(), Kind> {
    let s = fixture::world();
    let mut peer = Wires::default();
    Model::attach(&mut peer.bus, SID, PEER).unwrap();
    let result = s
        .run_within(
            ms(8),
            fixture::exercise(&s, plan, &mut peer, async |b| {
                let mut c = Controller::new(Config::new(SID, OTP, &STEPS[..1])).map_err(kind)?;
                let version = c.otp_version(b, &s).await.map_err(kind)?;
                assert_eq!(version, PEER.version);
                c.warm_reset(b, &s).await.map_err(kind)
            }),
        )
        .expect("bounded PMIC command");
    fixture::verify(&s);
    if result.is_ok() {
        assert_eq!(peer.errors, 0);
        assert!(peer.released());
        assert_eq!(page(&mut peer.bus, 6).writes, [(0x678, 0x68)]);
    }
    result
}
#[test]
fn surprise_removal_at_every_access() {
    let clean = Removal::after(u64::MAX);
    run(&clean).unwrap();
    println!("GPIO integration {} accesses", clean.accesses());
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
