//! The whole path over a real RSC, with removal, and `Send`.
use clock::Demand;
use cmd_db::Db;
use hw::NopHal;
use qcom_rpmh_rsc_model::link;
use qcom_rpmhcc::Controller;
use qcom_rpmhcc_model::{Model, database};
#[test]
fn audit_and_removal() {
    let t = database(&[]);
    link::sweep(&async |bus, s| {
        let mut c = Controller::new();
        c.start(s, &Db::new(t.as_slice()).unwrap())
            .map_err(|e| e.kind())?;
        for (id, d) in [
            (1, Demand::Gate),
            (12, Demand::Rate(100_000_000)),
            (12, Demand::Off),
        ] {
            c.set(bus, s, id, d).await.map_err(|e| e.kind())?;
        }
        c.restore(bus, s).await.map_err(|e| e.kind())
    });
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut b = Model::default();
    let mut c = Controller::new();
    {
        let f = c.set(&mut b, &h, 0, Demand::Gate);
        hw::testing::assert_send(&f);
        println!("set {}", size_of_val(&f));
    }
    let f = c.restore(&mut b, &h);
    hw::testing::assert_send(&f);
    println!("restore {}", size_of_val(&f));
}
