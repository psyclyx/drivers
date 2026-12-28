//! The whole path over a real RSC, with removal, and `Send`.
use cmd_db::Db;
use hw::NopHal;
use qcom_rpmh_regulator::{Bound, Controller, Scope, sm8850};
use qcom_rpmh_regulator_model::{Model, database};
use qcom_rpmh_rsc_model::link;
use regulator::{
    Level,
    demand::{Consumer, Demand},
};
const ON: Demand = Demand {
    enabled: true,
    voltage: Some((1_200_000, 1_230_000)),
    load_ua: Some(40_000),
};
fn rail(name: &str) -> Controller<2> {
    let t = database();
    let db = Db::new(t.as_slice()).unwrap();
    Controller::new(Bound::new(sm8850::rail(name).unwrap(), &db).unwrap())
}
#[test]
fn audit_and_removal() {
    link::sweep(&async |bus, s| {
        let mut cx = rail("cx.lvl");
        cx.start(bus, s).await.map_err(|e| e.kind())?;
        let mut p = cx.port(0, Scope::Active).map_err(|e| e.kind())?;
        p.level(bus, s, 64).await.map_err(|e| e.kind())?;
        let mut ldo = rail("L1D_E0");
        for d in [ON, Demand::OFF] {
            let mut p = ldo.port(1, Scope::Both).map_err(|e| e.kind())?;
            p.demand(bus, s, d).await.map_err(|e| e.kind())?;
        }
        ldo.restore(bus, s).await.map_err(|e| e.kind())
    });
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut bus = Model::default();
    let mut c = rail("L1D_E0");
    {
        let mut p = c.port(0, Scope::Both).unwrap();
        let f = p.demand(&mut bus, &h, ON);
        hw::testing::assert_send(&f);
        println!("demand {}", size_of_val(&f));
    }
    {
        let f = c.restore(&mut bus, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    let mut p = c.port(0, Scope::Both).unwrap();
    let f = p.level(&mut bus, &h, 1);
    hw::testing::assert_send(&f);
    println!("level {}", size_of_val(&f));
}
