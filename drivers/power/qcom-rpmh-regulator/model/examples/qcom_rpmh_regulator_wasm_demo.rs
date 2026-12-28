//! Raise a corner and power an LDO.
use cmd_db::Db;
use qcom_rpmh_regulator::{Bound, Controller, Scope, sm8850};
use qcom_rpmh_regulator_model::{Model, database};
use regulator::{
    Level,
    demand::{Consumer, Demand},
};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let table = database();
    let db = Db::new(table.as_slice()).unwrap();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = Model::default();
    let mut cx = Controller::<2>::new(Bound::new(sm8850::rail("cx.lvl").unwrap(), &db).unwrap());
    let mut ldo = Controller::<2>::new(Bound::new(sm8850::rail("L1D_E0").unwrap(), &db).unwrap());
    s.run_within(hw::time::ms(10), async {
        let mut user = cx.port(0, Scope::Active).unwrap();
        user.level(&mut b, &s, 128).await.unwrap();
        let on = Demand {
            enabled: true,
            voltage: Some((1_200_000, 1_230_000)),
            load_ua: Some(12_000),
        };
        let mut phy = ldo.port(0, Scope::Both).unwrap();
        phy.demand(&mut b, &s, on).await.unwrap();
    })
    .unwrap();
    println!("cx.lvl {:?}", cx.sent());
    println!("L1D    {:?}", ldo.sent().0);
    assert_eq!(b.violations, [""; 0]);
}
