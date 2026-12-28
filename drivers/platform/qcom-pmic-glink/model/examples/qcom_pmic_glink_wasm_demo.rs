//! Charge over UFCS until the battery gets too hot.
use charger::Limits;
use hw::time::ms;
use qcom_pmic_glink::{
    CellVoltage, Controller, FastLimits, MAX_MESSAGE, Property, Protection, Protocol, Role,
    Session, Timeouts,
};
use qcom_pmic_glink_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::default();
    let mut rx = [0; MAX_MESSAGE];
    let mut c = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).unwrap();
    c.start(&s).unwrap();
    let limits = FastLimits {
        source: Limits {
            max_uv: 10_000_000,
            max_ua: 6_000_000,
            max_uw: 50_000_000,
        },
        over_mv: 300,
        over_ma: 200,
        source_temperature: 80,
        battery: Protection {
            max_cell: CellVoltage::cell(4_500_000).unwrap(),
            max_ua: 9_000_000,
            min_temperature: 0,
            max_temperature: 4500,
        },
        interval: ms(1000),
    };
    let mut session = Session::new(Protocol::Ufcs, limits).unwrap();
    s.run(session.begin(&mut c.client(&mut m), &s)).unwrap();
    s.run(session.request(&mut c.client(&mut m), &s, 9000, 4000))
        .unwrap();
    let output = s.run(session.connect(&mut c.client(&mut m), &s)).unwrap();
    println!("charging at {} mV {} mA", output.mv, output.ma);
    m.firmware.set(Property::TEMPERATURE, 4600);
    let stop = s.run(session.check(&mut c.client(&mut m), &s)).unwrap_err();
    println!("{stop}, path {}", m.firmware.get(Property::PATH));
}
