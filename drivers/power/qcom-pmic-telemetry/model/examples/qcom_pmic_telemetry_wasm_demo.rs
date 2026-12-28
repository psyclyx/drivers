//! Read the power of two rails and the panel current.
use qcom_pmic_telemetry::{
    panel::{Mode, Panel},
    power::Power,
    rails::Rails,
};
use qcom_pmic_telemetry_model::{OVERCURRENT, PANEL, POWER, SUPPLY, bus, measure, sample, trip};
use spmi::Peripheral;
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let mut power = Power::new(POWER);
    let config = s.run(power.start(&mut b, &s)).unwrap();
    for codes in [[0, 0, 0], [500_000, 0, 20_000]] {
        measure(&mut b, 200, &codes);
        s.run(power.update(&mut b, &s)).unwrap();
    }
    for (i, rail) in config.channels.iter().enumerate() {
        if let (Some(rail), Some(uw)) = (rail, power.average_uw(i)) {
            println!("rail {}:{:#x} {uw} uW", rail.sid, rail.page);
        }
    }
    let mut panel = Panel::new(SUPPLY, PANEL);
    s.run(panel.start(&mut b, &s, Mode::Continuous)).unwrap();
    sample(&mut b, 1, &[4, 5, 6]);
    let event = s.run(panel.collect(&mut b, &s, 1)).unwrap();
    println!("panel {:?}", event.batch.mean());
    trip(&mut b, OVERCURRENT, Peripheral::new(1, 0xc1).unwrap(), 7);
    let events = s.run(Rails::new(OVERCURRENT).read(&mut b, &s)).unwrap();
    println!("overcurrent {:?}", events[0]);
}
