//! Sample a remote ADC7 channel.
use qcom_vadc::{Controller, Generation, scale::Divider};
use qcom_vadc_model::{bus, channel, config};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let mut adc = Controller::new(config(Generation::Adc7, false));
    s.run(adc.start(&mut b, &s)).unwrap();
    let code = s
        .run(adc.read(&mut b, &s, channel(Generation::Adc7)))
        .unwrap();
    let uv = Divider::UNITY.voltage(code).unwrap();
    assert_eq!(uv, 937_500);
    println!("ADC {uv} µV");
}
