//! Calibrated resistance and a bounded voltage window.
use adc::{PullUp, Window, measure};
use adc_model::{Model, ModelConfig};
use core::num::NonZeroU8;
use hw::time::us;
fn main() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut adc = Model::new(ModelConfig {
        inputs: [900_000],
        conversion: us(300),
    });
    let samples = h
        .run(measure(
            &mut adc,
            &mut (),
            &h,
            0,
            NonZeroU8::new(3).unwrap(),
        ))
        .unwrap();
    assert!(Window::around(900_000, 50).accepts(samples));
    let r = PullUp::new(1_800_000, 100_000)
        .unwrap()
        .resistance(samples.mean)
        .unwrap();
    assert_eq!(r, 100_000);
    println!("{r} ohms");
}
