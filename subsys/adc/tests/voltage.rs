//! ADC conversions and integer endpoints.
use adc::{PullUp, Samples, Voltage, Window, measure};
use adc_model::{Model, ModelConfig};
use core::num::NonZeroU8;
use hw::{Kind, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> (Sim<FlatRegs>, Model<2>) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Model::new(ModelConfig {
            inputs: [23_999, 1_000_000],
            conversion: ms(3),
        }),
    )
}
#[test]
fn consecutive() {
    let (h, mut adc) = world();
    adc.push(1, Ok(999_949));
    adc.push(1, Ok(1_000_050));
    let samples = h
        .run(measure(
            &mut adc,
            &mut (),
            &h,
            1,
            NonZeroU8::new(3).unwrap(),
        ))
        .unwrap();
    assert_eq!(
        samples,
        Samples {
            min: 999_949,
            max: 1_000_050,
            mean: 999_999
        }
    );
    assert_eq!(adc.requests, [1, 1, 1]);
    assert!(Window::around(1_000_000, 51).accepts(samples));
    assert!(!Window::around(1_000_000, 50).accepts(samples));
    assert_eq!(Window::new(91, 89), None);
}
#[test]
fn incomplete_and_removed() {
    let (h, mut adc) = world();
    adc.push(1, Err(Kind::Timeout));
    assert_eq!(h.run(adc.microvolts(&mut (), &h, 0)), Err(Kind::Invalid));
    assert!(
        h.run_within(ms(2), adc.microvolts(&mut (), &h, 1))
            .is_none()
    );
    assert_eq!(adc.pending(), 1);
    assert_eq!(
        h.run(measure(&mut adc, &mut (), &h, 1, NonZeroU8::MAX)),
        Err(Kind::Timeout)
    );
    assert_eq!(adc.requests, [0, 1, 1]);
    assert_eq!(h.run(adc.microvolts(&mut (), &h, 2)), Err(Kind::Invalid));
    adc.vanish();
    assert_eq!(h.run(adc.microvolts(&mut (), &h, 0)), Err(Kind::Gone));
}
#[test]
fn full_range() {
    let (h, mut adc) = world();
    adc.level(0, u32::MAX).unwrap();
    let samples = h
        .run(measure(&mut adc, &mut (), &h, 0, NonZeroU8::MAX))
        .unwrap();
    assert_eq!(samples.mean, u32::MAX);
    assert!(Window::around(u32::MAX, 4).accepts(samples));
}
#[test]
fn divider() {
    let pull = PullUp::new(1_800_000, 100_000).unwrap();
    assert_eq!(pull.resistance(900_000), Some(100_000));
    assert_eq!(pull.voltage(100_000), 900_000);
    assert_eq!(pull.resistance(1_800_000), None);
    assert_eq!(pull.resistance(1_799_999), None);
}
proptest! {
    #[test]
    fn interval(v in any::<u32>(),other in any::<u32>(),t in any::<u32>()){
        prop_assert_eq!(Window::around(v,t).contains(other),v.abs_diff(other)<=t);
    }
    #[test]
    fn divider_precision(rail in 1..=u32::MAX,resistor in 1..=u32::MAX,load in any::<u32>()){
        let pull=PullUp::new(rail,resistor).unwrap();
        let v=pull.voltage(load);
        prop_assert!(v<rail);
        prop_assert!(pull.resistance(v).unwrap()<=load);
        prop_assert_eq!(u128::from(v),u128::from(rail)*u128::from(load)/(u128::from(resistor)+u128::from(load)));
    }
}
