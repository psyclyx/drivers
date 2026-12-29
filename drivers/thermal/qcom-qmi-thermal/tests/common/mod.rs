//! Independent endpoint fixtures.
#![allow(dead_code)]
use hw::{Bound, time::us};
use qcom_qmi_thermal::{Config, Controller, Device, Limits, Notice, Service};
use qcom_qmi_thermal_model::{Model, ModelConfig};
use qmi::thermal::sensor;
use sim::{DMA_BASE, FlatRegs, Sim};
pub(crate) const SAMPLE: u32 = 0x41a2_0000;
pub(crate) const TRIPS: Limits = Limits {
    low: Some(-2500),
    high: Some(40000),
};
pub(crate) fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub(crate) fn sensors() -> Model {
    let mut m = Model::default();
    m.sensor(b"aa", SAMPLE);
    m.sensor(b"bb", 0xc020_0000);
    m
}
pub(crate) fn millidegrees() -> Model {
    let mut m = Model::new(ModelConfig {
        service: Service::SensorV2,
        ..ModelConfig::default()
    });
    m.sensor(b"aa", 20_250);
    m.sensor(b"bb", (-2501i32).cast_unsigned());
    m
}
pub(crate) fn cooling() -> Model {
    let mut m = Model::new(ModelConfig {
        service: Service::Cooling,
        ..ModelConfig::default()
    });
    m.cooler(b"fan", 9);
    m.cooler(b"pa", 4);
    m
}
pub(crate) const CONFIG: Config = Config {
    timeout: Bound::new(us(1500), us(20)),
    unnumbered: false,
};
pub(crate) fn client(
    devices: &mut [Device],
    service: Service,
) -> Controller<'_, [u8; sensor::MAX_RECEIVE]> {
    Controller::new(service, [0; sensor::MAX_RECEIVE], devices, CONFIG).unwrap()
}
pub(crate) fn ignore(_: Notice) {}
