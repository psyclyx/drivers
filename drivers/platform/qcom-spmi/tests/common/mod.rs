#![allow(dead_code)]
use qcom_spmi::{Config, Source};
use qcom_spmi_model::{ArbModel, ModelConfig, Qpnp};
use spmi::Peripheral;
use spmi_model::Ram;

pub(crate) const PON: Peripheral = Peripheral::new(0, 8).unwrap();
pub(crate) const SOURCE: Source = Source { page: PON, bit: 1 };
pub(crate) fn world() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    dev.assign(1, PON, 3, false);
    dev.assign(7, PON, 0, true);
    dev.bus.attach(PON, Qpnp::new(Ram::default()));
    dev
}
pub(crate) fn config() -> Config {
    Config {
        channels: 8,
        ..Config::HOLI
    }
}
