//! Shared world: the phone's board values over the model.
#![allow(dead_code)]
use qcom_wcn_power::{Controller, canoe};
use qcom_wcn_power_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) type S = Sim<FlatRegs>;

pub(crate) fn world() -> (S, Model<'static>, Controller<'static>) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Model::new(ModelConfig::new(&canoe::WLAN, &canoe::BLUETOOTH)),
        Controller::new(canoe::CONFIG).unwrap(),
    )
}
