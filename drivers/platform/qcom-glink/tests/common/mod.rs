//! GLINK fixtures.
#![allow(dead_code)]
use hw::{Bound, time::ms};
use qcom_glink::{Channel, Config, Name, Slot, Timeouts};
pub(crate) const ROUTE: qcom_ipcc::Route = qcom_glink_model::shared::ROUTE;
pub(crate) const TARGET: qcom_smem::Target = qcom_glink_model::shared::TARGET;
use qcom_glink_model::{ModelConfig, Shared};
pub(crate) const LEN: usize = 16384;
pub(crate) const fn fast() -> Config {
    let bound = Bound::new(ms(32), ms(1));
    Config {
        fifo: 512,
        fragment: 64,
        timeouts: Timeouts {
            open: bound,
            send: bound,
        },
        reuse: true,
    }
}

pub(crate) fn world_with(cfg: ModelConfig) -> Shared {
    Shared::new(cfg, fast())
}
pub(crate) fn world() -> Shared {
    world_with(ModelConfig::default())
}
pub(crate) fn channel<'a>(name: &[u8], slots: &'a mut [Slot<'a>]) -> Channel<'a, 8> {
    Channel::new(Name::new(name).unwrap(), slots).unwrap()
}
