//! Shared synthetic PMIC peripheral map.
use hw::time::ms;
use mdss_panel::power::{Delays, Power};
use qcom_spmi_model::{ArbModel, ModelConfig};
use qpnp::pins::{Buffer, Pad};
use regulator::sequence::{Sequence, Step};

pub(super) const ARB: qcom_spmi::Config = qcom_spmi::Config {
    channels: 4,
    ..qcom_spmi::Config::HOLI
};
pub(super) const PAD: Pad = Pad {
    bias: gpio::Bias::None,
    strength: 2,
    source: 0,
    buffer: Buffer::PushPull,
};

pub(super) fn model() -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in [
        qpnp_model::KEY,
        qcom_lcdb_model::PAGE,
        qcom_wled_model::CONTROL,
        qcom_wled_model::SINK,
    ]
    .into_iter()
    .enumerate()
    {
        dev.assign(u16::try_from(i).unwrap(), page, 0, true);
    }
    dev.bus = qcom_wled_model::bus()
        .with(qpnp_model::KEY, qpnp_model::Page::new(qpnp_model::KEY))
        .with(qcom_lcdb_model::PAGE, qcom_lcdb_model::Model::default());
    dev
}
pub(super) fn power() -> Power<(), 1> {
    bias(Sequence::new)
}
pub(super) fn bias(
    sequence: impl FnOnce([Step; 1]) -> Result<Sequence<1>, hw::Kind>,
) -> Power<(), 1> {
    Power::new(
        gpio::Line {
            pin: (),
            active_low: true,
        },
        Delays {
            retained_reset: ms(3),
            off_reset: ms(6),
        },
        sequence([Step {
            after_on: ms(1),
            ..Step::new(1)
        }])
        .unwrap(),
    )
}
