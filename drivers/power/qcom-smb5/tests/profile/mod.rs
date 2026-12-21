//! Synthetic thermal bands and pack settings.
use qcom_smb5::{
    Charge,
    regulation::{Band, Die, Jeita, Mitigation, Plan, Pull},
};
use qcom_smb5_model::PROFILE;
pub(super) const PLAN: Plan = Plan {
    trips: Jeita {
        hard: Band {
            cold: 0x5800,
            hot: 0x1122,
        },
        soft: Band {
            cold: 0x4200,
            hot: 0x2300,
        },
    },
    release: Band {
        cold: 0x4100,
        hot: 0x2400,
    },
    normal: PROFILE,
    cool: Charge {
        current_ma: 800,
        float_mv: 4030,
        ..PROFILE
    },
    warm: Charge {
        current_ma: 650,
        float_mv: 4000,
        ..PROFILE
    },
};
pub(super) const MITIGATION: Mitigation = Mitigation {
    die: Die::Adc,
    connector: true,
    skin: true,
    connector_pull: Some(Pull::K100),
    smb_pull: Some(Pull::K30),
};
