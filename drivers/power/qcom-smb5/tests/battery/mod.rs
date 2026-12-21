//! Synthetic pack and source budgets for the SMB5 software charger.
use charger::{Load, Pack};
use hw::{Instant, time::s};
use qcom_smb5::oplus::{
    Activity, Band, Current, Display, Observation, Parallel, Phase, Profile, Rates,
};
const fn band(t: i32, mv: u16) -> Band {
    Band {
        start_mc: t * 1000,
        float_mv: mv,
        full_mv: mv - 45,
        over_mv: mv + 10,
    }
}
const fn phase(t: i32, ma: u16) -> Phase {
    Phase {
        start_mc: t * 1000,
        current: Current {
            initial_ma: ma,
            reduced_ma: ma - 200,
        },
    }
}
const RATES: Rates = Rates {
    input_ma: 2300,
    charge: [
        Current::fixed(350),
        Current::fixed(900),
        Current::fixed(1150),
        Current::fixed(1700),
        Current::fixed(2850),
        Current::fixed(850),
    ],
};
pub(super) const CAL: Profile = Profile {
    removed_mc: -35_000,
    hot_mc: 50_000,
    bands: [
        band(-5, 3980),
        band(0, 4105),
        band(6, 4210),
        band(11, 4280),
        band(18, 4345),
        band(44, 4045),
    ],
    phases: Some([
        phase(18, 2150),
        phase(23, 2850),
        phase(31, 2500),
        phase(36, 2280),
        phase(39, 1710),
        phase(42, 1250),
    ]),
    bc: RATES,
    usb_ma: 500,
    cdp_ma: 1500,
    pd: Some(Rates {
        input_ma: 2200,
        ..RATES
    }),
    qc: Some(Rates {
        input_ma: 2150,
        ..RATES
    }),
    display: Some(Display {
        trips_mc: [32_000, 37_000],
        input_ma: [1850, 1450, 950],
        warm_charge_ma: 550,
    }),
    camera_ma: Some(1250),
    call_ma: Some(1100),
    parallel: Some(Parallel {
        enable_ma: 1900,
        disable_ma: 1400,
    }),
    termination_ma: 220,
    full_margin_mv: [25, 22],
    step_mv: 10,
    recharge_mv: 110,
    battery_max_mv: 4450,
    supply_max_mv: 10200,
    supply_recover_mv: 9600,
    max_time: s(8000),
};
pub(super) const LOAD: Load = Load {
    float_uv: 4_400_000,
    charge_ua: 3_000_000,
    input_ua: 2_500_000,
};
pub(super) fn sample(at: Instant) -> Observation {
    Observation {
        at,
        pack: Pack::new(3_875_000, 1_300_000, 25_000, 4900).unwrap(),
        vbus_uv: 5_000_000,
        authorized: Some(LOAD),
        activity: Activity::IDLE,
    }
}
