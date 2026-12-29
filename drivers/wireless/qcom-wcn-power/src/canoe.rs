//! Values of the OnePlus 15 (SM8850, WCN786x), project 24831.
//!
//! From its device tree nodes `qcom,cnss-peach@b0000000` and `wcn786x`.
//! The supply order is that of cnss_vreg_list in `cnss2/power.c` and
//! platform_vregs_info_peach in `btpower.c`. Other boards differ, so read
//! their own tree.
use crate::{Config, Rail, Regulators, Retries, Timeouts, aop::Margins};
use core::time::Duration;

const fn wlan(min: u32, max: u32, load_ua: Option<u32>) -> Rail {
    Rail {
        voltage: Some((min, max)),
        load_ua,
        settle: Duration::ZERO,
        relax: true,
    }
}
const fn bluetooth(min: u32, max: u32, load: u32) -> Rail {
    // btpower votes a zero load explicitly, cnss leaves it out.
    wlan(min, max, Some(load))
}
/// WLAN supplies: io12, ant-share, aon, dig, rfa1, rfa2, cx.
pub const WLAN: [Rail; 7] = [
    wlan(1_200_000, 1_200_000, Some(30_000)),
    wlan(2_500_000, 2_500_000, None),
    wlan(1_800_000, 1_800_000, Some(30_000)),
    wlan(892_000, 1_000_000, None),
    wlan(1_876_000, 2_000_000, None),
    wlan(1_328_000, 1_340_000, None),
    wlan(892_000, 1_000_000, None),
];
/// Bluetooth supplies: vdd18-aon, vdd12-io, dig, aon, rfa0p75, rfa1p8,
/// rfa1p25. The node gives ant-ldo a voltage but no supply, so btpower
/// skips it. wlan-aon is voted only in the lost-phone beacon mode, which
/// this crate leaves out.
pub const BLUETOOTH: [Rail; 7] = [
    bluetooth(1_800_000, 1_800_000, 30_000),
    bluetooth(1_200_000, 1_200_000, 30_000),
    bluetooth(892_000, 1_036_000, 0),
    bluetooth(892_000, 1_036_000, 0),
    bluetooth(892_000, 1_036_000, 0),
    bluetooth(1_876_000, 2_000_000, 0),
    bluetooth(1_328_000, 1_340_000, 0),
];
/// `qcom,pdc_init_table` of the Bluetooth node. The WLAN node has none.
pub const SETUP: [&str; 4] = [
    "{class: wlan_pdc, ss: rf, res: S2J1.m, enable: 1}",
    "{class: wlan_pdc, ss: rf, res: S2J1.v, enable: 1}",
    "{class: wlan_pdc, ss: rf, res: S2J1.v, upval: 876}",
    "{class: wlan_pdc, ss: rf, res: S2J1.v, dwnval: 876}",
];
/// `qcom,pdc_mode_vote_table`, leading blanks included.
pub const SHUTDOWN: [&str; 2] = [
    " {class: wlan_pdc, ss: rf, res: L3K1.m, enable: 1}",
    " {class: wlan_pdc, ss: rf, res: L3K1.m, dwnval: 2}",
];
/// `qcom,pmu_vreg_map` and `qcom,vreg_pdc_map`.
pub const REGULATORS: Regulators<'static> = Regulators {
    pins: &[
        ("VDDD_AON_0P9", "S2J1"),
        ("VDDA_RFA_0P9", "S2J1"),
        ("VDDA_RFA_1P9", "S8F0"),
        ("VDDA_RFA_1P3", "S7F0"),
        ("VDDD_WLMX_0P9", "S2J1"),
        ("VDDD_WLCX_0P9", "S1J1"),
        ("VDDD_BTCX_0P9", "S2J1"),
        ("VDDD_BTCMX_0P9", "S2J1"),
        ("VDDA_PCIE_0P9", "S7F0"),
        ("VDDA_PCIE_1P2", "S7F0"),
    ],
    domains: &[
        ("S1J1", "bb"),
        ("S2J1", "rf"),
        ("S7F0", "rf"),
        ("S8F0", "rf"),
    ],
    margins: Margins::LINUX,
};
/// `qcom,bus-bw-cfg` for PCIe to the memory network, then to DDR.
pub const BANDWIDTH: [&[(u32, u32)]; 2] = [
    &[
        (0, 0),
        (2_250, 308_000),
        (7_500, 308_000),
        (30_000, 308_000),
        (100_000, 308_000),
        (175_000, 3_210_000),
        (312_500, 3_210_000),
        (587_500, 6_450_000),
        (7_500, 1_610_000),
    ],
    &[
        (0, 0),
        (2_250, 2_188_800),
        (7_500, 2_188_800),
        (30_000, 2_188_800),
        (100_000, 2_188_800),
        (175_000, 6_220_800),
        (312_500, 8_368_000),
        (587_500, 12_800_000),
        (7_500, 2_188_800),
    ],
];
/// The complete board. No host-gated WLAN clock, both SOL lines wired.
pub const CONFIG: Config<'static> = Config {
    wlan: &WLAN,
    bluetooth: &BLUETOOTH,
    setup: &SETUP,
    shutdown: &SHUTDOWN,
    regulators: REGULATORS,
    bandwidth: &BANDWIDTH,
    clock: false,
    sol: true,
    timeouts: Timeouts::LINUX,
    retries: Retries::LINUX,
};
