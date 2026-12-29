//! Bluetooth supplies of a WCN7850, the predecessor.
//!
//! linux: hci_qca.c qca_soc_data_wcn7850 and qca_regulator_init. Mainline
//! sets loads only and leaves voltages to the device tree. The sequence is
//! that of this crate: supplies, BT_EN low for 50 ms, high, 50 ms. The
//! discharge wait after both enables were low is btpower's and only makes
//! a start longer. Mainline has no retention.
use crate::{Config, Rail, Regulators, Retries, Timeouts, aop::Margins};
use core::time::Duration;

const fn rail(load: u32) -> Rail {
    Rail {
        voltage: None,
        load_ua: Some(load),
        settle: Duration::ZERO,
        relax: false,
    }
}
/// vddio, vddaon, vdddig, vddrfa0p8, vddrfa1p2, vddrfa1p9.
pub const BLUETOOTH: [Rail; 6] = [
    rail(5_000),
    rail(26_000),
    rail(126_000),
    rail(102_000),
    rail(257_000),
    rail(302_000),
];
/// Bluetooth alone. Add the WLAN supplies if this controller owns WLAN_EN.
/// Otherwise the board reports the level its owner drives. The board also
/// gates the optional 32 kHz clock along with vddrfa1p9.
pub const CONFIG: Config<'static> = Config {
    wlan: &[],
    bluetooth: &BLUETOOTH,
    setup: &[],
    shutdown: &[],
    regulators: Regulators {
        pins: &[],
        domains: &[],
        margins: Margins::LINUX,
    },
    bandwidth: &[],
    clock: false,
    sol: false,
    timeouts: Timeouts::LINUX,
    retries: Retries::LINUX,
};
