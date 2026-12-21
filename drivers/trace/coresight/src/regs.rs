//! CoreSight management registers in the 4 KiB component page.
//! linux: coresight-priv.h, coresight-core.c.
use hw::regmap::{RegInfo, RegMap};
hw::regs! {
    /// Common component registers.
    pub map MANAGEMENT {
        /// Claim tags, write one to set.
        CLAIMSET: u32 = 0xfa0, unordered;
        /// Active tags, write one to clear.
        CLAIMCLR: u32 = 0xfa4, unordered;
        /// Software lock access.
        LAR: u32 = 0xfb0, unordered;
        /// Software lock status.
        LSR: u32 = 0xfb4, unordered;
        /// Authorization status.
        AUTHSTATUS: u32 = 0xfb8, unordered;
        /// Device architecture.
        DEVARCH: u32 = 0xfbc, unordered;
        /// Device identification extension 2.
        DEVID2: u32 = 0xfc0, unordered;
        /// Device identification extension 1.
        DEVID1: u32 = 0xfc4, unordered;
        /// Device identification.
        DEVID: u32 = 0xfc8, unordered;
        /// Device type.
        DEVTYPE: u32 = 0xfcc, unordered;
        /// Peripheral identity bytes.
        PERIPH_ID: u32 = 0xfe0, array(4,4), unordered;
        /// Component identity bytes.
        PCELL_ID: u32 = 0xff0, array(4,4), unordered;
    }
}
/// Self-hosted tag. Leave external ownership tags untouched.
pub const SELF_HOSTED: u32 = 2;
/// Value defined by the CoreSight software register lock protocol.
pub const ACCESS: u32 = 0xc5ac_ce55;
/// Include the common management rows in a component's audit map.
///
/// # Panics
///
/// Use at compile time with `N = own.len() + MANAGEMENT.len()`.
#[must_use]
pub const fn map<const N: usize>(own: RegMap) -> [RegInfo; N] {
    assert!(N == own.len() + MANAGEMENT.len());
    let mut out = [MANAGEMENT[0]; N];
    let mut i = 0;
    while i < N {
        out[i] = if i < own.len() {
            own[i]
        } else {
            MANAGEMENT[i - own.len()]
        };
        i += 1;
    }
    out
}
