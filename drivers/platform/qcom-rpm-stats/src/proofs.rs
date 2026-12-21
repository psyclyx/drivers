//! Record aperture and address arithmetic.
use crate::{Layout, MasterConfig, Version};
use hw::BusAddr;
#[kani::proof]
fn master() {
    let cfg = MasterConfig {
        version: if kani::any() {
            Version::V1
        } else {
            Version::V2
        },
        count: kani::any(),
        stride: kani::any(),
        span: kani::any(),
    };
    let i: usize = kani::any();
    if let Ok(off) = cfg.offset(i) {
        assert!(i < cfg.count);
        assert_eq!(off & 3, 0);
        assert!(off + cfg.version.bytes() <= cfg.span);
    }
}
#[kani::proof]
fn directory() {
    let base = BusAddr(kani::any());
    let offset: u32 = kani::any();
    let layout = if kani::any() {
        Layout::Rpmh
    } else {
        Layout::Rpm
    };
    if let Some(addr) = layout.address(base, offset) {
        assert_eq!(addr.0 & 3, 0);
        assert!(addr.0 >= base.0);
        assert!(addr.0 + 95 >= addr.0);
    }
}
