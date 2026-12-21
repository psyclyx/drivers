//! Registered DMA geometry and kernel signature rules.
use crate::{Config, wire};
#[kani::proof]
fn command_pages_do_not_alias() {
    let base: u64 = kani::any();
    let len: usize = kani::any();
    let split: usize = kani::any();
    if wire::partition(base, len, split) {
        assert!(split >= 4096 && len - split >= 4096);
        assert!(len <= u32::MAX as usize);
        let end = base + len as u64;
        let next = base + split as u64;
        assert!(base != 0 && base < next && next < end);
        assert_eq!(base % 4096, 0);
        assert_eq!(next % 4096, 0);
        assert_eq!(end % 4096, 0);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn kernel_default_only_lists_feature_service() {
    let cfg = Config::kernel(kani::any());
    let uid = kani::any();
    assert!(cfg.validate().is_ok());
    assert_eq!(cfg.service(uid).is_ok(), uid == qtee::FEATURE_VERSION);
    let server = kani::any();
    assert!(cfg.server(server).is_err());
}

#[kani::proof]
#[kani::unwind(3)]
fn method_cannot_forge_service_classes() {
    let uid: u32 = kani::any();
    let op: u16 = kani::any();
    let counts: u16 = kani::any();
    let services = [crate::Service {
        uid: 12,
        methods: &[crate::Method {
            operation: qtee::Operation(op),
            counts: qtee::Counts::packed(counts),
            received: &[crate::Received::Remote(uid)],
        }],
    }];
    let cfg = Config {
        services: &services,
        ..Config::kernel(1)
    };
    assert_eq!(
        cfg.validate().is_ok(),
        uid == 12 && op < 0xfffe && (counts >> 12) == 1
    );
}
