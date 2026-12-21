//! Batch geometry, progress and VM policy.
use crate::{Config, Vm};
use scm::memory::{READ, RW, RWX, Region};
#[kani::proof]
fn linux_permissions() {
    let cfg = Config {
        preview_read_only: kani::any(),
        ..Config::LINUX
    };
    assert_eq!(cfg.grant(Vm::Display).permissions, READ);
    assert_eq!(
        cfg.grant(Vm::CameraPreview).permissions,
        if cfg.preview_read_only { READ } else { RW }
    );
    assert_eq!(cfg.grant(Vm::Cdsp).permissions, RWX);
    assert_eq!(cfg.grant(Vm::Host).permissions, RW);
}
#[kani::proof]
#[kani::unwind(5)]
fn every_batch_progresses_and_fits() {
    let mut regions = [Region { base: 0, size: 0 }; 3];
    for r in &mut regions {
        r.size = kani::any();
        kani::assume(r.size > 0);
    }
    let at = kani::any::<u8>() as usize;
    let reverse: bool = kani::any();
    let cfg = Config::LINUX;
    if let Some(b) = cfg.batch(&regions, at, reverse) {
        assert!(b.start < b.end && b.end <= 3);
        assert_eq!(if reverse { b.end } else { b.start }, at);
        assert!(b.bytes > 0);
        assert!(b.bytes < cfg.bytes || b.end - b.start == 1);
    } else {
        assert!(at > 3 || (at == 0 && reverse) || (at == 3 && !reverse))
    }
}

#[kani::proof]
#[kani::unwind(3)]
fn arbitrary_pair_requires_disjoint_extents() {
    let regions = [
        Region {
            base: kani::any::<u64>() & !4095,
            size: kani::any::<u64>() & !4095,
        },
        Region {
            base: kani::any::<u64>() & !4095,
            size: kani::any::<u64>() & !4095,
        },
    ];
    if Config::LINUX.validate(&regions).is_ok() {
        let left = regions[0];
        let right = regions[1];
        assert!(left.size > 0 && right.size > 0);
        assert!(left.base + left.size <= right.base || right.base + right.size <= left.base);
    } else {
        assert!(regions[0].intersects(regions[1]));
    }
}
