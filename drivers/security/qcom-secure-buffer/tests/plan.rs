//! Physical list and descriptor sizing invariants.
use proptest::prelude::*;
use qcom_secure_buffer::{Config, Error, Invalid, Vm};
use scm::memory::{Grant, HLOS, READ, RW, RWX, Region};
fn extents(pages: &[u16]) -> Vec<Region> {
    let mut base = 0x1000u64;
    pages
        .iter()
        .map(|&pages| {
            let size = u64::from(pages) * 4096;
            let r = Region { base, size };
            base += size + 4096;
            r
        })
        .collect()
}
#[test]
fn linux_aggregation_is_strict_and_allows_one_oversized_entry() {
    let ranges = extents(&[1, 511, 1, 1, 509, 1, 1024, 1]);
    let batches: Vec<_> = Config::LINUX
        .batches(&ranges)
        .unwrap()
        .map(|b| (b.start, b.end, b.bytes >> 12))
        .collect();
    assert_eq!(
        batches,
        [
            (0, 1, 1),
            (1, 2, 511),
            (2, 5, 511),
            (5, 6, 1),
            (6, 7, 1024),
            (7, 8, 1)
        ]
    );
}
#[test]
fn hard_section_limit() {
    let ranges = extents(&[1; 65]);
    let sizes: Vec<_> = Config::LINUX
        .batches(&ranges)
        .unwrap()
        .map(|b| b.end - b.start)
        .collect();
    assert_eq!(sizes, [32, 32, 1]);
}
#[test]
fn all_geometry_rejected_before_first_call() {
    let cfg = Config::LINUX;
    let a = Region {
        base: 0x1000,
        size: 0x3000,
    };
    let b = Region {
        base: 0x6000,
        size: 0x2000,
    };
    let c = Region {
        base: 0x8000,
        size: 0x1000,
    };
    assert!(cfg.batches(&[]).is_err());
    assert!(cfg.batches(&[c, a, b]).is_ok());
    for last in [
        a,
        b,
        c,
        Region {
            base: 0x3000,
            size: 0x2000,
        },
        Region {
            base: 0x8100,
            size: 0x1000,
        },
        Region { size: 0, ..a },
        Region {
            base: u64::MAX - 4095,
            size: 4096,
        },
    ] {
        assert_eq!(
            cfg.batches(&[c, a, b, last]).unwrap_err(),
            Error::Invalid(Invalid::Sections)
        );
    }
    for bad in [
        Config { sections: 0, ..cfg },
        Config {
            sections: 33,
            ..cfg
        },
        Config { bytes: 0, ..cfg },
        Config { page: 6000, ..cfg },
        Config { page: 128, ..cfg },
    ] {
        assert_eq!(
            bad.batches(&[a]).unwrap_err(),
            Error::Invalid(Invalid::Config)
        );
    }
}
#[test]
fn permissions_and_destination_width() {
    let cfg = Config::LINUX;
    let preview = Config {
        preview_read_only: true,
        ..cfg
    };
    assert_eq!(
        cfg.grant(Vm::Host),
        Grant {
            vmid: HLOS,
            permissions: RW
        }
    );
    assert_eq!(cfg.grant(Vm::CameraPreview).permissions, RW);
    assert_eq!(preview.grant(Vm::CameraPreview).permissions, READ);
    assert_eq!(Config::SM8850, preview);
    // linux: include/linux/firmware/qcom/qcom_scm.h of SM8850.
    for (vm, vmid) in [
        (Vm::Tz, 0x01),
        (Vm::ComputeDsp, 0x1e),
        (Vm::Trusted, 0x2d),
        (Vm::Oem, 0x31),
        (Vm::Soccp, 0x3c),
    ] {
        assert_eq!(
            preview.grant(vm),
            Grant {
                vmid,
                permissions: RW
            }
        );
    }
    assert_eq!(cfg.grant(Vm::Display).permissions, READ);
    assert_eq!(cfg.grant(Vm::Cdsp).permissions, RWX);
    let host = [cfg.grant(Vm::Host)];
    let all: Vec<_> = (0..64)
        .map(|vmid| Grant {
            vmid,
            permissions: READ,
        })
        .collect();
    assert_eq!(cfg.scratch_bytes(1, &host, &host), Ok(192));
    assert_eq!(cfg.scratch_bytes(1024, &all, &host), Ok(64 + 512 + 1536));
    assert_eq!(cfg.scratch_bytes(1024, &host, &all), Ok(64 + 512 + 1536));
    assert_eq!(
        cfg.scratch_bytes(0, &host, &host),
        Err(Error::Invalid(Invalid::Sections))
    );
}
proptest! {
 #[test]
 fn greedy_partition(pages in proptest::collection::vec(1u16..=39,1..120),limit in 1u8..=32,bytes in 4096u64..=200_000){
    let cfg=Config{sections:limit,bytes,..Config::LINUX};
    let regions=extents(&pages);
    let mut cursor=0;
    for b in cfg.batches(&regions).unwrap(){
        prop_assert_eq!(b.start,cursor);
        prop_assert!(b.end>b.start && b.end<=regions.len());
        prop_assert!(b.end-b.start<=usize::from(limit));
        prop_assert_eq!(b.bytes,regions[b.start..b.end].iter().map(|r|r.size).sum::<u64>());
        prop_assert!(b.bytes<bytes || b.end-b.start==1);
        if b.end<regions.len() && b.end-b.start<usize::from(limit){
            prop_assert!(b.bytes+regions[b.end].size>=bytes);
        }
        cursor=b.end;
    }
    prop_assert_eq!(cursor,regions.len());
 }
}
