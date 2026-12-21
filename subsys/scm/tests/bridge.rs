//! VM lists and size/permission packing at the service boundary.
use proptest::prelude::*;
use scm::{
    Arg::Value,
    Error, Invalid, Request,
    bridge::{Access, Policy, delete, enable},
    memory::{READ, RW, RWX, Region, WRITE},
    service::{BRIDGE_CREATE, BRIDGE_DELETE, BRIDGE_ENABLE},
};
const REGION: Region = Region {
    base: 0x0004_0000_1000,
    size: 0x0080_0000,
};
#[test]
fn host_and_hypervisor() {
    assert_eq!(enable(), Request::new(BRIDGE_ENABLE, []));
    assert_eq!(
        delete(u64::MAX),
        Request::new(BRIDGE_DELETE, [Value(u64::MAX)])
    );
    for (policy, ns, size, ids) in [
        (Policy::HOST, 6, 0x0080_0200, 3),
        (Policy::HYPERVISOR, 0, 0x0080_001a, 0),
    ] {
        assert_eq!(
            policy.create(REGION),
            Ok(Request::new(
                BRIDGE_CREATE,
                [
                    Value(REGION.base | ns),
                    Value(REGION.base | 6),
                    Value(size),
                    Value(ids)
                ]
            ))
        );
    }
}
#[test]
fn all_four_vms() {
    let access = &[
        Access {
            vmid: 0xdead,
            permissions: READ,
        },
        Access {
            vmid: 0,
            permissions: WRITE,
        },
        Access {
            vmid: 0xbeef,
            permissions: RW,
        },
        Access {
            vmid: 0xffff,
            permissions: RWX,
        },
    ];
    let r = Policy {
        access,
        secure: READ,
        hypervisor: true,
    }
    .create(REGION)
    .unwrap();
    assert_eq!(r.arginfo(), 4);
    assert_eq!(
        &r.words()[..4],
        &[
            REGION.base | 0o4267,
            REGION.base | 4,
            REGION.size | 0x81a,
            0xdead_0000_beef_ffff
        ]
    );
}
#[test]
fn reject_malformed_policy_and_region() {
    for (base, size) in [(0, 0), (0, 1), (1, 4096), (4096, u64::MAX - 4095)] {
        assert_eq!(
            Policy::HOST.create(Region { base, size }),
            Err(Error::Invalid(Invalid::Region))
        );
    }
    let a = Policy::HOST.access[0];
    let b = Access {
        permissions: READ,
        ..a
    };
    for access in [
        &[][..],
        &[a, b],
        &[a; 5],
        &[Access {
            permissions: 8,
            ..a
        }],
        &[Access {
            permissions: 0,
            ..a
        }],
    ] {
        assert_eq!(
            Policy {
                access,
                ..Policy::HOST
            }
            .create(REGION),
            Err(Error::Invalid(Invalid::Owners))
        );
    }
    for secure in [0, 8, 31, 255] {
        assert!(
            Policy {
                secure,
                ..Policy::HOST
            }
            .create(REGION)
            .is_err()
        );
    }
}
proptest! {
 #[test]
 fn packed_vm_list(vms in proptest::collection::vec((any::<u16>(),1..=7u8),1..=4)){
    let access:Vec<_>=vms.iter().map(|&(vmid,permissions)|Access{vmid,permissions}).collect();
    let q=Policy{access:&access,..Policy::HOST}.create(REGION);
    let unique=vms.iter().enumerate().all(|(i,a)|vms[..i].iter().all(|b|a.0!=b.0));
    prop_assert_eq!(q.is_ok(),unique);
    if let Ok(r)=q{
        for(i,&(id,perm))in vms.iter().rev().enumerate(){
            prop_assert_eq!((r.words()[3]>>(i*16))as u16,id);
            prop_assert_eq!(((r.words()[0]>>(i*3))&7)as u8,perm);
        }
    }
 }
}
