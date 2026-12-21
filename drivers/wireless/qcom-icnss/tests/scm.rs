//! SCM firmware grants and cancellation-free ownership commits.
mod common;
use common::*;
use hw::{BusAddr, DmaBuffer, dma::HostDma};
use qcom_icnss::{
    Fault, Permissions, Resource,
    power::{ASSIGNMENT_BYTES, Grants, assign_region},
};
use qcom_icnss_model::WLAN;
use qmi::wlfw::Region;
use scm::memory::{HLOS, MSS_MSA, RW, WLAN as VM_WLAN, WLAN_CE};
use scm_model::Model;

#[test]
fn secure_and_normal_grants_use_distinct_destination_sets() {
    let (s, _, _) = world();
    let mut monitor = Model::default();
    let mut scratch = HostDma::new([0; ASSIGNMENT_BYTES], BusAddr(0x8000));
    for secure in [true, false] {
        let region = Region {
            address: MSA.base,
            size: 0x2000,
            secure,
        };
        s.run(assign_region(
            &mut monitor,
            &s,
            &mut scratch,
            MSA,
            region,
            true,
        ))
        .unwrap();
        let req = monitor.calls.last().unwrap();
        assert_eq!(req.command, scm::service::ASSIGN);
        assert_eq!(req.words()[3], 4);
        assert_eq!(req.words()[5], if secure { 48 } else { 72 });
        assert_eq!(scratch.read_u32_le(0), u32::from(HLOS));
        assert_eq!(scratch.read_u64_le(64), MSA.base);
        assert_eq!(scratch.read_u64_le(72), 0x2000);
        assert_eq!(scratch.read_u32_le(128), u32::from(MSS_MSA));
        assert_eq!(scratch.read_u32_le(132), u32::from(RW));
        assert_eq!(scratch.read_u32_le(152), u32::from(VM_WLAN));
        if !secure {
            assert_eq!(scratch.read_u32_le(176), u32::from(WLAN_CE));
        }
        s.run(assign_region(
            &mut monitor,
            &s,
            &mut scratch,
            MSA,
            region,
            false,
        ))
        .unwrap();
        let req = monitor.calls.last().unwrap();
        assert_eq!(req.words()[3], if secure { 8 } else { 12 });
        assert_eq!(req.words()[5], 24);
        assert_eq!(scratch.read_u32_le(128), u32::from(HLOS));
        assert_eq!(scratch.read_u32_le(132), u32::from(RW));
    }
}

#[test]
fn failed_second_grant_rolls_back_first_through_scm() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    let mut monitor = Model::default();
    let mut scratch = s.alloc(ASSIGNMENT_BYTES, 64);
    monitor.status(0);
    monitor.status(1);
    let mut action = async |r, on| {
        if let Resource::Assignment(region) = r {
            assign_region(&mut monitor, &s, &mut scratch, MSA, region, on)
                .await
                .is_ok()
        } else {
            p.change(r, on)
        }
    };
    let outcome = s.run(c.start(&mut m, &s, WLAN, &mut action));
    assert!(matches!(
        outcome,
        Err(qcom_icnss::Error::Device(Fault::Resource(
            Resource::Assignment(_)
        )))
    ));
    assert_eq!(monitor.calls.len(), 3);
    assert_eq!(monitor.calls[2].words()[5], 24);
    assert_eq!(c.assignments(), 0);
}
#[test]
fn scratch_must_not_alias_any_peer_owned_range() {
    let (s, _, _) = world();
    let mut monitor = Model::default();
    let mut scratch = HostDma::new([0; ASSIGNMENT_BYTES], BusAddr(MSA.base + 0x8000));
    let region = Region {
        address: MSA.base,
        size: 0x1000,
        secure: true,
    };
    assert_eq!(
        s.run(assign_region(
            &mut monitor,
            &s,
            &mut scratch,
            MSA,
            region,
            true
        )),
        Err(scm::Invalid::Scratch.into())
    );
    let fixed = qcom_icnss::Msa {
        permissions: Permissions::Fixed,
        ..MSA
    };
    assert_eq!(
        s.run(assign_region(
            &mut monitor,
            &s,
            &mut scratch,
            fixed,
            region,
            true
        )),
        Err(scm::Invalid::Region.into())
    );
    assert_eq!(monitor.calls, []);
}

#[test]
fn tracked_ownership_survives_cancellation_on_both_sides_of_the_scm_call() {
    use core::future::pending;
    for after in [false, true] {
        let (s, _, _) = world();
        let mut monitor = Model::default();
        let mut scratch = s.alloc(ASSIGNMENT_BYTES, 64);
        let mut grants = Grants::new(MSA).unwrap();
        let r = Region {
            address: MSA.base,
            size: 0x1000,
            secure: false,
        };
        for on in [true, false] {
            cancel(async {
                if !after {
                    pending::<()>().await;
                }
                grants
                    .change(&mut monitor, &s, &mut scratch, r, on)
                    .await
                    .unwrap();
                pending::<()>().await;
            });
            s.run(grants.change(&mut monitor, &s, &mut scratch, r, on))
                .unwrap();
            assert_eq!(grants.active().count(), usize::from(on));
        }
        assert_eq!(monitor.calls.len(), 2);
    }
}

#[test]
fn tracked_grants_reject_overlap_and_changed_permissions() {
    let (s, _, _) = world();
    let mut monitor = Model::default();
    let mut scratch = s.alloc(ASSIGNMENT_BYTES, 64);
    let mut grants = Grants::new(MSA).unwrap();
    let r = Region {
        address: MSA.base,
        size: 0x2000,
        secure: true,
    };
    let other = Region {
        address: MSA.base + 0x2000,
        ..r
    };
    for grant in [r, other] {
        s.run(grants.change(&mut monitor, &s, &mut scratch, grant, true))
            .unwrap();
    }
    for conflict in [
        Region { secure: false, ..r },
        Region {
            address: MSA.base + 0x1000,
            ..r
        },
    ] {
        for on in [true, false] {
            assert_eq!(
                s.run(grants.change(&mut monitor, &s, &mut scratch, conflict, on)),
                Err(scm::Invalid::Region.into())
            );
        }
    }
    let third = Region {
        address: MSA.base + 0x4000,
        ..r
    };
    assert_eq!(
        s.run(grants.change(&mut monitor, &s, &mut scratch, third, true)),
        Err(scm::Invalid::Region.into())
    );
    assert_eq!(monitor.calls.len(), 2);
    monitor.status(1);
    assert!(
        s.run(grants.change(&mut monitor, &s, &mut scratch, other, false))
            .is_err()
    );
    assert!(grants.active().eq([r, other]));
    for grant in [other, r] {
        s.run(grants.change(&mut monitor, &s, &mut scratch, grant, false))
            .unwrap();
    }
    assert_eq!(grants.active().count(), 0);
    assert_eq!(monitor.calls.len(), 5);
}

#[test]
fn full_scratch_mapping_and_carveout_are_disjoint() {
    let (s, _, _) = world();
    let mut monitor = Model::default();
    let mut scratch = HostDma::new(
        [0; ASSIGNMENT_BYTES + 64],
        BusAddr(MSA.base - ASSIGNMENT_BYTES as u64),
    );
    let r = Region {
        address: MSA.base,
        size: 0x1000,
        secure: true,
    };
    let mut grants = Grants::new(MSA).unwrap();
    assert_eq!(
        s.run(grants.change(&mut monitor, &s, &mut scratch, r, true)),
        Err(scm::Invalid::Scratch.into())
    );
    assert_eq!(monitor.calls.len(), 0);
    assert!(
        Grants::new(qcom_icnss::Msa {
            permissions: Permissions::Fixed,
            ..MSA
        })
        .is_err()
    );
}
