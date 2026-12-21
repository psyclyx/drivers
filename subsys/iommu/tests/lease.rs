//! Fixed IOVA plan ownership, cancellation and recovery.
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, testing::assert_send, time::ms};
use iommu::{
    Access, Domain, PageSizes, Prot, inv,
    lease::{Error, Invalid, Lease, Mapping},
};
use iommu_model::{Channel, Space};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const PAGE: u64 = 4096;
const PLAN: [Mapping; 3] = [
    Mapping {
        iova: 0x1000,
        pa: 0x10000,
        len: PAGE,
        prot: Prot::READ,
    },
    Mapping {
        iova: 0x3000,
        pa: 0x20000,
        len: 3 * PAGE,
        prot: Prot::RW,
    },
    Mapping {
        iova: 0x8000,
        pa: 0x30000,
        len: PAGE,
        prot: Prot::WRITE.with(Prot::MMIO),
    },
];

#[test]
fn geometry_offsets_and_ranges() {
    assert_eq!(
        Mapping::cover(0x3001, 0x20001, 3 * PAGE - 1, Prot::RW, PAGE),
        Ok(PLAN[1])
    );
    for (iova, pa, len, prot, granule, why) in [
        (1, 2, 1, Prot::READ, PAGE, Invalid::Alignment),
        (1, 1, 1, Prot::NONE, PAGE, Invalid::Attributes),
        (
            1,
            1,
            1,
            Prot::RW | Prot::MMIO | Prot::CACHE,
            PAGE,
            Invalid::Attributes,
        ),
        (1, 1, 0, Prot::RW, PAGE, Invalid::Range),
        (1, 1, u64::MAX, Prot::RW, PAGE, Invalid::Range),
        (u64::MAX, u64::MAX, 1, Prot::RW, PAGE, Invalid::Range),
        (1, 1, 1, Prot::RW, 0, Invalid::Geometry),
        (1, 1, 1, Prot::RW, 3, Invalid::Geometry),
    ] {
        assert_eq!(Mapping::cover(iova, pa, len, prot, granule), Err(why));
    }
    let domain = Space::new(PageSizes::SZ_4K, 15, true);
    assert_eq!(Lease::new(&domain, &PLAN).err(), Some(Invalid::Range));
    let last = Mapping {
        iova: 0x7000,
        ..PLAN[0]
    };
    assert_eq!(last.validate(&domain), Ok(()));
    assert_eq!(
        Mapping { pa: 7, ..last }.validate(&domain),
        Err(Invalid::Alignment)
    );
    assert_eq!(Lease::new(&domain, &[]).err(), Some(Invalid::Empty));
    let alias = [
        PLAN[1],
        Mapping {
            iova: 0x5000,
            ..last
        },
    ];
    assert_eq!(Lease::new(&domain, &alias).err(), Some(Invalid::Overlap));
    let adjacent = [
        PLAN[1],
        Mapping {
            iova: 0x6000,
            ..last
        },
    ];
    assert!(Lease::new(&domain, &adjacent).is_ok());
    assert_eq!(domain.maps.len(), 0);
}

#[test]
fn caller_records_validate_and_retire_without_a_copy() {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct Identity(u64);
    impl From<Identity> for Mapping {
        fn from(page: Identity) -> Self {
            Self {
                iova: page.0,
                pa: page.0,
                len: 4096,
                prot: Prot::RW,
            }
        }
    }
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut i = Channel::default();
    let plan = [Identity(0x9000), Identity(0x4000)];
    assert_eq!(
        Lease::from_entries(&d, &[plan[0]; 2]).err(),
        Some(Invalid::Overlap)
    );
    assert_eq!(
        Lease::from_entries(&d, &[Identity(1)]).err(),
        Some(Invalid::Alignment)
    );
    let mut lease = Lease::from_entries(&d, &plan).unwrap();
    assert_eq!(lease.mappings(), plan);
    h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
    assert_eq!(lease.mapped(), 2);
    for r in plan {
        assert_eq!(d.translate(r.0, Access::Write), Some(r.0));
    }
    h.run(lease.release(&h, &mut d, &mut i)).unwrap();
    assert_eq!(lease.mapped(), 0);
    assert!(lease.is_clear());
}

#[test]
fn permissions_retire_in_reverse_order_and_repeat() {
    for caches in [false, true] {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut d = Space::new(PageSizes::SZ_4K, 35, caches);
        let mut i = Channel::default();
        let mut lease = Lease::new(&d, &PLAN).unwrap();
        assert_eq!(lease.mappings(), PLAN);
        for _ in 0..2 {
            assert!(lease.is_clear() && !lease.active());
            for _ in 0..2 {
                h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
            }
            assert_eq!(lease.owned(), PLAN.len());
            assert!(lease.active() && !lease.pending());
            for m in PLAN {
                for (access, prot) in [(Access::Write, Prot::WRITE), (Access::Read, Prot::READ)] {
                    let last = m.len - 1;
                    assert_eq!(
                        d.translate(m.iova + last, access),
                        m.prot.contains(prot).then_some(m.pa + last)
                    );
                }
            }
            for _ in 0..2 {
                h.run(lease.release(&h, &mut d, &mut i)).unwrap();
            }
            assert!(lease.is_clear());
            assert_eq!(d.maps.len(), 0);
            assert_eq!(i.log, d.done);
            let suffix = &i.log[i.log.len() - PLAN.len()..];
            assert!(suffix.iter().all(|f| f.release));
            assert!(
                suffix
                    .iter()
                    .map(|f| f.iova)
                    .eq(PLAN.iter().rev().map(|m| m.iova))
            );
        }
    }
}

#[test]
fn cancellation_during_each_install_and_retirement() {
    for n in 0..PLAN.len() {
        for activating in [true, false] {
            let h = Sim::new(FlatRegs::new(0), DMA_BASE);
            let mut d = Space::default();
            let mut i = Channel::default();
            let mut lease = Lease::new(&d, &PLAN).unwrap();
            let limit = ms(n as u64 * 5 + 1);
            if activating {
                i.delay = ms(5);
                assert!(
                    h.run_within(limit, lease.activate(&h, &mut d, &mut i))
                        .is_none()
                );
            } else {
                h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
                i.delay = ms(5);
                assert!(
                    h.run_within(limit, lease.release(&h, &mut d, &mut i))
                        .is_none()
                );
            }
            let index = if activating { n } else { PLAN.len() - 1 - n };
            let m = PLAN[index];
            assert_eq!(lease.owned(), index + 1);
            assert_eq!(lease.mapped(), index + usize::from(activating));
            assert!(lease.pending() && !lease.active());
            let data = HostDma::new([1], BusAddr(PLAN[0].pa));
            assert!(lease.remap(&d, 0, data).is_err());
            assert_eq!(lease.flush().copied(), d.pending());
            assert_eq!(d.iova_to_phys(m.iova), activating.then_some(m.pa));
            let access = if m.prot.contains(Prot::READ) {
                Access::Read
            } else {
                Access::Write
            };
            assert_eq!(d.translate(m.iova, access), (!activating).then_some(m.pa));
            i.fail = true;
            assert_eq!(
                h.run(lease.release(&h, &mut d, &mut i)),
                Err(Error::Invalidate(index, Kind::Device))
            );
            assert_eq!(lease.owned(), index + 1);
            assert!(lease.pending());
            assert_eq!(
                h.run(lease.activate(&h, &mut d, &mut i)),
                Err(Error::Releasing)
            );
            h.run(lease.release(&h, &mut d, &mut i)).unwrap();
            assert!(lease.is_clear() && !lease.pending());
            assert_eq!(d.maps.len(), 0);
            assert_eq!(d.translate(m.iova, access), None);
            assert_eq!(i.log, d.done);
            assert_eq!(
                i.log.len(),
                2 * if activating { index + 1 } else { PLAN.len() }
            );
        }
    }
}

#[test]
fn rejected_edits_leave_the_prefix_and_resume() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for n in 0..PLAN.len() {
        let mut d = Space::default();
        d.fail = Some(n);
        let mut i = Channel::default();
        let mut lease = Lease::new(&d, &PLAN).unwrap();
        assert_eq!(
            h.run(lease.activate(&h, &mut d, &mut i)),
            Err(Error::Map(n, Kind::Device))
        );
        assert_eq!(lease.owned(), n);
        i.fail = true;
        assert_eq!(
            h.run(lease.activate(&h, &mut d, &mut i)),
            Err(Error::Invalidate(n, Kind::Device))
        );
        assert_eq!(lease.owned(), n + 1);
        h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
        assert!(lease.active());
        assert_eq!(i.log.len(), PLAN.len());
        d.reject_unmap = true;
        assert_eq!(
            h.run(lease.release(&h, &mut d, &mut i)),
            Err(Error::Unmap(2, Kind::Device))
        );
        assert_eq!(lease.owned(), PLAN.len());
        assert!(!lease.active());
        h.run(lease.release(&h, &mut d, &mut i)).unwrap();
        assert!(lease.is_clear());
    }
}

#[test]
fn rollback_never_withdraws_an_existing_page() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut i = Channel::default();
    let middle = PLAN[1].iova + PAGE;
    let mut f = d.map(&h, middle, 0x80000, PAGE, Prot::RW).unwrap();
    h.run(inv::complete(&h, &mut d, &mut i, &mut f)).unwrap();
    let mut lease = Lease::new(&d, &PLAN).unwrap();
    assert_eq!(
        h.run(lease.activate(&h, &mut d, &mut i)),
        Err(Error::Map(1, Kind::Invalid))
    );
    assert_eq!(lease.owned(), 1);
    h.run(lease.release(&h, &mut d, &mut i)).unwrap();
    assert_eq!(d.maps.len(), 1);
    assert_eq!(d.translate(middle + 12, Access::Write), Some(0x8000c));
    assert!(!i.log.iter().any(|f| f.iova == middle && f.release));
}

#[test]
fn reject_wrong_geometry_and_stale_translation() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut i = Channel::default();
    let mut lease = Lease::new(&d, &PLAN).unwrap();
    h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
    let mut wrong = Space::new(PageSizes::SZ_4K, 29, true);
    assert_eq!(
        h.run(lease.release(&h, &mut wrong, &mut i)),
        Err(Error::Geometry)
    );
    // The host has substituted a different backing page. Preserve it.
    let base = PLAN[2].iova;
    d.maps.get_mut(&base).unwrap().0 += PAGE;
    assert_eq!(
        h.run(lease.release(&h, &mut d, &mut i)),
        Err(Error::Ownership(2))
    );
    assert_eq!(d.maps.len(), 3);
    d.maps.get_mut(&base).unwrap().0 = PLAN[2].pa;
    h.run(lease.release(&h, &mut d, &mut i)).unwrap();
    assert!(lease.is_clear());
}

#[test]
fn remap_checks_activation_page_identity_and_ownership() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut i = Channel::default();
    let mut lease = Lease::new(&d, &PLAN).unwrap();
    let m = PLAN[1];
    let mut bytes = HostDma::new(vec![0x55; m.len as usize], BusAddr(m.pa));
    assert!(lease.remap(&d, 1, &mut bytes).is_err());
    h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
    assert!(lease.remap(&d, 0, &mut bytes).is_err());
    assert!(lease.remap(&d, usize::MAX, &mut bytes).is_err());
    let mut wrong = Space::new(PageSizes::SZ_4K, 29, true);
    wrong.maps = d.maps.clone();
    assert!(lease.remap(&wrong, 1, &mut bytes).is_err());
    let mut stale = Space::default();
    stale.maps.insert(m.iova, (m.pa, PAGE, Prot::RW));
    stale
        .maps
        .insert(m.iova + PAGE, (m.pa + PAGE * 5, PAGE, Prot::RW));
    stale
        .maps
        .insert(m.iova + 2 * PAGE, (m.pa + 2 * PAGE, PAGE, Prot::RW));
    assert!(lease.remap(&stale, 1, &mut bytes).is_err());
    let mut mapped = lease.remap(&d, 1, bytes).ok().unwrap();
    assert_eq!(mapped.bus_addr(), BusAddr(m.iova));
    assert_eq!(mapped.original(), BusAddr(m.pa));
    mapped.write_u32_le(m.len as usize - 4, 0x1234_5678);
    let bytes = mapped.into_inner();
    h.run(lease.release(&h, &mut d, &mut i)).unwrap();
    let original = lease.remap(&d, 1, bytes).err().unwrap();
    assert_eq!(original.read_u32_le(m.len as usize - 4), 0x1234_5678);
    assert_eq!(original.bus_addr(), BusAddr(m.pa));
}

#[test]
fn remap_exclusive_end_mmio_and_overflow() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut i = Channel::default();
    let mut lease = Lease::new(&d, &PLAN).unwrap();
    h.run(lease.activate(&h, &mut d, &mut i)).unwrap();
    let m = PLAN[1];
    let end = m.pa + m.len;
    for (index, base, len) in [
        (1, m.pa - 1, 8),
        (1, m.pa, 0),
        (1, end, 1),
        (1, end - 7, 8),
        (1, u64::MAX - 3, 8),
        (2, PLAN[2].pa, 4),
    ] {
        let dma = HostDma::new(vec![0xa4; len], BusAddr(base));
        let original = lease.remap(&d, index, dma).err().unwrap();
        assert_eq!(original.len(), len);
        assert_eq!(original.bus_addr(), BusAddr(base));
    }
    let tail = HostDma::new([0; 7], BusAddr(end - 7));
    let mapped = lease.remap(&d, 1, tail).ok().unwrap();
    assert_eq!(mapped.bus_addr(), BusAddr(m.iova + m.len - 7));
    h.run(lease.release(&h, &mut d, &mut i)).unwrap();
}

#[test]
fn leases_and_retries_are_send() {
    let mut d = Space::default();
    let mut i = Channel::default();
    let mut lease = Lease::new(&d, &PLAN).unwrap();
    assert_send(&lease.activate(&NopHal, &mut d, &mut i));
    assert_send(&lease.release(&NopHal, &mut d, &mut i));
}

proptest! {
    #[test]
    fn bounded_buffer_offset(base in 0x1_0000u64..0x3_0000,bytes in 0usize..=0x4000) {
        let h=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut d=Space::default();
        let mut i=Channel::default();
        let mut lease=Lease::new(&d,&PLAN).unwrap();
        h.run(lease.activate(&h,&mut d,&mut i)).unwrap();
        let m=PLAN[1];
        let data=HostDma::new(vec![0;bytes],BusAddr(base));
        let mapped=lease.remap(&d,1,data);
        prop_assert_eq!(mapped.is_ok(),base>=m.pa && bytes>0 && base+bytes as u64<=m.pa+m.len);
        if let Ok(mapping)=mapped {
            prop_assert_eq!(mapping.bus_addr().0,m.iova+(base-m.pa));
            prop_assert_eq!(mapping.len(),bytes);
        }
        h.run(lease.release(&h,&mut d,&mut i)).unwrap();
    }

    #[test]
    fn rounded_extent_is_minimal(iova:u32,delta:u16,len in 1u32..=u32::MAX,shift in 0u8..32){
        let base=u64::from(iova);
        let page=1u64<<shift;
        let pa=base+page*u64::from(delta);
        let m=Mapping::cover(base,pa,u64::from(len),Prot::RW,page).unwrap();
        prop_assert!(m.iova<=base && base-m.iova<page);
        prop_assert_eq!(pa-m.pa,base-m.iova);
        let end=base+u64::from(len);
        prop_assert!(m.iova+m.len>=end && m.iova+m.len-end<page);
        prop_assert_eq!((m.iova|m.pa|m.len)&(page-1),0);
    }

    #[test]
    fn intervals_match_wide_reference(a:u64,b:u64,x:u64,y:u64){
        let first=Mapping{iova:a,len:x,..PLAN[0]};
        let second=Mapping{iova:b,len:y,..PLAN[1]};
        let lo=u128::from(a.max(b));
        let hi=(u128::from(a)+u128::from(x)).min(u128::from(b)+u128::from(y));
        prop_assert_eq!(first.overlaps(second),lo<hi);
        prop_assert_eq!(first.overlaps(second),second.overlaps(first));
    }
}
