//! AP, wireless and firmware mapping geometry, ownership and faults.
use hw::{
    BusAddr, DmaBuffer, Kind, NopHal, Segment,
    dma::HostDma,
    testing::ZeroMmio,
    time::{ms, us},
};
use iommu::{
    Access, Domain, PageSizes, Prot,
    lease::{Invalid, Mapping},
};
use iommu_model::{Channel, Space};
use qcom_ipa::smmu::{
    Bank, Context, Entry, FILTER_BYTES, FILTER_TABLE, Filters, Physical, Pool, Width,
};
use qcom_smem::{Config, Controller as Smem, Target};
use qcom_smem_model::{Model, firmware};
use sim::{DMA_BASE, Sim};
#[path = "smmu/v500.rs"]
mod v500;
const POOL: Pool = Pool {
    start: 0x10000,
    bytes: 0x8000,
};
fn bank(d: &impl Domain, context: Context) -> Bank {
    Bank::new(d, context, Width::Bits32, true, Some(POOL)).unwrap()
}
fn phys(start: u64, bytes: u32) -> Physical {
    Physical { start, bytes }
}
#[test]
fn no_dynamic_pool_aliases_even_after_page_rounding() {
    let domain = Space::new(PageSizes::SZ_4K, 40, false);
    for context in [Context::Ap, Context::Uc] {
        let b = bank(&domain, context);
        for (start, len) in [(0x10000, 1), (0xfff0, 17), (0x17fff, 1), (0xf000, 0xa000)] {
            assert_eq!(b.peer(start, phys(start, len)), Err(Invalid::Overlap));
        }
        for (start, len) in [(0xff00, 256), (0x18000, 4096), (0xffff_ffff, 1)] {
            b.peer(start, phys(start, len)).unwrap();
        }
        assert_eq!(b.peer(0xffff_ffff, phys(0xfff, 2)), Err(Invalid::Range));
        let wide = Bank::new(&domain, context, Width::Wide, true, None).unwrap();
        wide.peer(0xffff_ffff, phys(0xfff, 2)).unwrap();
        assert_eq!(wide.peer(1 << 40, phys(0, 4)), Err(Invalid::Range));
        assert_eq!(wide.peer(0, phys(1, 4)), Err(Invalid::Alignment));
        assert_eq!(wide.peer(0, phys(4096, 0)), Err(Invalid::Range));
        for p in [
            Pool { start: 0, bytes: 0 },
            Pool {
                start: 1 << 32,
                bytes: 1,
            },
            Pool {
                start: u64::MAX,
                bytes: 1,
            },
        ] {
            assert!(Bank::new(&domain, context, Width::Bits32, true, Some(p)).is_err());
        }
    }
    let reserved = Bank::new(
        &domain,
        Context::Ap,
        Width::Wide,
        true,
        Some(Pool {
            start: 0x1f00,
            bytes: 1,
        }),
    )
    .unwrap();
    assert_eq!(reserved.peer(0x1000, phys(0, 1)), Err(Invalid::Overlap));
    for context in [Context::Wlan, Context::Wigig] {
        let b = bank(&domain, context);
        b.peer(0x10000, phys(0x3000, 1)).unwrap();
        assert_eq!(b.imem(phys(0x1000, 4)), Err(Invalid::Geometry));
    }
}
#[test]
fn additional_mappings_are_device_only_across_both_clients() {
    let d = Space::new(PageSizes::SZ_4K, 40, false);
    for context in [Context::Wlan, Context::Ap] {
        let b = Bank::new(&d, context, Width::Wide, true, None).unwrap();
        let entry = b.additional(0x20c, 0x420c, 0xe00).unwrap();
        assert_eq!(entry.segment(), Segment::new(BusAddr(0x20c), 0xe00));
        assert_eq!(
            entry.mapping(),
            Mapping {
                iova: 0,
                pa: 0x4000,
                len: 8192,
                prot: Prot::RW | Prot::NOEXEC | Prot::MMIO
            }
        );
        assert_eq!(b.additional(0x200, 0x420c, 1), Err(Invalid::Alignment));
        for (io, pa) in [(u32::MAX, 4095), (4095, u32::MAX)] {
            assert_eq!(b.additional(io, pa, 2), Err(Invalid::Range));
        }
        assert_eq!(b.registers(0x20c, phys(0x420c, 0xe00)), Ok(entry));
    }
    for context in [Context::Uc, Context::Wigig] {
        assert_eq!(
            bank(&d, context).additional(0, 0, 1),
            Err(Invalid::Geometry)
        );
    }
}
#[test]
fn checked_cross_domain_peer_plan_preserves_direction() {
    let domain = Space::default();
    let b = bank(&domain, Context::Ap);
    let tx = Mapping {
        iova: 0x2000,
        pa: 0x4000,
        len: 4096,
        prot: Prot::READ | Prot::CACHE | Prot::NOEXEC,
    };
    let door = Mapping {
        iova: 0x3000,
        pa: 0x5000,
        len: 4096,
        prot: Prot::WRITE | Prot::MMIO | Prot::NOEXEC,
    };
    let peer = [tx, door];
    let lease = b.lease(&domain, &peer).unwrap();
    assert_eq!(lease.mappings(), peer);
    let alias = Mapping {
        iova: POOL.start,
        ..tx
    };
    assert_eq!(
        b.lease(&domain, &[door, alias]).unwrap_err(),
        Invalid::Overlap
    );
    assert_eq!(b.lease(&domain, &[tx, tx]).unwrap_err(), Invalid::Overlap);
    assert_eq!(
        b.lease(&Space::new(PageSizes::SZ_4K, 30, true), &peer)
            .unwrap_err(),
        Invalid::Geometry
    );
}
#[test]
fn disjoint_physical_pages_form_one_checked_span() {
    let mut d = Space::default();
    let b = bank(&d, Context::Uc);
    let mut invalid = Channel::default();
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut scratch = [Entry::EMPTY; 4];
    let parts = [phys(0xc004, 4092), phys(0xa000, 8192), phys(0x3000, 12)];
    let entries = b.scatter(0x2004, &parts, &mut scratch).unwrap();
    let mut lease = b.lease(&d, entries).unwrap();
    assert_eq!(lease.mappings().len(), 3);
    h.run(lease.activate(&h, &mut d, &mut invalid)).unwrap();
    for (i, pa) in [
        (0x2004, 0xc004),
        (0x2fff, 0xcfff),
        (0x3000, 0xa000),
        (0x4fff, 0xbfff),
        (0x500b, 0x300b),
    ] {
        assert_eq!(d.translate(i, Access::Write), Some(pa));
    }
    h.run(lease.release(&h, &mut d, &mut invalid)).unwrap();
    assert!(lease.is_clear());
    assert_eq!(d.translate(0x2004, Access::Read), None);
    assert_eq!(b.scatter(0, &[], &mut scratch), Err(Invalid::Empty));
    assert!(b.scatter(0x2004, &parts, &mut scratch[..2]).is_err());
    assert_eq!(
        b.scatter(0x2004, &[phys(0xc004, 4091), parts[1]], &mut scratch),
        Err(Invalid::Alignment)
    );
    assert_eq!(
        b.scatter(0x2004, &[parts[0], phys(0xa004, 1)], &mut scratch),
        Err(Invalid::Alignment)
    );
}
#[test]
fn prefix_failures_retry_and_cancellation_retires_only_owned_entries() {
    let h = Sim::new(Model::default(), DMA_BASE);
    for failure in [None, Some(0), Some(1)] {
        let mut d = Space::default();
        let b = bank(&d, Context::Ap);
        let entries = [
            b.imem(phys(0x4000, 2432)).unwrap(),
            b.additional(0x3010, 0x5010, 4).unwrap(),
        ];
        let mut lease = b.lease(&d, &entries).unwrap();
        let mut invalid = Channel {
            delay: ms(1),
            ..Channel::default()
        };
        d.fail = failure;
        let first = h.run_within(us(25), lease.activate(&h, &mut d, &mut invalid));
        if failure == Some(0) {
            assert!(first.unwrap().is_err());
        } else {
            assert_eq!(first, None);
            assert!(lease.pending());
            assert_eq!(d.translate(0x4000, Access::Read), None);
            assert_eq!(
                h.run(lease.activate(&h, &mut d, &mut invalid)).is_err(),
                failure.is_some()
            );
        }
        let owned = failure.unwrap_or(2);
        assert_eq!(lease.owned(), owned);
        if owned > 0 {
            assert_eq!(d.translate(0x4000, Access::Read), Some(0x4000));
            assert_eq!(
                h.run_within(us(25), lease.release(&h, &mut d, &mut invalid)),
                None
            );
            assert_eq!(lease.owned(), owned);
            assert!(lease.pending());
            invalid.fail = true;
            assert!(h.run(lease.release(&h, &mut d, &mut invalid)).is_err());
        }
        h.run(lease.release(&h, &mut d, &mut invalid)).unwrap();
        assert_eq!(invalid.log.len(), owned * 2);
        assert!(lease.is_clear());
        assert_eq!(d.translate(0x4000, Access::Read), None);
    }
}
#[test]
fn smem_allocation_is_exact_and_existing_data_survives() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mem = h.alloc(65536, 4096);
    let mut s = Smem::new(h.mmio(), mem, Config::APPS).unwrap();
    h.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[4], 530));
    h.run(s.start(&h)).unwrap();
    let target = Target::Private(4);
    assert!(h.run(Filters::ensure(&h, &mut s, target, 0)).is_err());
    let table = h
        .run(Filters::ensure(&h, &mut s, target, FILTER_BYTES))
        .unwrap();
    assert_eq!(
        h.run(s.get(&h, target, FILTER_TABLE)).unwrap(),
        Some(table.item())
    );
    assert_eq!(table.item().len(), 8192);
    let mut dma = s.view(table.item()).unwrap();
    dma.write_u32_le(4, 42);
    dma.sync_for_device(4, 4);
    assert!(
        h.run(Filters::ensure(&h, &mut s, target, FILTER_BYTES - 8))
            .is_err()
    );
    let table2 = h
        .run(Filters::ensure(&h, &mut s, target, FILTER_BYTES))
        .unwrap();
    assert_eq!(table, table2);
    let view = s.view(table2.item()).unwrap();
    view.sync_for_cpu(4, 4);
    assert_eq!(view.read_u32_le(4), 42);
    let d = Space::default();
    let b = bank(&d, Context::Ap);
    let entry = b.filters(0x0800_0000, table).unwrap();
    assert_eq!(entry.mapping().iova, entry.mapping().pa);
    assert_eq!(entry.mapping().len, 12288);
    assert_eq!(
        entry.segment().addr.0,
        0x0800_0000 + table.item().offset() as u64
    );
    assert_ne!(entry.segment().addr, table.item().bus_addr());
    assert!(
        entry
            .mapping()
            .prot
            .contains(Prot::CACHE | Prot::NOEXEC | Prot::RW)
    );
    assert_eq!(b.filters(u64::MAX - 64, table), Err(Invalid::Range));
    assert_eq!(
        bank(&d, Context::Uc).filters(0, table),
        Err(Invalid::Geometry)
    );
    s.stop(&h);
}
#[test]
fn ensure_is_send() {
    let mut mem = Smem::new(ZeroMmio, HostDma::new([0; 8192], BusAddr(0)), Config::APPS).unwrap();
    let f = Filters::ensure(&NopHal, &mut mem, Target::Private(4), FILTER_BYTES);
    hw::testing::assert_send(&f);
    println!("filters {}", size_of_val(&f));
}
proptest::proptest! {
 #[test]
 fn outward_pages_match_the_byte_interval(start in 0u32..0xff00_0000,bytes in 1u32..0x10000,offset in 0u32..64){
 let d=Space::default();
 let b=Bank::new(&d,Context::Ap,Width::Bits32,false,None).unwrap();
 let pa=start+offset*4096;
 let m=b.additional(start,pa,bytes).unwrap().mapping();
 proptest::prop_assert_eq!(m.iova,u64::from(start&!4095));
 proptest::prop_assert_eq!(m.pa,u64::from(pa&!4095));
 proptest::prop_assert_eq!(m.len,u64::from((start%4096+bytes).div_ceil(4096))*4096);
 }
}
