//! Flush retention and page-table visibility for DMA clients.
use hw::{Kind, error::BusError, time::ms};
use iommu::{Access, Domain, PageSizes, Prot, arm::Invalid, inv::complete};
use iommu_model::{Channel, Space};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn arm_invalid_is_a_rejected_edit() {
    for err in [
        Invalid::Mapped { iova: 4096 },
        Invalid::NoTablePages { need: 1 },
        Invalid::NoAccess,
    ] {
        assert_eq!(err.bus_kind(), Kind::Invalid);
    }
}
#[test]
fn cancelled_map_and_unmap_resume_on_the_same_token() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut c = Channel {
        delay: ms(5),
        ..Channel::default()
    };
    let mut token = d.map(&h, 4096, 8192, 4096, Prot::READ).unwrap();
    for release in [false, true] {
        if release {
            token = Some(d.unmap(4096, 4096).unwrap());
        }
        let initial = token.unwrap();
        assert_eq!(initial.release, release);
        assert_eq!(d.iova_to_phys(4103), (!release).then_some(8199));
        assert_eq!(d.translate(4103, Access::Read), release.then_some(8199));
        assert!(
            h.run_within(ms(1), complete(&h, &mut d, &mut c, &mut token))
                .is_none()
        );
        assert_eq!(token, Some(initial));
        assert_eq!(token, d.pending());
        c.fail = true;
        assert_eq!(
            h.run(complete(&h, &mut d, &mut c, &mut token)),
            Err(Kind::Device)
        );
        assert_eq!(token, Some(initial));
        assert_eq!(d.translate(4103, Access::Read), release.then_some(8199));
        h.run(complete(&h, &mut d, &mut c, &mut token)).unwrap();
        assert_eq!(token, None);
        assert_eq!(d.pending(), None);
        assert_eq!(d.translate(4103, Access::Read), (!release).then_some(8199));
        assert_eq!(d.translate(4103, Access::Write), None);
        h.run(complete(&h, &mut d, &mut c, &mut token)).unwrap();
        assert_eq!(d.done, c.log);
        assert_eq!(d.done.len(), usize::from(release) + 1);
    }
}
#[test]
fn noncaching_domain_and_extent_validation() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::new(PageSizes::SZ_4K, 16, false);
    let mut c = Channel::default();
    for (iova, pa, len, p) in [
        (0, 0, 4096, Prot::CACHE),
        (0, 0, 0, Prot::READ),
        (0, 2, 4096, Prot::RW),
        (0, 0, 1, Prot::READ),
        (61440, 0, 8192, Prot::READ),
        (0, u64::MAX - 4095, 4096, Prot::RW),
    ] {
        assert_eq!(d.map(&h, iova, pa, len, p), Err(Kind::Invalid));
    }
    let mut token = d.map(&h, 61440, 0, 4096, Prot::RW).unwrap();
    assert_eq!(token, None);
    assert_eq!(d.map(&h, 57344, 0, 8192, Prot::READ), Err(Kind::Invalid));
    assert_eq!(d.translate(65535, Access::Write), Some(4095));
    assert_eq!(d.translate(65536, Access::Read), None);
    h.run(complete(&h, &mut d, &mut c, &mut token)).unwrap();
    assert_eq!(c.log.len(), 0);
    assert_eq!(d.unmap(61440, 8192), Err(Kind::Invalid));
    token = Some(d.unmap(61440, 4096).unwrap());
    h.run(complete(&h, &mut d, &mut c, &mut token)).unwrap();
    assert_eq!(d.translate(65535, Access::Write), None);
    assert_eq!(c.log.len(), 1);
}
