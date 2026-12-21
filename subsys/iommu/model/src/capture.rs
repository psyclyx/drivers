//! Snapshot a device's page translations from a live model or an
//! ordered sequence of model walks, including any aperture before
//! the IOMMU. No model locks are needed on the resulting DMA path.
use hw::{BusAddr, Segment};
use iommu::{Access, Prot, lease::Mapping};
use sim::{DmaAccess, DmaFault, DmaPages};

/// An endpoint, page boundary or permission check failed. No partial
/// snapshot is returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CaptureError<E> {
    /// Mapping outside the allowed RAM geometry or no corresponding
    /// device-side base address. Contains the IOMMU IOVA.
    Range(u64),
    /// A malformed or duplicate device range.
    Pages(DmaFault),
    /// The translated physical endpoint did not match the lease.
    Address {
        /// Address issued by the master.
        device: BusAddr,
        /// Physical address from the lease.
        expected: BusAddr,
        /// Physical address from the complete walk.
        observed: BusAddr,
    },
    /// Translation or permission check failed in a model.
    Walk(E),
}

/// Capture a bus route for unprivileged data accesses to 4 KiB aligned
/// RAM. Each mapping must fit a 32-bit byte count. For each allowed
/// direction check both endpoints of every page. Return each mapping's
/// device-side start address from `device_base`. For a device connected directly to the IOMMU
/// use `|m| Some(BusAddr(m.iova))`.
///
/// `walk` receives the mapping, incoming device address, expected IOVA
/// at the IOMMU input, and requested access. It must traverse the live
/// translations, check intermediate addresses as needed and return the
/// final physical address. The installed route permits only the directions
/// in `prot`. The callback can check additional hardware denials.
///
/// Pass active mappings after completing all invalidations. An empty
/// slice yields a blocking route. Quiesce device DMA and recapture
/// the route whenever a translation, grant or stream changes.
pub fn dma_pages<E>(
    mappings: &[Mapping],
    mut device_base: impl FnMut(Mapping) -> Option<BusAddr>,
    mut walk: impl FnMut(Mapping, BusAddr, u64, Access) -> Result<BusAddr, E>,
) -> Result<DmaPages, CaptureError<E>> {
    const PAGE: u32 = 4096;
    let mut pages = DmaPages::new(PAGE).expect("power of two granule");
    for &m in mappings {
        let invalid = CaptureError::Range(m.iova);
        if m.prot.contains(Prot::PRIV)
            || m.prot.contains(Prot::MMIO)
            || m.check(u64::from(PAGE), 64).is_err()
        {
            return Err(invalid);
        }
        let len = u32::try_from(m.len).map_err(|_| invalid)?;
        let base = device_base(m).ok_or(CaptureError::Range(m.iova))?;
        let range = Segment::new(base, len);
        for (bit, direction, access) in [
            (Prot::READ, DmaAccess::Read, Access::Read),
            (Prot::WRITE, DmaAccess::Write, Access::Write),
        ] {
            if !m.prot.contains(bit) {
                continue;
            }
            let mut error = None;
            let result = pages.capture(range, direction, |device| {
                let offset = device.0 - base.0;
                let expected = BusAddr(m.pa + offset);
                match walk(m, device, m.iova + offset, access) {
                    Ok(observed) if observed == expected => Some(observed),
                    Ok(observed) => {
                        error = Some(CaptureError::Address {
                            device,
                            expected,
                            observed,
                        });
                        None
                    }
                    Err(e) => {
                        error = Some(CaptureError::Walk(e));
                        None
                    }
                }
            });
            result.map_err(|fault| error.unwrap_or(CaptureError::Pages(fault)))?;
        }
    }
    Ok(pages)
}

#[cfg(test)]
mod tests {
    use super::*;
    const RANGE: Mapping = Mapping {
        iova: 0x2000,
        pa: 0x6000,
        len: 8192,
        prot: Prot::RW,
    };
    fn base(m: Mapping) -> Option<BusAddr> {
        m.iova.checked_add(0xa000).map(BusAddr)
    }

    #[test]
    fn aperture_checks_each_endpoint_in_both_directions() {
        let mut calls = 0;
        let pages = dma_pages(&[RANGE], base, |m, addr, iova, access| {
            assert_eq!(m, RANGE);
            assert_eq!(addr.0 - 0xa000, iova);
            assert!(matches!(addr.0, 0xc000 | 0xcfff | 0xd000 | 0xdfff));
            assert_eq!(
                access,
                if calls < 4 {
                    Access::Read
                } else {
                    Access::Write
                }
            );
            calls += 1;
            Ok::<_, ()>(BusAddr(iova + 0x4000))
        })
        .unwrap();
        assert_eq!(calls, 8);
        assert_eq!(
            pages.lookup(Segment::new(BusAddr(0xd321), 64), DmaAccess::Read),
            Some(Segment::new(BusAddr(0x7321), 64))
        );
        assert_eq!(
            pages.lookup(Segment::new(BusAddr(RANGE.iova), 64), DmaAccess::Read),
            None
        );
    }

    #[test]
    fn walk_errors_and_wrong_targets_abort_the_snapshot() {
        let fail = dma_pages(&[RANGE], base, |_, _, iova, _| {
            if iova == 0x3fff {
                Err("end")
            } else {
                Ok(BusAddr(iova + 0x4000))
            }
        });
        assert_eq!(fail.unwrap_err(), CaptureError::Walk("end"));
        let wrong = dma_pages(&[RANGE], base, |_, _, iova, _| Ok::<_, ()>(BusAddr(iova)));
        assert_eq!(
            wrong.unwrap_err(),
            CaptureError::Address {
                device: BusAddr(0xc000),
                expected: BusAddr(0x6000),
                observed: BusAddr(0x2000)
            }
        );
        let unmapped = dma_pages(&[RANGE], |_| None, |_, _, _, _| Err(()));
        assert_eq!(unmapped.unwrap_err(), CaptureError::Range(RANGE.iova));
    }
}
