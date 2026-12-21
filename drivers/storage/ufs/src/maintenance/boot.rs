//! UFS boot LU selection in normal operating mode.
//!
//! linux: ufs-sysfs.c exposes the device and unit fields. The supported
//! WRITE_ATTR path uses index zero, matching ufs-qcom.c
//! `ufs_qcom_query_ioctl` and ufs-pixel.c `PIXEL_ATTRIBUTE_RW`.
//! These are UFS boot IDs. Mapping them to operating-system images,
//! firmware versions or rollback state belongs to caller policy.

use super::{Maintenance, attr};
use crate::{Fault, Invalid, Queue, Result, Unsupported, wire::desc::UnitDesc};
use hw::{DmaBuffer, Hal, Mmio};

/// One of the two possible nonzero `bBootLunID` values.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootId {
    /// Boot logical unit A.
    A = 1,
    /// Boot logical unit B.
    B = 2,
}

impl BootId {
    const fn parse(value: u32) -> Option<Self> {
        match value {
            1 => Some(Self::A),
            2 => Some(Self::B),
            _ => None,
        }
    }
}

/// An instantaneous mapping of boot IDs to enabled ordinary LUs.
/// Re-read after selection changes, device reset or reconfiguration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BootLuns {
    selected: Option<BootId>,
    units: [Option<UnitDesc>; 2],
}

impl BootLuns {
    /// Which boot ID `bBootLunEn` selects, or `None` when disabled.
    #[must_use]
    pub const fn selected(&self) -> Option<BootId> {
        self.selected
    }

    /// The ordinary LU serving `id`, if it has been provisioned.
    #[must_use]
    pub const fn unit(&self, id: BootId) -> Option<&UnitDesc> {
        self.units[id as usize - 1].as_ref()
    }

    /// The active boot LU for normal I/O through
    /// [`Slot::probe_io`](crate::service::Slot::probe_io).
    #[must_use]
    pub fn active(&self) -> Option<&UnitDesc> {
        self.selected.and_then(|id| self.unit(id))
    }

    fn insert(&mut self, unit: UnitDesc) -> Result<()> {
        if unit.boot_lun_id == 0 {
            return Ok(());
        }
        let id = BootId::parse(unit.boot_lun_id.into()).ok_or(Fault::BootConfiguration)?;
        if unit.logical_block_count == 0
            || !matches!(unit.logical_block_size, 9..=12)
            || self.unit(id).is_some()
        {
            return Err(Fault::BootConfiguration.into());
        }
        self.units[id as usize - 1] = Some(unit);
        Ok(())
    }

    fn resolve(mut self, selected: Option<BootId>) -> Result<Self> {
        self.selected = selected;
        if selected.is_some() && self.active().is_none() {
            return Err(Fault::BootConfiguration.into());
        }
        Ok(self)
    }
}

impl<M: Mmio, P, H: Hal + ?Sized, Q: Queue, D: DmaBuffer> Maintenance<'_, M, P, H, Q, D> {
    async fn selection(&mut self) -> Result<Option<BootId>> {
        let idn = attr::BOOT_LU_EN;
        let value = self.read(idn, 0).await?;
        if value == 0 {
            return Ok(None);
        }
        BootId::parse(value)
            .map(Some)
            .ok_or_else(|| Fault::Attribute { idn, value }.into())
    }

    /// Enumerate up to 8 or 32 normal LUs, allowing holes in their
    /// numbering. Return `None` when the device boot feature is off.
    /// A disabled selector on a boot-capable device produces a mapping
    /// with no active LU. Duplicate or missing active IDs are errors.
    pub async fn boot_luns(&mut self) -> Result<Option<BootLuns>> {
        match self.info.device.boot_enable {
            0 => return Ok(None),
            1 => (),
            _ => return Err(Fault::BootConfiguration.into()),
        }
        let limit = self
            .info
            .geometry
            .max_lu_supported()
            .ok_or(Fault::BootConfiguration)?;
        let mut map = BootLuns::default();
        for lun in 0..limit {
            if let Some(unit) = self.enabled_unit(lun).await? {
                map.insert(unit)?;
            }
        }
        map.resolve(self.selection().await?).map(Some)
    }

    /// Persist a selection of an already provisioned boot LU. The
    /// caller serializes all configuration changes, drains all queues,
    /// and verifies and flushes the image before calling this method.
    /// `expected` is the previous selector, including `None` for zero.
    /// Read back the selector after a single write. If acknowledgement
    /// or readback fails, recover the queue and rediscover the selection
    /// before making another change. Cancellation can leave the new
    /// selection active. The driver never disables boot or rewrites LU
    /// descriptors here.
    pub async fn select_boot(
        &mut self,
        expected: Option<BootId>,
        target: BootId,
    ) -> Result<UnitDesc> {
        self.idle()?;
        let map = self.boot_luns().await?.ok_or(Unsupported::Boot)?;
        if map.selected() != expected {
            return Err(Invalid::BootSelection.into());
        }
        let unit = *map.unit(target).ok_or(Unsupported::Boot)?;
        if expected != Some(target) {
            self.write_once(attr::BOOT_LU_EN, 0, target as u32).await?;
            let observed = self.selection().await?;
            if observed != Some(target) {
                return Err(Fault::BootReadback {
                    requested: target as u8,
                    observed: observed.map_or(0, |id| id as u8),
                }
                .into());
            }
        }
        Ok(unit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #![proptest_config(ProptestConfig{failure_persistence: None,..ProptestConfig::default()})]
        #[test]
        fn boot_map_uses_unique_provisioned_ids(
            ids in proptest::collection::vec(prop_oneof![5=>Just(0u8),3=>1u8..=2,1=>any::<u8>()],0..33),
            selector in prop_oneof![0u32..4,any::<u32>()],
        ){
            let mut map=BootLuns::default();
            let mut seen=[None;2];
            for (index,&id) in ids.iter().enumerate(){
                let result=map.insert(UnitDesc{unit_index:index as u8,lu_enable:1,boot_lun_id:id,
                    logical_block_size:12,logical_block_count:8,..UnitDesc::default()});
                match id {
                    0=>prop_assert!(result.is_ok()),
                    1|2 if seen[usize::from(id-1)].is_none()=>{
                        prop_assert!(result.is_ok());
                        seen[usize::from(id-1)]=Some(index as u8);
                    }
                    _=>prop_assert!(result.is_err()),
                }
            }
            let slots=[BootId::A,BootId::B].map(|id|map.unit(id).map(|x|x.unit_index));
            prop_assert_eq!(slots,seen);
            let sel=BootId::parse(selector);
            prop_assert_eq!(sel.is_some(),matches!(selector,1|2));
            if let Some(id)=sel{
                let lu=seen[selector as usize -1];
                prop_assert_eq!(map.resolve(Some(id)).is_ok(),lu.is_some());
                if let Some(active)=lu {
                    prop_assert_eq!(map.resolve(Some(id)).unwrap().active().unwrap().unit_index,active);
                }
            }else{
                prop_assert!(map.resolve(None).unwrap().active().is_none());
            }
        }
    }
}

/// A descriptor may add one unique boot ID. No malformed insertion
/// changes the mapping, and full-width selectors never truncate.
#[cfg(kani)]
#[kani::proof]
fn provisioned_boot_id_is_unique() {
    let selected: u32 = kani::any();
    let id = BootId::parse(selected);
    assert_eq!(id.is_some(), matches!(selected, 1 | 2));
    let mut map = BootLuns::default();
    let value: u8 = kani::any();
    let count: u64 = kani::any();
    let shift: u8 = kani::any();
    let unit = UnitDesc {
        lu_enable: 1,
        boot_lun_id: value,
        unit_index: kani::any(),
        logical_block_size: shift,
        logical_block_count: count,
        ..UnitDesc::default()
    };
    let valid = matches!(value, 1 | 2) && count != 0 && (9..=12).contains(&shift);
    assert_eq!(map.insert(unit).is_ok(), valid || value == 0);
    if valid {
        assert!(map.insert(unit).is_err());
    }
    let resolved = map.resolve(id);
    let matches = valid && u32::from(value) == selected;
    assert_eq!(resolved.is_ok(), matches || id.is_none());
    if matches {
        assert_eq!(
            resolved.unwrap().active().unwrap().unit_index,
            unit.unit_index
        );
    }
}
