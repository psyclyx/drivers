//! Validate a normal LU across UFS and SCSI before ordinary I/O or UNMAP.

use super::{ScsiQueue, Slot};
use crate::{Controller, DeviceInfo, Fault, Invalid, Result, Unsupported, wire::desc::UnitDesc};
use hw::{DmaBuffer, DmaBytes, Hal, Mmio};
use scsi::{
    Capacity, Command, ReadCapacity16, transfer, unmap,
    vpd::{self, BlockLimits, Provisioning},
};

/// An enabled normal LU with agreeing UFS and SCSI capacity data.
/// Probe again after a reset, media change, write-protection change
/// or LU reconfiguration. Use with the controller that supplied it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Disk {
    unit: UnitDesc,
    capacity: ReadCapacity16,
    limits: Option<BlockLimits>,
    provisioning: Option<Provisioning>,
    protected: bool,
    limits_checked: bool,
}
impl Disk {
    /// The corresponding normal unit descriptor.
    #[must_use]
    pub const fn unit(&self) -> &UnitDesc {
        &self.unit
    }
    /// READ CAPACITY(16) response.
    #[must_use]
    pub const fn capacity(&self) -> ReadCapacity16 {
        self.capacity
    }
    /// Block Limits VPD page if queried.
    #[must_use]
    pub const fn limits(&self) -> Option<BlockLimits> {
        self.limits
    }
    /// Logical Block Provisioning VPD page if queried.
    #[must_use]
    pub const fn provisioning(&self) -> Option<Provisioning> {
        self.provisioning
    }
    /// UFS permanent or enabled power-on write protection.
    #[must_use]
    pub const fn protected(&self) -> bool {
        self.protected
    }
    /// Block Limits discovery completed, even if the target lacks that page.
    #[must_use]
    pub const fn limits_checked(&self) -> bool {
        self.limits_checked
    }

    /// Preflight ordinary block I/O and yield a contiguous sequence
    /// of CDBs for the synchronous queue. Specify the per-command
    /// transport ceiling in bytes. Select FUA only where supported.
    /// A host using inline encryption should also split at its
    /// data-unit and key boundaries.
    #[inline]
    pub fn plan(
        &self,
        op: transfer::Operation,
        lba: u64,
        bytes: u64,
        transport: u32,
        fua: bool,
    ) -> Result<transfer::Plan> {
        let lun = self.unit.unit_index;
        if !self.limits_checked {
            return Err(Invalid::TransferLimits(lun).into());
        }
        if self.protected && op == transfer::Operation::Write {
            return Err(Unsupported::WriteProtected(lun).into());
        }
        if self.capacity.protection.is_some() {
            return Err(Unsupported::Protection(lun).into());
        }
        let limits = transfer::Limits {
            capacity: Capacity {
                blocks: self.unit.logical_block_count,
                block_len: self.capacity.block_len,
            },
            maximum: self.limits.map_or(0, |v| v.maximum),
        };
        Ok(limits
            .plan(op, lba, bytes, transport, fua)
            .map_err(Invalid::Transfer)?)
    }

    /// Writable UNMAP support, including command limits. The device
    /// may apply additional write-protection or allocation policy.
    #[must_use]
    pub fn discard(&self) -> Option<unmap::Limits> {
        if self.protected {
            return None;
        }
        vpd::discard(self.capacity, self.limits?, self.provisioning)
    }
}

impl<D: DmaBuffer> Slot<D> {
    // The largest probe response is a 260-byte VPD page.
    pub(crate) fn check_probe(&self, c: &Controller<impl Mmio, impl Sized>) -> Result<()> {
        self.check(c, 260)
    }

    /// Check capacity and discover discard support. The VPD
    /// directory is consulted only on provisioned LUs with LBPME.
    /// Use [`probe_io`](Self::probe_io) for ordinary block I/O.
    pub async fn probe_disk<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        info: &DeviceInfo,
        unit: &UnitDesc,
    ) -> Result<Disk> {
        self.probe(c, h, q, info, unit, false).await
    }

    /// Check capacity, discover discard support and read the advertised
    /// Block Limits page even on a thick-provisioned LU. This prepares
    /// the disk for [`Disk::plan`] and [`Slot::transfer`]. Needs 260
    /// bytes of staging. Only reset UNIT ATTENTION is retried on READ
    /// CAPACITY. This uses the supplied write-protection snapshot.
    /// Use [crate::maintenance::Maintenance::probe_io] to refresh the
    /// unit and any required flag before probing.
    pub async fn probe_io<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        info: &DeviceInfo,
        unit: &UnitDesc,
    ) -> Result<Disk> {
        self.probe(c, h, q, info, unit, true).await
    }

    async fn probe<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        info: &DeviceInfo,
        unit: &UnitDesc,
        ordinary: bool,
    ) -> Result<Disk> {
        let lun = unit.unit_index;
        if !info.normal_lun(lun) || unit.lu_enable == 0 || unit.logical_block_count == 0 {
            return Err(Invalid::Unit(lun).into());
        }
        self.check_probe(c)?;
        let n = self
            .run(c, h, q, lun, Command::read_capacity16(32), 2)
            .await?;
        if n < 16 {
            return Err(Fault::Capacity(lun).into());
        }
        let cap = ReadCapacity16::parse(&DmaBytes(&self.buffer)).ok_or(Fault::Capacity(lun))?;
        if cap.last_lba != unit.logical_block_count - 1 || unit.block_bytes() != Some(cap.block_len)
        {
            return Err(Fault::Capacity(lun).into());
        }
        let mut disk = Disk {
            unit: *unit,
            capacity: cap,
            limits_checked: ordinary || cap.lbpme,
            limits: None,
            provisioning: None,
            protected: crate::wire::desc::write_protected(unit.lu_write_protect, info.power_on_wp),
        };
        if !disk.limits_checked {
            return Ok(disk);
        }
        // linux: sd_revalidate_disk reads Block Limits independently
        // of provisioning to enforce Maximum Transfer Length.
        let n = self
            .run(c, h, q, lun, Command::inquiry_page(vpd::SUPPORTED, 260), 0)
            .await? as usize;
        let supported = |page| {
            vpd::supported(&DmaBytes(&self.buffer), n, page).ok_or(Fault::Vpd(vpd::SUPPORTED))
        };
        let limits = supported(vpd::BLOCK_LIMITS)?;
        let provisioning = supported(vpd::PROVISIONING)?;
        if limits {
            let n = self
                .run(
                    c,
                    h,
                    q,
                    lun,
                    Command::inquiry_page(vpd::BLOCK_LIMITS, 64),
                    0,
                )
                .await? as usize;
            disk.limits = Some(
                BlockLimits::parse(&DmaBytes(&self.buffer), n)
                    .ok_or(Fault::Vpd(vpd::BLOCK_LIMITS))?,
            );
        }
        if cap.lbpme && provisioning {
            let n = self
                .run(c, h, q, lun, Command::inquiry_page(vpd::PROVISIONING, 8), 0)
                .await? as usize;
            disk.provisioning = Some(
                Provisioning::parse(&DmaBytes(&self.buffer), n)
                    .ok_or(Fault::Vpd(vpd::PROVISIONING))?,
            );
        }
        Ok(disk)
    }

    /// UNMAP one exact parameter list on the probed LU. Enforce
    /// supported command, write protection, capacity and both device
    /// limits before touching DMA. A failed command may have partially
    /// completed. No replay is attempted.
    pub async fn unmap<M: Mmio, P, Q: ScsiQueue, H: Hal + ?Sized>(
        &mut self,
        c: &Controller<M, P>,
        h: &H,
        q: &mut Q,
        disk: &Disk,
        extents: &[unmap::Extent],
    ) -> Result<()> {
        let unit = disk.unit();
        let limits = disk
            .discard()
            .ok_or(Unsupported::Discard(unit.unit_index))?;
        let plan = limits
            .plan(extents, unit.logical_block_count)
            .map_err(Invalid::Unmap)?;
        let cmd = plan.command();
        self.check(c, cmd.data_len as usize)?;
        self.buffer.write_bytes(0, &plan.header());
        for (i, extent) in plan.ranges().iter().enumerate() {
            self.buffer
                .write_bytes(unmap::HEADER + i * unmap::DESCRIPTOR, &extent.bytes());
        }
        let bytes = self.run(c, h, q, unit.unit_index, cmd, 0).await?;
        if bytes != cmd.data_len {
            return Err(Fault::ServiceResponse.into());
        }
        Ok(())
    }
}

#[cfg(any(test, kani))]
mod checks {
    use super::*;
    use transfer::Operation;

    fn sample(protected: bool, protection: Option<u8>, maximum: u32) -> Disk {
        let unit = UnitDesc {
            unit_index: 3,
            lu_enable: 1,
            logical_block_count: 128,
            logical_block_size: 12,
            ..UnitDesc::default()
        };
        let capacity = ReadCapacity16 {
            last_lba: 127,
            block_len: 4096,
            protection,
            lbs_per_pbs_exp: 0,
            lowest_aligned: 0,
            lbpme: false,
            lbprz: false,
        };
        let limits = Some(BlockLimits {
            maximum,
            granularity: 0,
            optimal: 0,
            unmap: None,
        });
        Disk {
            unit,
            capacity,
            limits,
            protected,
            limits_checked: true,
            provisioning: None,
        }
    }

    #[cfg(test)]
    use proptest::prelude::*;

    #[cfg(test)]
    proptest! {
        #![proptest_config(ProptestConfig{failure_persistence:None,..ProptestConfig::default()})]
        #[test]
        fn write_protection_does_not_mask_a_discard_independent_ceiling(
            locked in any::<bool>(), field in proptest::option::of(0u8..8), write in any::<bool>(),
            maximum in 0u32..33, start in 0u64..128, n in 1u32..33
        ){
            let disk=sample(locked,field,maximum);
            let op=if write{Operation::Write}else{Operation::Read};
            let plan=disk.plan(op,start,u64::from(n)*4096,65_536,false);
            prop_assert_eq!(plan.is_ok(),!(write&&locked)&&field.is_none()&&start+u64::from(n)<=128);
            if let Ok(mut p)=plan {
                let limit=if maximum==0{16}else{maximum.min(16)};
                prop_assert_eq!(p.next().unwrap().cdb.blocks(),Some(limit.min(n)));
            }
        }
    }

    #[cfg(kani)]
    #[kani::proof]
    fn ordinary_io_respects_target_protection_and_transfer_ceiling() {
        let locked: bool = kani::any();
        let protected = if kani::any() { Some(kani::any()) } else { None };
        let maximum: u32 = kani::any();
        let op = if kani::any() {
            Operation::Write
        } else {
            Operation::Read
        };
        let disk = sample(locked, protected, maximum);
        let plan = disk.plan(op, 32, 65_536, 65_536, true);
        assert_eq!(
            plan.is_ok(),
            protected.is_none() && (!locked || op == Operation::Read)
        );
        if let Ok(mut p) = plan {
            let cmd = p.next().unwrap();
            let limit = if maximum == 0 { 16 } else { maximum.min(16) };
            assert_eq!(cmd.data_len, 4096 * limit);
            assert_eq!(cmd.cdb.blocks(), Some(limit));
            assert!(cmd.cdb.fua());
        }
    }
}
