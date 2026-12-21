//! Device-level maintenance over the existing serialized query path.
//! Control operations are explicit. The caller schedules them outside
//! interrupt context, keeps power and clocks on and coordinates other
//! hardware queues. Every read and write has the normal query bound.
//! After cancellation, inspect [`DevCmdSlot::pending`] and clean up
//! through [`Controller::clear_device_command`] or controller reset.
//!
//! Linux `drivers/ufs/core/ufshcd.c`, `ufs-hwmon.c` and
//! `include/ufs/ufs.h` supply the protocol and feature conditions.
//! No provisioning, permanent write protection or purge is performed.

use crate::{
    Controller, DevCmdSlot, DeviceInfo, Fault, Invalid, IssueError, LinkState, Queue, Result,
    State, Unsupported,
    ctrl::Idn,
    service::{Disk, ScsiQueue, Slot},
    wire::{
        desc::{self, attr_idn as attr, desc_idn, query_opcode as op},
        power::{Currents, Health, Icc, PowerDesc},
    },
};
use hw::{DmaBuffer, Hal, Mmio};

mod background;
mod booster;
mod boot;
pub use booster::{
    BoosterAction, BoosterControl, BufferMode, BufferStatus, EXHAUSTED, FLUSH_THRESHOLD, Resize,
    ResizeStatus, WriteBooster,
};
pub use boot::{BootId, BootLuns};
mod time;
pub use background::{Background, Events, Exceptions, Temperature, Urgency};
pub use time::{ABSOLUTE_BASE, Rtc};

fn depends_on_flag(unit: &desc::UnitDesc) -> Result<bool> {
    match unit.lu_write_protect {
        0 | 2 => Ok(false),
        1 => Ok(true),
        value => Err(Fault::Protection {
            lun: unit.unit_index,
            value,
        }
        .into()),
    }
}

/// An exclusive device command path, including the queue carrying
/// its reserved tag. Construct through [`Controller::maintenance`].
pub struct Maintenance<'a, M: Mmio, P, H: ?Sized, Q, D> {
    pub(crate) c: &'a Controller<M, P>,
    h: &'a H,
    dev: &'a mut DevCmdSlot<D>,
    q: &'a mut Q,
    info: &'a DeviceInfo,
}

impl<M: Mmio, P> Controller<M, P> {
    /// Borrow the live device-management path. Use device information
    /// from the same initialization cycle, with the device awake.
    pub fn maintenance<'a, H: Hal + ?Sized, Q: Queue, D: DmaBuffer>(
        &'a self,
        h: &'a H,
        dev: &'a mut DevCmdSlot<D>,
        q: &'a mut Q,
        info: &'a DeviceInfo,
    ) -> Result<Maintenance<'a, M, P, H, Q, D>> {
        if self.state() != State::Operational || self.link() != LinkState::Active {
            return Err(Invalid::LinkState.into());
        }
        if dev.pending().is_some() {
            return Err(IssueError::TagBusy.into());
        }
        Ok(Maintenance {
            c: self,
            h,
            dev,
            q,
            info,
        })
    }
}

impl<M: Mmio, P, H: Hal + ?Sized, Q: Queue, D: DmaBuffer> Maintenance<'_, M, P, H, Q, D> {
    /// The device descriptors and quirk snapshot for this session.
    #[must_use]
    pub const fn device(&self) -> &DeviceInfo {
        self.info
    }
    pub(crate) fn idle(&self) -> Result<()> {
        if self.q.outstanding().is_empty() {
            Ok(())
        } else {
            Err(Fault::Busy.into())
        }
    }
    // Some devices reject absent descriptors, others report disabled units.
    async fn enabled_unit(&mut self, lun: u8) -> Result<Option<desc::UnitDesc>> {
        match self.c.read_unit_desc(self.h, self.dev, self.q, lun).await {
            Ok(unit) if unit.lu_enable != 0 => Ok(Some(unit)),
            Ok(_)
            | Err(crate::Error::Device(Fault::Query {
                response: desc::query_result::INVALID_INDEX,
                ..
            })) => Ok(None),
            Err(e) => Err(e),
        }
    }
    fn address(idn: u8, index: u8) -> Idn {
        Idn {
            idn,
            index,
            selector: 0,
        }
    }
    pub(crate) async fn read(&mut self, idn: u8, index: u8) -> Result<u32> {
        self.c
            .query_attr_retry(
                self.h,
                self.dev,
                self.q,
                op::READ_ATTR,
                Self::address(idn, index),
                0,
            )
            .await
    }
    async fn byte(&mut self, idn: u8, index: u8) -> Result<u8> {
        let value = self.read(idn, index).await?;
        u8::try_from(value).map_err(|_| Fault::Attribute { idn, value }.into())
    }
    // Side effects such as advancing a relative clock or requesting
    // a buffer resize cannot safely be retried on timeout.
    pub(crate) async fn write_once(&mut self, idn: u8, index: u8, value: u32) -> Result<()> {
        self.c
            .query_attr(
                self.h,
                self.dev,
                self.q,
                op::WRITE_ATTR,
                Self::address(idn, index),
                value,
            )
            .await?;
        Ok(())
    }
    async fn flag(&mut self, idn: u8, index: u8) -> Result<bool> {
        self.c
            .query_flag_retry(self.h, self.dev, self.q, op::READ_FLAG, idn, index)
            .await
    }
    pub(crate) async fn update_flag(&mut self, idn: u8, index: u8, enabled: bool) -> Result<()> {
        let opcode = if enabled {
            op::SET_FLAG
        } else {
            op::CLEAR_FLAG
        };
        self.c
            .query_flag_retry(self.h, self.dev, self.q, opcode, idn, index)
            .await?;
        Ok(())
    }
    async fn descriptor(&mut self, idn: u8) -> Result<[u8; desc::QUERY_DESC_MAX_SIZE]> {
        let mut b = [0; desc::QUERY_DESC_MAX_SIZE];
        let n = self
            .c
            .read_descriptor(self.h, self.dev, self.q, idn, 0, 0, &mut b)
            .await?;
        desc::complete(&b[..n], idn)?;
        Ok(b)
    }
    /// Discover an ordinary LU, including an enabled boot LU. Check
    /// the live unit descriptor and, when required, `fPowerOnWPEn`
    /// before [Slot::probe_io] issues its first SCSI command. A failed
    /// protection query stops discovery. The caller excludes other
    /// queues and changes to the medium or its flags during the probe.
    ///
    /// After interruption check both [DevCmdSlot::pending] and
    /// [Slot::pending]. At most one of them can hold a probe command.
    /// Re-probe after reset or protection changes.
    ///
    /// linux: ufshcd_get_lu_wp, ufshcd_get_lu_power_on_wp_status in
    /// drivers/scsi/ufs/ufshcd.c and sd_revalidate_disk in sd.c.
    pub async fn probe_io<T: DmaBuffer>(&mut self, slot: &mut Slot<T>, lun: u8) -> Result<Disk>
    where
        Q: ScsiQueue,
    {
        if !self.info.normal_lun(lun) {
            return Err(Invalid::Unit(lun).into());
        }
        self.idle()?;
        slot.check_probe(self.c)?;
        let unit = self.enabled_unit(lun).await?.ok_or(Invalid::Unit(lun))?;
        let mut info = *self.info;
        if depends_on_flag(&unit)? {
            info.power_on_wp = self.flag(desc::flag_idn::PWR_ON_WPE, 0).await?;
        }
        slot.probe_io(self.c, self.h, self.q, &info, &unit).await
    }

    /// Check every enabled normal LU that can require power-on write
    /// protection, including boot LUs. Query the live flag here. Linux
    /// allows a missing flag at discovery, but that is insufficient
    /// evidence for removing the I/O rails. Keep the same medium and
    /// policy until suspend. Recheck after reinitialization or changes.
    ///
    /// linux: ufshcd_get_lu_wp, ufshcd_get_lu_power_on_wp_status,
    /// ufshcd_vreg_set_lpm in drivers/scsi/ufs/ufshcd.c.
    pub async fn supply_policy(&mut self) -> Result<crate::supplies::Policy> {
        self.idle()?;
        let mut protected = 0u32;
        if self.flag(desc::flag_idn::PWR_ON_WPE, 0).await? {
            let limit = self
                .info
                .geometry
                .max_lu_supported()
                .ok_or(Invalid::Supplies)?;
            let mut found = 0;
            for lun in 0..limit {
                if let Some(unit) = self.enabled_unit(lun).await? {
                    found += 1;
                    if depends_on_flag(&unit)? {
                        protected |= 1 << lun;
                    }
                }
            }
            // INVALID_INDEX is normal for sparse units. Require every
            // advertised LU before concluding none need retention.
            let expected = self.info.device.num_lu;
            if found != expected {
                return Err(Fault::SupplyUnits { expected, found }.into());
            }
        }
        Ok(crate::supplies::Policy::checked(self.info, protected))
    }
    /// Read the power descriptor without changing the active level.
    pub async fn power_descriptor(&mut self) -> Result<PowerDesc> {
        Ok(PowerDesc::parse(&self.descriptor(desc_idn::POWER).await?)?)
    }
    /// Select and program the highest level within the supplied
    /// microamp ceilings. Drain all hardware queues before changing
    /// power budgets. If no level fits, leave the attribute untouched.
    pub async fn set_active_icc(&mut self, limits: Currents) -> Result<Icc> {
        self.idle()?;
        let level = self
            .power_descriptor()
            .await?
            .select(limits)
            .ok_or(Unsupported::Icc)?;
        self.write_once(attr::ACTIVE_ICC_LVL, 0, u32::from(level.level))
            .await?;
        Ok(level)
    }
    /// Read `bPreEOLInfo` and lifetime estimates.
    pub async fn health(&mut self) -> Result<Health> {
        Ok(Health::parse(&self.descriptor(desc_idn::HEALTH).await?)?)
    }
}

#[cfg(kani)]
#[kani::proof]
fn protected_codes_are_fail_closed() {
    let code: u8 = kani::any();
    let flag: bool = kani::any();
    let unit = desc::UnitDesc {
        unit_index: kani::any(),
        lu_write_protect: code,
        ..desc::UnitDesc::default()
    };
    let writable = !desc::write_protected(code, flag);
    assert_eq!(writable, code == 0 || code == 1 && !flag);
    match depends_on_flag(&unit) {
        Ok(mutable) => {
            assert!(code <= 2);
            assert_eq!(mutable, code == 1);
            assert_eq!(writable, code != 2 && !(mutable && flag));
        }
        Err(_) => assert!(code > 2 && !writable),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Config, DevQuirks, TransferList,
        wire::desc::{DeviceDesc, GeometryDesc},
    };
    use hw::{
        BusAddr, NopHal,
        dma::HostDma,
        testing::{PresetMmio, assert_send},
    };
    use std::{vec, vec::Vec};

    #[test]
    fn maintenance_futures_are_send() {
        type D = HostDma<Vec<u8>>;
        fn check<F: Send>(name: &str, f: &F) {
            assert_send(f);
            std::eprintln!("maintenance {name} {} bytes", size_of_val(f));
            assert!(size_of_val(f) < 16_384);
        }
        let h = NopHal::new();
        let regs = PresetMmio(&[(0, 0x0007_001f)]);
        let buf = |n| HostDma::new(vec![0; n], BusAddr(0x10_0000));
        let c = Controller::new(regs, Config::for_board(crate::Board::GENERIC)).unwrap();
        let lc = c.list_config(8).unwrap();
        let mut q = TransferList::new(lc, regs, buf(lc.utrl_bytes()), buf(lc.ucd_bytes())).unwrap();
        let mut dev = c.dev_cmd_slot(buf(DevCmdSlot::<D>::BYTES)).unwrap();
        let info = DeviceInfo {
            device: DeviceDesc::default(),
            geometry: GeometryDesc::default(),
            model: [0; 32],
            model_len: 0,
            quirks: DevQuirks::NONE,
            power_on_wp: false,
        };
        let mut path = Maintenance {
            c: &c,
            h: &h,
            dev: &mut dev,
            q: &mut q,
            info: &info,
        };
        check("set_active_icc", &path.set_active_icc(Currents::default()));
        check("supply_policy", &path.supply_policy());
        let mut service = Slot::new(buf(4096));
        check("probe_io", &path.probe_io(&mut service, 0));
        check("write_booster", &path.write_booster());
        check("boot_luns", &path.boot_luns());
        check("select_boot", &path.select_boot(None, BootId::A));
        check(
            "service_bkops",
            &path.service_bkops(&mut Background::default(), Events::NONE),
        );
        check("update_rtc", &path.update_rtc(&mut Rtc::new(&info), 0));
        check("set_timestamp", &path.set_timestamp(0));
    }
}
