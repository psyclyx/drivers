//! Optional device maintenance behavior, independent query addressing
//! and state controls for tests.

use super::{
    DeviceDesc, Query, UfsModel, attr_idn as attr, desc_idn, query_opcode as op,
    query_result as code,
};

/// Synthetic WriteBooster provisioning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Booster {
    /// `None` for a shared buffer or the index of its dedicated LU.
    pub lun: Option<u8>,
    /// Provisioned allocation units.
    pub units: u32,
    /// Preserve user space.
    pub preserve: bool,
    /// Advertise the optional resizing feature.
    pub resize: bool,
}

/// Per-LU boot fields. The raw IDs also allow malformed images.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Boot {
    /// Initial boot LU selector.
    pub selected: u8,
    /// Boot assignment indexed by normal logical unit number.
    pub ids: [u8; 32],
}

/// Optional capabilities and read-only descriptor data.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Features {
    /// Boot feature and unit assignments.
    pub boot: Option<Boot>,
    /// Raw bLUWriteProtect per normal unit. One depends on
    /// fPowerOnWPEn, two always rejects writes.
    pub write_protect: [u8; 32],
    /// Extended feature bitmap. The WriteBooster bit is added when a
    /// buffer is configured.
    pub extended: u32,
    /// Raw wPeriodicRTCUpdate value.
    pub rtc: u16,
    /// Active current values encoded in UFS units for VCC, VCCQ and VCCQ2.
    /// Omission reports a zero-filled table.
    pub power: Option<Box<[[u16; 16]; 3]>>,
    /// Pre-EOL, lifetime A, lifetime B and optional extension at byte 36.
    pub health: [u8; 4],
    /// Advertise a WriteBooster allocation.
    pub booster: Option<Booster>,
    /// Respond to the optional host-assisted garbage collection attributes.
    pub manual_gc: bool,
}
impl Default for Features {
    fn default() -> Self {
        Self {
            boot: None,
            write_protect: [0; 32],
            extended: 0,
            rtc: 0,
            power: None,
            health: [1, 1, 1, 0],
            booster: None,
            manual_gc: false,
        }
    }
}
impl Features {
    pub(super) fn describe(&self) -> DeviceDesc {
        let mut d = DeviceDesc {
            boot_enable: u8::from(self.boot.is_some()),
            periodic_rtc_update: self.rtc,
            ext_ufs_features: self.extended,
            ..DeviceDesc::default()
        };
        if let Some(b) = self.booster {
            d.ext_ufs_features |= 1 << 8;
            d.ext_wb_support = u16::from(b.resize);
            d.wb_preserve_user_space = u8::from(b.preserve);
            if b.lun.is_none() {
                d.wb_type = 1;
                d.wb_shared_units = b.units;
            }
        }
        d
    }

    pub(super) fn device_power(&self) -> Vec<u8> {
        let mut d = vec![0; 98];
        d[0] = 98;
        d[1] = desc_idn::POWER;
        if let Some(raw) = &self.power {
            for (entry, current) in d[2..]
                .as_chunks_mut::<2>()
                .0
                .iter_mut()
                .zip(raw.iter().flatten())
            {
                entry.copy_from_slice(&current.to_be_bytes());
            }
        }
        d
    }
    pub(super) fn device_health(&self) -> Vec<u8> {
        let mut d = vec![0; 37];
        d[0] = 37;
        d[1] = desc_idn::HEALTH;
        d[2..5].copy_from_slice(&self.health[..3]);
        d[36] = self.health[3];
        d
    }
}

impl UfsModel {
    /// Set a device attribute, e.g. temperature, available capacity or
    /// progress of an asynchronous resize. Returns false for unknown IDs.
    pub fn set_attribute(&mut self, idn: u8, value: u32) -> bool {
        let Some(entry) = self.attrs.get_mut(usize::from(idn)) else {
            return false;
        };
        *entry = value;
        true
    }
    /// Change one hardware flag, e.g. `fBusyRTC`.
    pub fn set_device_flag(&mut self, idn: u8, enabled: bool) -> bool {
        let Some(entry) = self.flags.get_mut(usize::from(idn)) else {
            return false;
        };
        *entry = enabled;
        if idn == super::flag_idn::PWR_ON_WPE {
            self.sync_protection();
        }
        true
    }

    pub(super) fn sync_protection(&mut self) {
        let power_on = self.flag(super::flag_idn::PWR_ON_WPE);
        for lun in 0..self.cfg.lus.min(32) {
            let code = self.cfg.features.write_protect[usize::from(lun)];
            let on = super::desc::write_protected(code, power_on);
            self.lu.inject(scsi_model::Fault::WriteProtect {
                lun: lun.into(),
                on,
            });
        }
    }
    /// Most recent UFS 4.0 quad-word timestamp.
    #[must_use]
    pub const fn timestamp(&self) -> u64 {
        self.timestamp
    }

    /// Accumulated relative seconds or the last absolute RTC value.
    #[must_use]
    pub const fn rtc_seconds(&self) -> u64 {
        self.rtc_seconds
    }

    pub(super) fn query_check(&self, q: &Query) -> Option<u8> {
        let flags = matches!(
            q.opcode,
            op::READ_FLAG | op::SET_FLAG | op::CLEAR_FLAG | op::TOGGLE_FLAG
        );
        let attrs = matches!(q.opcode, op::READ_ATTR | op::WRITE_ATTR);
        if !flags && !attrs {
            return None;
        }
        if attrs && q.idn == attr::BOOT_LU_EN {
            if q.index != 0 {
                return Some(code::INVALID_INDEX);
            }
            if q.selector != 0 {
                return Some(code::INVALID_SELECTOR);
            }
            if q.opcode == op::WRITE_ATTR {
                let Some(boot) = self.cfg.features.boot else {
                    return Some(code::NOT_WRITEABLE);
                };
                if q.value > 2
                    || (q.value != 0
                        && !boot
                            .ids
                            .iter()
                            .take(usize::from(self.cfg.lus))
                            .any(|&id| u32::from(id) == q.value))
                {
                    return Some(code::INVALID_VALUE);
                }
            }
        }
        if attrs && q.idn == 0x30 && self.cfg.spec_version < 0x400 {
            return Some(code::INVALID_IDN);
        }
        if attrs && matches!(q.idn, 0x12 | 0x13) && !self.cfg.features.manual_gc {
            return Some(code::INVALID_IDN);
        }
        if (flags && (0xe..=0x10).contains(&q.idn))
            || (attrs && matches!(q.idn,0x1c..=0x1f|0x3c..=0x3e))
        {
            let Some(buffer) = self.cfg.features.booster else {
                return Some(code::INVALID_IDN);
            };
            if q.index != buffer.lun.unwrap_or(0) {
                return Some(code::INVALID_INDEX);
            }
            if q.idn >= 0x3c && !buffer.resize {
                return Some(code::INVALID_IDN);
            }
            if q.opcode == op::SET_FLAG && q.idn == 0xe && self.attrs[0x1e] >= 11 {
                return Some(code::NOT_WRITEABLE);
            }
        }
        None
    }

    pub(super) fn apply_attribute(&mut self, q: &Query, osf3: u64) {
        let value = q.value;
        self.attrs[usize::from(q.idn)] = value;
        match q.idn {
            attr::SECONDS_PASSED => {
                if self.cfg.features.rtc & 512 == 0 {
                    self.rtc_seconds = self.rtc_seconds.saturating_add(u64::from(value));
                } else {
                    self.rtc_seconds = u64::from(value);
                }
            }
            0x12 => self.attrs[0x13] = value,
            attr::TIMESTAMP => self.timestamp = osf3,
            attr::WB_BUF_RESIZE_EN => self.attrs[0x3e] = u32::from(value != 0),
            _ => {}
        }
    }
}
