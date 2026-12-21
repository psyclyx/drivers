//! Exception event handling and background operation control. Linux
//! `ufshcd_enable_auto_bkops`, `ufshcd_disable_auto_bkops`,
//! `ufshcd_bkops_exception_event_handler` and `ufs_get_temp`.

use super::{Maintenance, attr};
use crate::{DeviceInfo, Fault, Invalid, Queue, Result, wire::desc::flag_idn};
use hw::{DmaBuffer, Hal, Mmio};
hw::flags! {
    /// Exception-event bits in EE_CONTROL and EE_STATUS.
    pub struct Events(u16) {
        /// Dynamic-capacity event.
        DYNAMIC_CAPACITY=0,"MASK_EE_DYNCAP_EVENT";
        /// System pool event.
        SYSTEM_POOL=1,"MASK_EE_SYSPOOL_EVENT";
        /// Urgent background operations.
        URGENT_BKOPS=2,"MASK_EE_URGENT_BKOPS";
        /// Above the high temperature limit.
        HIGH_TEMP=3,"MASK_EE_TOO_HIGH_TEMP";
        /// Below the low temperature limit.
        LOW_TEMP=4,"MASK_EE_TOO_LOW_TEMP";
        /// WriteBooster event.
        WRITE_BOOSTER=5,"MASK_EE_WRITEBOOSTER_EVENT";
        /// Performance throttling.
        THROTTLING=6,"MASK_EE_PERFORMANCE_THROTTLING";
        /// Device-level exception.
        DEVICE=7,"MASK_EE_DEV_LVL_EXCEPTION";
        /// Critical health.
        HEALTH_CRITICAL=9,"MASK_EE_HEALTH_CRITICAL";
    }
}

impl Events {
    /// Temperature notifications advertised by the device.
    #[must_use]
    pub fn temperatures(info: &DeviceInfo) -> Self {
        if info.device.spec_version < 0x300 {
            return Self::NONE;
        }
        let mut events = Self::NONE;
        let bits = info.device.ext_ufs_features;
        if bits & (1 << 4) != 0 {
            events = events.with(Self::HIGH_TEMP);
        }
        if bits & (1 << 5) != 0 {
            events = events.with(Self::LOW_TEMP);
        }
        events
    }
    /// UFS 4.1 device-level exception capability.
    #[must_use]
    pub const fn device_level(info: &DeviceInfo) -> Self {
        if info.device.spec_version >= 0x410 && info.device.ext_ufs_features & (1 << 12) != 0 {
            Self::DEVICE
        } else {
            Self::NONE
        }
    }
}

/// Events observed in response to the exception bit on a completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Exceptions {
    /// Enabled event mask.
    pub enabled: Events,
    /// Status before masking. The caller owns any follow-up action.
    pub status: Events,
}
impl Exceptions {
    /// Enabled pending events.
    #[must_use]
    pub const fn active(self) -> Events {
        Events(self.enabled.0 & self.status.0)
    }
}

/// Background-operations status, from the BKOPS_STATUS attribute.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Urgency {
    /// No work requested.
    Idle = 0,
    /// Noncritical maintenance.
    NonCritical = 1,
    /// Operations affecting performance.
    Performance = 2,
    /// Critical maintenance.
    Critical = 3,
}
impl Urgency {
    /// Decode a hardware field.
    #[inline]
    #[must_use]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Idle,
            1 => Self::NonCritical,
            2 => Self::Performance,
            3 => Self::Critical,
            _ => return None,
        })
    }
}

/// Adaptive BKOPS threshold. Reset this value on each device reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Background {
    threshold: Urgency,
}
impl Default for Background {
    fn default() -> Self {
        Self {
            threshold: Urgency::Performance,
        }
    }
}
impl Background {
    /// First urgency level at which automatic work is requested.
    #[must_use]
    pub const fn threshold(self) -> Urgency {
        self.threshold
    }
    fn decide(&mut self, level: Urgency, events: Events) -> bool {
        let urgent = events.contains(Events::URGENT_BKOPS);
        if urgent && level == Urgency::NonCritical {
            self.threshold = level;
        }
        urgent || level as u32 >= self.threshold as u32
    }
}

/// Case temperature or a hardware notification threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Temperature {
    /// Current case temperature.
    Case = attr::CASE_ROUGH_TEMP,
    /// Upper threshold.
    High = attr::HIGH_TEMP_BOUND,
    /// Lower threshold.
    Low = attr::LOW_TEMP_BOUND,
}

impl<M: Mmio, P, H: Hal + ?Sized, Q: Queue, D: DmaBuffer> Maintenance<'_, M, P, H, Q, D> {
    /// Read EE_CONTROL followed by EE_STATUS. Preserve unknown bits.
    pub async fn exceptions(&mut self) -> Result<Exceptions> {
        let enabled = Events(self.read(attr::EE_CONTROL, 0).await? as u16);
        let status = Events(self.read(attr::EE_STATUS, 0).await? as u16);
        Ok(Exceptions { enabled, status })
    }

    /// Read-modify-write the exception mask without changing other
    /// users' events. Select events supported by this UFS revision.
    pub async fn set_events(&mut self, enable: Events, disable: Events) -> Result<Events> {
        if enable.intersects(disable) {
            return Err(Invalid::EventMask.into());
        }
        let old = self.read(attr::EE_CONTROL, 0).await?;
        let next = (old | u32::from(enable.0)) & !u32::from(disable.0);
        if old != next {
            self.write_once(attr::EE_CONTROL, 0, next).await?;
        }
        Ok(Events(next as u16))
    }

    /// Read the optional UFS 4.1 device-level exception ID.
    pub async fn exception_id(&mut self) -> Result<Option<u32>> {
        if Events::device_level(self.info) == Events::NONE {
            return Ok(None);
        }
        self.read(attr::DEV_LVL_EXCEPTION_ID, 0).await.map(Some)
    }

    /// Temperature in millidegrees Celsius. Zero on the wire means
    /// the device has no sample for this attribute.
    pub async fn temperature(&mut self, which: Temperature) -> Result<Option<i32>> {
        let n = self.byte(which as u8, 0).await?;
        Ok((n != 0).then_some((i32::from(n) - 80) * 1000))
    }

    /// Read and validate the background operations urgency.
    pub async fn urgency(&mut self) -> Result<Urgency> {
        let value = self.read(attr::BKOPS_STATUS, 0).await?;
        Urgency::from_raw(value).ok_or_else(|| {
            Fault::Attribute {
                idn: attr::BKOPS_STATUS,
                value,
            }
            .into()
        })
    }

    /// Whether automatic background operations are enabled.
    pub async fn auto_bkops(&mut self) -> Result<bool> {
        self.flag(flag_idn::BKOPS_EN, 0).await
    }

    /// Enable the background worker before masking urgent events.
    /// When disabling, unmask first so that a failed or ambiguous clear
    /// cannot leave both the worker and its notification disabled.
    pub async fn set_auto_bkops(&mut self, on: bool) -> Result<()> {
        let current = self.auto_bkops().await?;
        if on {
            if !current {
                self.update_flag(flag_idn::BKOPS_EN, 0, true).await?;
            }
            self.set_events(Events::NONE, Events::URGENT_BKOPS).await?;
        } else {
            self.set_events(Events::URGENT_BKOPS, Events::NONE).await?;
            if current {
                self.update_flag(flag_idn::BKOPS_EN, 0, false).await?;
            }
        }
        Ok(())
    }

    /// React to active exceptions or poll with [`Events::NONE`].
    /// Devices signaling urgency at level one lower the threshold until
    /// the next disable. Returns whether to keep device power available.
    pub async fn service_bkops(&mut self, state: &mut Background, active: Events) -> Result<bool> {
        let desired = state.decide(self.urgency().await?, active);
        self.set_auto_bkops(desired).await?;
        if !desired {
            *state = Background::default();
        }
        Ok(desired)
    }
}
