//! WriteBooster provisioning discovery, flag ordering, wear checks
//! and resize requests. Linux `ufshcd_wb_probe`, `ufshcd_wb_need_flush`,
//! `ufshcd_wb_force_disable` and `ufshcd_wb_set_resize_en`.

use super::{Maintenance, attr};
use crate::{
    DevQuirks, DeviceInfo, Fault, Invalid, Queue, Quirks, Result, Unsupported,
    wire::desc::flag_idn as flag,
};
use hw::{DmaBuffer, Hal, Mmio};

/// The selected buffer and the corresponding query index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufferMode {
    /// One buffer shared by the LUs.
    Shared,
    /// A dedicated buffer on the specified LU.
    Dedicated(u8),
}

/// A provisioned buffer. Discover again after a device or LU change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WriteBooster {
    mode: BufferMode,
    units: u32,
    preserve: bool,
    resize: bool,
}

impl WriteBooster {
    fn supported(info: &DeviceInfo) -> bool {
        let d = info.device;
        (d.spec_version == 0x220
            || d.spec_version >= 0x310
            || info.quirks.contains(DevQuirks::SUPPORT_EXTENDED_FEATURES))
            && d.length >= 0x55
            && d.ext_ufs_features & (1 << 8) != 0
    }

    /// Shared or dedicated buffer.
    #[must_use]
    pub const fn mode(self) -> BufferMode {
        self.mode
    }
    /// Allocated units when provisioned.
    #[must_use]
    pub const fn units(self) -> u32 {
        self.units
    }
    /// `bWriteBoosterBufferPreserveUserSpaceEn`.
    #[must_use]
    pub const fn preserve(self) -> bool {
        self.preserve
    }
    /// Extended WriteBooster support advertises resizing.
    #[must_use]
    pub const fn resizable(self) -> bool {
        self.resize
    }
    /// Index to use for every flag and attribute of this buffer.
    #[must_use]
    pub const fn index(self) -> u8 {
        match self.mode {
            BufferMode::Shared => 0,
            BufferMode::Dedicated(lu) => lu,
        }
    }
}

/// Desired flag state. Dedicated manual-flush control is skipped on
/// controllers setting `SKIP_MANUAL_WB_FLUSH_CTRL`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoosterControl {
    /// Clear flush permissions and turn the buffer off.
    Disabled,
    /// Enable WriteBooster and set the requested flush permissions.
    Enabled {
        /// Permit manual flushing if supported by the host.
        manual: bool,
        /// Permit flushing in Hibern8.
        hibern8: bool,
    },
}

/// Observed device state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BufferStatus {
    /// `fWriteBoosterEn`.
    pub enabled: bool,
    /// Manual flush flag, when supported by the host.
    pub manual: Option<bool>,
    /// Allow flushing while in Hibern8.
    pub hibern8: bool,
    /// Current flush status attribute.
    pub flush_status: u8,
    /// Available capacity, in tenths.
    pub available: u8,
    /// Current buffer size, in allocation units.
    pub current_units: u32,
    /// `bWriteBoosterBufferLifeTimeEst`.
    pub lifetime: u8,
}

/// A device-idle decision. The caller schedules work and retains power
/// when a flush is needed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoosterAction {
    /// Buffer is disabled, or no flush is needed.
    Idle,
    /// Preserve power to allow a flush and recheck later.
    Flush,
    /// Lifetime reached its limit. The driver cleared the enable flags.
    Worn,
}

/// Linux default for preserve-user-space mode, in tenths.
pub const FLUSH_THRESHOLD: u8 = 4;
/// UFS life estimate `UFS_WB_EXCEED_LIFETIME`.
pub const EXHAUSTED: u8 = 0x0b;

fn need_flush(preserve: bool, available: u8, current: u32, threshold: u8) -> bool {
    if preserve {
        current != 0 && available < threshold
    } else {
        available <= 1
    }
}

/// WriteBooster resize request or device hint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Resize {
    /// No size change.
    Idle = 0,
    /// Decrease the buffer allocation.
    Decrease = 1,
    /// Increase the buffer allocation.
    Increase = 2,
}
impl Resize {
    /// Decode a hardware field.
    #[inline]
    #[must_use]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Idle,
            1 => Self::Decrease,
            2 => Self::Increase,
            _ => return None,
        })
    }
}

/// WriteBooster resize status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum ResizeStatus {
    /// No operation.
    Idle = 0,
    /// The operation is ongoing.
    InProgress = 1,
    /// The resize completed.
    Success = 2,
    /// The device rejected or failed the resize.
    Failure = 3,
}
impl ResizeStatus {
    /// Decode a hardware field.
    #[inline]
    #[must_use]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Idle,
            1 => Self::InProgress,
            2 => Self::Success,
            3 => Self::Failure,
            _ => return None,
        })
    }
}

impl<M: Mmio, P, H: Hal + ?Sized, Q: Queue, D: DmaBuffer> Maintenance<'_, M, P, H, Q, D> {
    /// Discover a device-provisioned buffer, checking UFS 2.2, 3.1+
    /// and the extended-features quirk. A dedicated allocation can be
    /// on any of LUs 0..7. No flags or provisioning are modified.
    pub async fn write_booster(&mut self) -> Result<Option<WriteBooster>> {
        let d = self.info.device;
        if !WriteBooster::supported(self.info) || d.wb_preserve_user_space > 1 {
            return Ok(None);
        }
        let (mode, units) = match d.wb_type {
            1 if d.length >= 0x59 && d.wb_shared_units != 0 => {
                (BufferMode::Shared, d.wb_shared_units)
            }
            0 => {
                let mut allocation = None;
                for lu in 0..8 {
                    if let Some(unit) = self.enabled_unit(lu).await?
                        && unit.wb_alloc_units != 0
                    {
                        allocation = Some((BufferMode::Dedicated(lu), unit.wb_alloc_units));
                        break;
                    }
                }
                let Some(value) = allocation else {
                    return Ok(None);
                };
                value
            }
            _ => return Ok(None),
        };
        Ok(Some(WriteBooster {
            mode,
            units,
            preserve: d.wb_preserve_user_space != 0,
            resize: d.ext_wb_support & 1 != 0,
        }))
    }

    fn manual_flush(&self) -> bool {
        !self.c.quirks().contains(Quirks::SKIP_MANUAL_WB_FLUSH_CTRL)
    }

    fn managed(&self, buffer: WriteBooster) -> Result<u8> {
        if !self.c.config().board.write_booster
            || !WriteBooster::supported(self.info)
            || (self.info.device.wb_type == 1) != matches!(buffer.mode, BufferMode::Shared)
        {
            return Err(Unsupported::WriteBooster.into());
        }
        Ok(buffer.index())
    }

    async fn available(&mut self, index: u8) -> Result<u8> {
        let idn = attr::AVAIL_WB_BUFF_SIZE;
        let n = self.byte(idn, index).await?;
        if n > 10 {
            return Err(Fault::Attribute {
                idn,
                value: u32::from(n),
            }
            .into());
        }
        Ok(n)
    }

    /// Read buffer flags, availability, current allocation and wear.
    pub async fn booster_status(&mut self, buffer: WriteBooster) -> Result<BufferStatus> {
        let i = buffer.index();
        Ok(BufferStatus {
            enabled: self.flag(flag::WB_EN, i).await?,
            manual: if self.manual_flush() {
                Some(self.flag(flag::WB_BUFF_FLUSH_EN, i).await?)
            } else {
                None
            },
            hibern8: self.flag(flag::WB_BUFF_FLUSH_DURING_HIBERN8, i).await?,
            flush_status: self.byte(attr::WB_FLUSH_STATUS, i).await?,
            available: self.available(i).await?,
            current_units: self.read(attr::CURR_WB_BUFF_SIZE, i).await?,
            lifetime: self.byte(attr::WB_BUFF_LIFE_TIME_EST, i).await?,
        })
    }

    async fn disable_booster(&mut self, i: u8) -> Result<()> {
        if self.manual_flush() {
            self.update_flag(flag::WB_BUFF_FLUSH_EN, i, false).await?;
        }
        self.update_flag(flag::WB_BUFF_FLUSH_DURING_HIBERN8, i, false)
            .await?;
        self.update_flag(flag::WB_EN, i, false).await
    }

    /// Configure a buffer on a host allowing WriteBooster. An installed
    /// buffer whose lifetime is exhausted is disabled before returning
    /// [`Fault::BoosterWorn`]. After any other failure, read back flags
    /// and retry the desired state when the query path is usable again.
    pub async fn set_booster(
        &mut self,
        buffer: WriteBooster,
        control: BoosterControl,
    ) -> Result<()> {
        let i = self.managed(buffer)?;
        let BoosterControl::Enabled { manual, hibern8 } = control else {
            return self.disable_booster(i).await;
        };
        if self.byte(attr::WB_BUFF_LIFE_TIME_EST, i).await? >= EXHAUSTED {
            self.disable_booster(i).await?;
            return Err(Fault::BoosterWorn.into());
        }
        self.update_flag(flag::WB_EN, i, true).await?;
        self.update_flag(flag::WB_BUFF_FLUSH_DURING_HIBERN8, i, hibern8)
            .await?;
        if self.manual_flush() {
            self.update_flag(flag::WB_BUFF_FLUSH_EN, i, manual).await?;
        }
        Ok(())
    }

    /// Check the buffer before idle. For preserve-user-space mode use
    /// `threshold` tenths of a nonzero current allocation. Otherwise
    /// flush at or below one tenth remaining. Disable on wear exhaustion.
    pub async fn service_booster(
        &mut self,
        buffer: WriteBooster,
        threshold: u8,
    ) -> Result<BoosterAction> {
        if threshold > 10 {
            return Err(Invalid::FlushThreshold(threshold).into());
        }
        let i = self.managed(buffer)?;
        if self.byte(attr::WB_BUFF_LIFE_TIME_EST, i).await? >= EXHAUSTED {
            self.disable_booster(i).await?;
            return Ok(BoosterAction::Worn);
        }
        if !self.flag(flag::WB_EN, i).await? {
            return Ok(BoosterAction::Idle);
        }
        let available = self.available(i).await?;
        let current = if buffer.preserve {
            self.read(attr::CURR_WB_BUFF_SIZE, i).await?
        } else {
            0
        };
        Ok(
            if need_flush(buffer.preserve, available, current, threshold) {
                BoosterAction::Flush
            } else {
                BoosterAction::Idle
            },
        )
    }

    fn resize_index(&self, buffer: WriteBooster) -> Result<u8> {
        if !buffer.resize || self.info.device.ext_wb_support & 1 == 0 {
            return Err(Unsupported::Resize.into());
        }
        self.managed(buffer)
    }

    /// Read the suggested resize direction and completion state.
    pub async fn resize_status(&mut self, buffer: WriteBooster) -> Result<(Resize, ResizeStatus)> {
        let i = self.resize_index(buffer)?;
        let idn = attr::WB_BUF_RESIZE_HINT;
        let value = self.read(idn, i).await?;
        let hint = Resize::from_raw(value).ok_or(Fault::Attribute { idn, value })?;
        let idn = attr::WB_BUF_RESIZE_STATUS;
        let value = self.read(idn, i).await?;
        let state = ResizeStatus::from_raw(value).ok_or(Fault::Attribute { idn, value })?;
        Ok((hint, state))
    }
    /// Submit one resize request to an idle buffer. Poll
    /// [`Self::resize_status`] later, including after uncertain delivery.
    pub async fn request_resize(&mut self, buffer: WriteBooster, request: Resize) -> Result<()> {
        self.idle()?;
        let i = self.resize_index(buffer)?;
        if self.resize_status(buffer).await?.1 == ResizeStatus::InProgress {
            return Err(Fault::Busy.into());
        }
        if self.byte(attr::WB_BUFF_LIFE_TIME_EST, i).await? >= EXHAUSTED {
            return Err(Fault::BoosterWorn.into());
        }
        self.write_once(attr::WB_BUF_RESIZE_EN, i, request as u32)
            .await
    }
}

#[cfg(kani)]
#[kani::proof]
fn booster_idle_threshold() {
    let preserve: bool = kani::any();
    let available: u8 = kani::any();
    let current: u32 = kani::any();
    let threshold: u8 = kani::any();
    let flush = need_flush(preserve, available, current, threshold);
    if preserve {
        assert_eq!(
            flush,
            current > 0 && u32::from(available) * 10 < u32::from(threshold) * 10
        );
    } else {
        assert_eq!(flush, available == 0 || available == 1);
    }
}
