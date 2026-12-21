//! Optional Google GS command group and host-assisted collection
//! protocol. See `pixel_ufs_prepare_command`, `set_gid_store` and
//! `manual_gc_store` in `soc/gs/drivers/ufs/ufs-pixel.c`. Callers
//! select this device protocol and schedule collection explicitly.

use super::Exynos;
use crate::{
    Fault, Queue, Result, Unsupported,
    error::is_query_unsupported,
    maintenance::{Maintenance, Urgency, WriteBooster},
    wire::desc::flag_idn,
};
use hw::{DmaBuffer, Hal, Mmio};
use scsi::{Command, opcode};

/// WriteBooster group selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WriteGroup {
    /// Leave every command as the caller prepared it.
    Disabled,
    /// Apply to metadata or idle-class requests.
    Selective,
    /// Apply to all eligible writes.
    All,
}

impl WriteGroup {
    /// Apply group 0x11 to a non-zoned WRITE(10) or WRITE(16) for
    /// UFS 3.1 or later. Set `preferred` for a metadata or idle-class
    /// request. A true return means the caller must track a flush
    /// obligation if the request is submitted.
    #[inline]
    pub fn mark(self, cmd: &mut Command, version: u16, preferred: bool, zoned: bool) -> bool {
        if self == Self::Disabled
            || (self == Self::Selective && !preferred)
            || zoned
            || version < 0x310
        {
            return false;
        }
        let offset = match (cmd.cdb.opcode(), cmd.cdb.len) {
            (opcode::WRITE_10, 10) => 6,
            (opcode::WRITE_16, 16) => 14,
            _ => return false,
        };
        cmd.cdb.bytes[offset] = 0x11;
        true
    }
}

/// Select the supported collection command set. Use
/// [`Maintenance::assisted_gc`] to test for the optional attributes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Collection {
    /// Use standard BKOPS based on the current device urgency.
    Background,
    /// Use the additional control and status attributes.
    Assisted,
}

// QUERY_ATTR_IDN_MANUAL_GC_CONT and QUERY_ATTR_IDN_MANUAL_GC_STATUS
// in ufs-pixel.h. Never probe these as generic UFS attributes.
const GC_CONTROL: u8 = 0x12;
const GC_STATUS: u8 = 0x13;

impl<M: Mmio, V, R, H: Hal + ?Sized, Q: Queue, D: DmaBuffer>
    Maintenance<'_, M, Exynos<V, R>, H, Q, D>
{
    /// Read host-assisted collection state. An unimplemented attribute
    /// returns `None`. Transport errors stay visible to the caller.
    pub async fn assisted_gc(&mut self) -> Result<Option<bool>> {
        match self.read(GC_STATUS, 0).await {
            Ok(0) => Ok(Some(false)),
            Ok(1) => Ok(Some(true)),
            Ok(value) => Err(Fault::Attribute {
                idn: GC_STATUS,
                value,
            }
            .into()),
            Err(e) if is_query_unsupported(&e) => Ok(None),
            Err(e) => Err(e),
        }
    }

    /// Set the Hibern8 flush permission associated with the command
    /// group policy. Use only with a provisioned buffer.
    pub async fn group_flush(&mut self, buffer: WriteBooster, on: bool) -> Result<()> {
        if self.device().device.spec_version < 0x310 {
            return Err(Unsupported::WriteBooster.into());
        }
        self.update_flag(flag_idn::WB_BUFF_FLUSH_DURING_HIBERN8, buffer.index(), on)
            .await
    }

    /// Start or stop collection on a drained device. Supply `dirty`
    /// when grouped writes need explicit flushing. The vendor operation
    /// grants manual flush permission even though generic Exynos host
    /// management skips that flag. Keep power applied until the caller's
    /// idle policy allows a transition. Returns the effective GC state.
    pub async fn collect(
        &mut self,
        method: Collection,
        on: bool,
        dirty: Option<WriteBooster>,
    ) -> Result<bool> {
        self.idle()?;
        if dirty.is_some() && self.device().device.spec_version < 0x310 {
            return Err(Unsupported::WriteBooster.into());
        }
        if method == Collection::Assisted {
            if self.assisted_gc().await?.is_none() {
                return Err(Unsupported::ManualGc.into());
            }
            self.write_once(GC_CONTROL, 0, u32::from(on)).await?;
        }
        if let Some(buffer) = dirty {
            self.group_flush(buffer, on).await?;
            self.update_flag(flag_idn::WB_BUFF_FLUSH_EN, buffer.index(), on)
                .await?;
        }
        if method == Collection::Background {
            let status = self.urgency().await?;
            let active = if on {
                status != Urgency::Idle
            } else {
                status == Urgency::Critical
            };
            self.set_auto_bkops(active).await?;
            return Ok(active);
        }
        Ok(on)
    }
}

#[cfg(kani)]
#[kani::proof]
fn write_group_eligibility() {
    let lba: u64 = kani::any();
    let version: u16 = kani::any();
    let preferred: bool = kani::any();
    let zoned: bool = kani::any();
    let mut cmd = Command::write16(lba, 1, true, 4096);
    let before = cmd;
    let applied = WriteGroup::Selective.mark(&mut cmd, version, preferred, zoned);
    assert_eq!(applied, version >= 0x310 && preferred && !zoned);
    assert_eq!(cmd.cdb.bytes[14], if applied { 0x11 } else { 0 });
    cmd.cdb.bytes[14] = 0;
    assert_eq!(before, cmd);
}
