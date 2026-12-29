//! Voltage adjustment record of PMK8850: one SDAM byte with an index for
//! the CPU rails and one for the other rails, for the next boot.
//! linux: drivers/soc/qcom/qcom_voltage_adj.c.
use crate::{Fault, Invalid, Result, error::bus};
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};

/// Largest index. linux: MAX_IDX.
pub const MAX_INDEX: u8 = 7;
const GLOBAL_VALID: u8 = 0x08;
const CPU_VALID: u8 = 0x80;
const CPU_SHIFT: u32 = 4;

/// Row of `qvadj_table`, which decides where the record is. The caller names
/// it: a device tree node that only says `qcom,vadj` has no register, and
/// Linux refuses it with `-ENODEV`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Row {
    /// `qcom,vadj-chora`.
    Chora,
    /// `qcom,vadj-canoe`, SM8850.
    Canoe,
    /// `qcom,vadj-malabar`.
    Malabar,
}
impl Row {
    /// Page and offset of the record. linux: SDAM2_MEM17, SDAM2_MEM54.
    #[must_use]
    pub const fn register(self) -> (u8, u8) {
        match self {
            Self::Chora | Self::Canoe => (0x71, 0x51),
            Self::Malabar => (0x71, 0x76),
        }
    }
}
/// The indices in the record. `None` is an index without its valid bit,
/// which Linux reports as zero with an error message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Overrides {
    /// All rails but those of the CPUs.
    pub global: Option<u8>,
    /// CPU rails.
    pub cpu: Option<u8>,
}
impl Overrides {
    /// linux: qvadj_get_cur_voltage_overrides.
    #[must_use]
    pub const fn decode(raw: u8) -> Self {
        let global = raw & MAX_INDEX;
        let cpu = (raw >> CPU_SHIFT) & MAX_INDEX;
        Self {
            global: if raw & GLOBAL_VALID != 0 {
                Some(global)
            } else {
                None
            },
            cpu: if raw & CPU_VALID != 0 {
                Some(cpu)
            } else {
                None
            },
        }
    }
}
/// The byte for two indices, both marked valid. `None` above [`MAX_INDEX`].
/// linux: qvadj_set_next_voltage_overrides.
#[must_use]
pub const fn encode(global: u8, cpu: u8) -> Option<u8> {
    if global > MAX_INDEX || cpu > MAX_INDEX {
        return None;
    }
    Some(global | cpu << CPU_SHIFT | GLOBAL_VALID | CPU_VALID)
}
/// The record of one PMIC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoltageAdjust {
    page: Peripheral,
    offset: u8,
}
impl VoltageAdjust {
    /// Use the record of the PMIC with this slave ID, 0 for PMK8850. No
    /// transfer. `None` for an invalid slave ID.
    #[must_use]
    pub const fn new(sid: u8, row: Row) -> Option<Self> {
        let (page, offset) = row.register();
        match Peripheral::new(sid, page) {
            Some(page) => Some(Self { page, offset }),
            None => None,
        }
    }
    /// Read the record. After [`Self::set_next_boot`] this is the request
    /// for the next boot, not what the rails have now.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Overrides> {
        let raw = self.page.byte(b, h, self.offset).await.map_err(bus)?;
        Ok(Overrides::decode(raw))
    }
    /// Request other rail voltages from the next boot on. **This can keep
    /// the phone from booting**: no source says which voltage an index
    /// means. Both indices are written, as in Linux, so pass the current
    /// one of [`Self::read`] to keep it.
    ///
    /// An index above [`MAX_INDEX`] is refused without a transfer. The byte
    /// is read back, which Linux does not do. After an error or a dropped
    /// call the record has either the old or the new value: read it.
    pub async fn set_next_boot<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        global: u8,
        cpu: u8,
    ) -> Result<()> {
        let raw = encode(global, cpu).ok_or(Invalid::Index(global, cpu))?;
        let page = self.page;
        page.write(b, h, self.offset, &[raw]).await.map_err(bus)?;
        if page.byte(b, h, self.offset).await.map_err(bus)? != raw {
            return Err(Fault::Voltage(self.offset).into());
        }
        Ok(())
    }
}
