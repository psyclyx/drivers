//! I3C in-band interrupt fan-in and read-to-clear PMIC groups.
use crate::error::bus;
use crate::{
    Chip, Controller, Error, Result, Unsupported,
    bank::{METER, PM},
};
use hw::Mmio;
use hw::{Diag, Sleep};
use i2c::I2c;
hw::regs! {
    /// VGPIO2AP pending latch.
    pub map SYSREG {
        /// Owned parent interrupt bits, write one to clear.
        PENDING: u32 = 0x290, unordered;
    }
}
hw::regs! {
    /// VGPIO I3C receiver.
    pub map VGPIO {
        /// Received IBI bytes.
        MONITOR: u32 = 0x1704, unordered;
    }
}
/// Hard IRQ snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Summary {
    /// Acknowledged parent bits.
    pub pending: u32,
    /// Raw VGPIO monitor before decoding.
    pub ibi: u32,
}

impl Summary {
    /// Identify workers to wake. The main meter has its own IBI bit.
    pub const fn asserted(self, chip: Chip) -> bool {
        match chip {
            Chip::S2mpg14 => self.ibi & 0x101 != 0,
            Chip::S2mpg15 => self.ibi & 2 != 0,
        }
    }
}
/// Acknowledge only owned pending bits, then collect the latched IBI.
/// Leave slow PMIC transactions to a worker.
pub fn take(sys: &impl Mmio, rx: &impl Mmio, owned: u32) -> Result<Option<Summary>> {
    let raw = sys.read(PENDING);
    if raw == u32::MAX {
        return Err(Error::Gone);
    }
    let pending = raw & owned;
    if pending == 0 {
        return Ok(None);
    }
    sys.write(PENDING, pending);
    let ibi = rx.read(MONITOR);
    if ibi == u32::MAX {
        return Err(Error::Gone);
    }
    Ok(Some(Summary { pending, ibi }))
}
/// Delivered interrupt sources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Events {
    /// Originating PMIC.
    pub chip: Chip,
    /// Enabled causes as in [`Chip::sources`].
    pub bits: u64,
    /// Ordered power key transitions with true for press.
    pub key: [Option<bool>; 2],
}

impl Events {
    /// One bit per buck. The secondary maps bits 12 to 15 to D, A, C, boost.
    pub const fn overcurrent(self) -> u16 {
        if self.chip.main() {
            ((self.bits >> 24) & 0x1ff) as u16
        } else {
            (self.bits >> 16) as u16
        }
    }
    /// Warning bitmap in meter channel order.
    pub const fn power_warnings(self) -> u16 {
        ((self.bits >> if self.chip.main() { 42 } else { 34 }) & 0xfff) as u16
    }
    /// Secondary overtemperature then undertemperature channel bitmaps.
    pub const fn ntc(self) -> (u8, u8) {
        if self.chip.main() {
            (0, 0)
        } else {
            ((self.bits >> 48) as u8, (self.bits >> 56) as u8)
        }
    }
}
impl Controller {
    /// Current level of PWRON independent of latched edges.
    pub async fn pressed<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        self.running()?;
        if !self.chip().main() {
            return Err(Error::Unsupported(Unsupported::Bank));
        }
        Ok(PM.read_reg8(b, h, 0x0a).await.map_err(bus)? & 1 != 0)
    }
    /// Save completed groups across transport faults. Order two latched
    /// key edges using the final PWRON level without losing other sources.
    pub async fn events<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        self.running()?;
        let chip = self.chip();
        let (pm, meter) = chip.groups();
        let mut bytes = [0; 8];
        PM.write_read(b, h, &[0], &mut bytes[..pm])
            .await
            .map_err(bus)?;
        self.pending |= u64::from_le_bytes(bytes) & self.enabled();
        bytes.fill(0);
        METER
            .write_read(b, h, &[0], &mut bytes[pm..pm + meter])
            .await
            .map_err(bus)?;
        self.pending |= u64::from_le_bytes(bytes) & self.enabled();
        let bits = self.pending;
        let key = match bits & 3 {
            _ if !chip.main() => [None; 2],
            1 => [Some(false), None],
            2 => [Some(true), None],
            3 => {
                let current = self.pressed(b, h).await?;
                [Some(!current), Some(current)]
            }
            _ => [None; 2],
        };
        self.pending = 0;
        Ok(Events { chip, bits, key })
    }
}
/// S2MPG14 interrupt causes in wire order.
pub mod main {
    /// PWRONF.
    pub const PWRONF: u64 = 1 << 0;
    /// PWRONR.
    pub const PWRONR: u64 = 1 << 1;
    /// JIGONBF.
    pub const JIGONBF: u64 = 1 << 2;
    /// JIGONBR.
    pub const JIGONBR: u64 = 1 << 3;
    /// ACOKBF.
    pub const ACOKBF: u64 = 1 << 4;
    /// ACOKBR.
    pub const ACOKBR: u64 = 1 << 5;
    /// PWRON1S.
    pub const PWRON1S: u64 = 1 << 6;
    /// MRB.
    pub const MRB: u64 = 1 << 7;
    /// RTC60S.
    pub const RTC60S: u64 = 1 << 8;
    /// RTCA1.
    pub const RTCA1: u64 = 1 << 9;
    /// RTCA0.
    pub const RTCA0: u64 = 1 << 10;
    /// RTC1S.
    pub const RTC1S: u64 = 1 << 11;
    /// WTSR COLDRST.
    pub const WTSR_COLDRST: u64 = 1 << 12;
    /// WTSR.
    pub const WTSR: u64 = 1 << 13;
    /// WRST.
    pub const WRST: u64 = 1 << 14;
    /// SMPL.
    pub const SMPL: u64 = 1 << 15;
    /// 120C.
    pub const TEMP_120C: u64 = 1 << 16;
    /// 140C.
    pub const TEMP_140C: u64 = 1 << 17;
    /// TSD.
    pub const TSD: u64 = 1 << 18;
    /// SCL SOFTRST.
    pub const SCL_SOFTRST: u64 = 1 << 19;
    /// WLWP ACC.
    pub const WLWP_ACC: u64 = 1 << 23;
    /// SMPL TIMEOUT.
    pub const SMPL_TIMEOUT: u64 = 1 << 37;
    /// WTSR TIMEOUT.
    pub const WTSR_TIMEOUT: u64 = 1 << 38;
    /// PMETER OVERF.
    pub const PMETER_OVERF: u64 = 1 << 40;
    /// All regulator overcurrent interrupts.
    pub const OVERCURRENT: u64 = 0x01ff << 24;
    /// All meter power warnings.
    pub const POWER: u64 = 0xfff << 42;
}
/// S2MPG15 interrupt causes in wire order.
pub mod secondary {
    /// PWR OFF.
    pub const PWR_OFF: u64 = 1 << 0;
    /// PWR ON.
    pub const PWR_ON: u64 = 1 << 1;
    /// INT120C.
    pub const INT120C: u64 = 1 << 3;
    /// INT140C.
    pub const INT140C: u64 = 1 << 4;
    /// TSD.
    pub const TSD: u64 = 1 << 5;
    /// WRST.
    pub const WRST: u64 = 1 << 6;
    /// WTSR.
    pub const WTSR: u64 = 1 << 7;
    /// SCL SOFTRST.
    pub const SCL_SOFTRST: u64 = 1 << 11;
    /// UV BB.
    pub const UV_BB: u64 = 1 << 13;
    /// BB NTR DET.
    pub const BB_NTR_DET: u64 = 1 << 14;
    /// WLWP ACC.
    pub const WLWP_ACC: u64 = 1 << 15;
    /// PMETER OVERF.
    pub const PMETER_OVERF: u64 = 1 << 32;
    /// NTC CYCLE DONE.
    pub const NTC_CYCLE_DONE: u64 = 1 << 33;
    /// All regulator overcurrent interrupts.
    pub const OVERCURRENT: u64 = 0xffff << 16;
    /// All meter power warnings.
    pub const POWER: u64 = 0xfff << 34;
    /// All NTC overtemperature warnings.
    pub const HOT: u64 = 0xff << 48;
    /// All NTC undertemperature warnings.
    pub const COLD: u64 = 0xff << 56;
}
