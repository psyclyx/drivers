//! Serialized IRQ worker. Linux `slg51002_work_func` reads the latched
//! event, current status and mask in one burst for each channel.
use crate::{
    Controller, Events, IrqMask, Patch, Rail, Result,
    regs::{
        HIGH_TEMP, ILIM, MATRIX_EVENT, OTP_CRC, OTP_EVENT, OTP_IRQ_MASK, SYSCTL_EVENT,
        SYSCTL_IRQ_MASK,
    },
};
use hw::{Diag, Sleep};
use i2c::I2c;

impl Controller {
    /// Program interrupt mask bits, preserving unrelated fields.
    pub async fn set_irq_mask<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: IrqMask,
    ) -> Result<()> {
        let mut fields = [Patch::new(SYSCTL_IRQ_MASK, HIGH_TEMP | MATRIX_EVENT, mask.system); 10];
        fields[1] = Patch::new(OTP_IRQ_MASK, OTP_CRC, u8::from(mask.otp));
        for rail in Rail::ALL {
            fields[2 + rail as usize] = Patch::new(
                rail.regs().mask,
                ILIM,
                u8::from(mask.current & rail.bit() != 0),
            );
        }
        self.update(b, h, &fields, false).await
    }

    /// Snapshot accumulated before an interrupted read. Successful
    /// [`Self::take_irq`] includes the pending events and clears them.
    #[must_use]
    pub const fn pending(&self) -> Events {
        self.pending
    }

    /// Drain read-to-clear events in a serialized worker. A fully
    /// transferred triple remains pending if a later transfer fails.
    /// A failed burst may already have consumed its own event byte.
    pub async fn take_irq<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        self.ready()?;
        // Keep all eight LDO banks separate from the system triple.
        for rail in Rail::ALL {
            let triple = self.read(b, h, rail.regs().event).await?;
            self.pending.rail(rail, triple);
        }
        let [events, live, mask] = self.read(b, h, SYSCTL_EVENT).await?;
        self.pending.system |= events & !mask & (HIGH_TEMP | MATRIX_EVENT);
        self.pending.live = live;
        let mask = self.byte(b, h, OTP_IRQ_MASK).await?;
        let otp = self.byte(b, h, OTP_EVENT).await?;
        self.pending.otp_crc |= otp & !mask & OTP_CRC != 0;
        Ok(core::mem::take(&mut self.pending))
    }
}
