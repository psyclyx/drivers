//! Nested interrupt delivery. Use these helpers on the bus worker with
//! parent delivery masked. Acknowledge only the latches serviced by the
//! matching handler. Check again for new events after all acknowledgments.
//!
//! linux: max77779_pmic_irq_handler, max77779_chg_irq_handler,
//! max77779_chgr_irq and max77779_chg_bus_sync_unlock.
use crate::{Charger, Invalid, Result, Source, charger::MASK, error::bus};
use hw::{Diag, Sleep};
use i2c::I2c;

impl Source {
    /// Decode a PMIC interrupt-controller line.
    #[must_use]
    pub const fn from_index(index: u32) -> Option<Self> {
        Some(match index {
            0 => Self::Tcpc,
            1 => Self::Gauge,
            2 => Self::Charger,
            3 => Self::Master,
            4 => Self::Monitor,
            5 => Self::Gpio,
            6 => Self::Droop,
            7 => Self::Top,
            _ => return None,
        })
    }

    /// Walk a pending snapshot in increasing line order.
    pub fn pending(bits: u8) -> impl Iterator<Item = Self> {
        (0..8)
            .filter(move |&i| bits & (1 << i) != 0)
            .filter_map(Self::from_index)
    }
}

hw::flags! {
    /// Interrupt causes across CHG_INT and CHG_INT2 in register order.
    pub struct Causes(u16) {
        /// Bypass path.
        BYP=0,"BYP_I";
        /// Secondary thermistor.
        THM2=1,"THM2_I";
        /// Input current limit.
        INLIM=2,"INLIM_I";
        /// Battery condition change.
        BAT=3,"BAT_I";
        /// Charger condition change.
        CHG=4,"CHG_I";
        /// Wireless input.
        WCIN=5,"WCIN_I";
        /// Wired input.
        CHGIN=6,"CHGIN_I";
        /// Adaptive input current limit.
        AICL=7,"AICL_I";
        /// End of charge.
        DONE=8,"CHG_STA_DONE_I";
        /// Top-off.
        TOP_OFF=9,"CHG_STA_TO_I";
        /// Constant voltage.
        CV=10,"CHG_STA_CV_I";
        /// Constant current.
        CC=11,"CHG_STA_CC_I";
        /// Overcurrent warning.
        COP_WARN=12,"COP_WARN_I";
        /// Overcurrent alert.
        COP_ALERT=13,"COP_ALERT_I";
        /// Protection watchdog.
        COP_LIMIT_WD=14,"COP_LIMIT_WD_I";
        /// Input selection changed.
        INSEL=15,"INSEL_I";
    }
}
impl Causes {
    /// Initially serviced by the Linux charger driver. INLIM is added
    /// dynamically by its wireless current limit owner.
    pub const INTERNAL: Self = Self::CHGIN
        .with(Self::WCIN)
        .with(Self::BAT)
        .with(Self::THM2)
        .with(Self::INSEL)
        .with(Self::TOP_OFF)
        .with(Self::DONE);
    /// Translate a child IRQ specifier.
    #[must_use]
    pub const fn line(bit: u32) -> Option<Self> {
        if bit < 16 { Some(Self(1 << bit)) } else { None }
    }
    /// Individual latched causes in nested handler order.
    pub fn lines(self) -> impl Iterator<Item = Self> {
        (0..16)
            .filter_map(Self::line)
            .filter(move |one| self.intersects(*one))
    }
    pub(crate) const fn replace(self, owned: Self, enabled: Self) -> Self {
        self.without(owned).with(Self(enabled.0 & owned.0))
    }
}
/// Four disjoint sets from the same pair of status bytes. No read
/// acknowledges an interrupt. Keep masked latches for their next owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "dispatch nested handlers before the charger"]
pub struct Pending {
    /// Routes registered by other clients, such as a COP warning handler.
    pub nested: Causes,
    /// Remaining events for the primary charger.
    pub internal: Causes,
    /// Enabled events with no owner. Service or mask before rearming.
    pub unclaimed: Causes,
    /// Latched events disabled at the hardware gate.
    pub masked: Causes,
}
impl Pending {
    /// Select external handlers first so that a line never has two owners.
    pub const fn decode(status: Causes, enabled: Causes, nested: Causes, internal: Causes) -> Self {
        let active = Causes(status.0 & enabled.0);
        let nested = Causes(active.0 & nested.0);
        let remaining = active.without(nested);
        Self {
            nested,
            internal: Causes(remaining.0 & internal.0),
            unclaimed: remaining.without(internal),
            masked: status.without(enabled),
        }
    }
}
impl Charger {
    /// Read the enabled lines, inverting the hardware mask.
    pub async fn enabled_interrupts<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Causes> {
        Ok(Causes(
            !self.c.read_reg16_le(b, h, MASK).await.map_err(bus)?,
        ))
    }

    /// Replace only `owned` enables, preserving every other client's mask.
    /// Retry the same request after cancellation or a failed transfer. The
    /// readback covers both registers before the request returns success.
    pub async fn set_interrupts<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        owned: Causes,
        enabled: Causes,
    ) -> Result<()> {
        if !owned.contains(enabled) {
            return Err(Invalid::Mask.into());
        }
        if owned.is_empty() {
            return Ok(());
        }
        let old = self.enabled_interrupts(b, h).await?;
        let new = old.replace(owned, enabled);
        if old != new {
            self.mask(b, h, !new.0).await?;
        }
        Ok(())
    }

    /// Snapshot mask and status while the caller serializes all clients.
    /// Clear only the serviced bits via [`Self::ack`].
    pub async fn interrupts<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        nested: Causes,
        internal: Causes,
    ) -> Result<Pending> {
        let enabled = self.enabled_interrupts(b, h).await?;
        let status = Causes(self.pending(b, h).await?);
        Ok(Pending::decode(status, enabled, nested, internal))
    }
}
