//! Type-C port control. linux: smb5_configure_typec and smb5-lib.c.
use crate::{
    Controller, Error, Fault, Invalid, Orientation, Result, Rp, Unsupported,
    error::bus,
    io::checked,
    regs::{
        CCOUT, CHG_ENABLE, CMD_IL, CURRSRC, DEBOUNCE, DEBUG_SNK, DEBUG_SRC, EXIT_STATE,
        LEGACY_CABLE, OTG, RT_STS, TYPE_C_CFG, TYPE_C_INT1, TYPE_C_INT2, TYPE_C_MISC, TYPE_C_MODE,
        TYPE_C_SNK, TYPE_C_SRC, U_USB_CFG, USB_LOAD, VCONN,
    },
};
use hw::{Diag, Sleep};
use spmi::Spmi;

/// CC role and DRP preference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Disabled.
    Disabled,
    /// Present Rd.
    Sink,
    /// Present Rp.
    Source,
    /// Dual role.
    Dual,
    /// Prefer source.
    TrySource,
    /// Prefer sink.
    TrySink,
}

impl Role {
    /// EN_TRY_SRC, EN_TRY_SNK and power role command fields.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Disabled => 1,
            Self::Sink => 2,
            Self::Source => 4,
            Self::Dual => 0,
            Self::TrySource => 8,
            Self::TrySink => 16,
        }
    }
}
/// Remote termination after debouncing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Partner {
    /// No CC attached.
    Detached,
    /// Attachment still settling.
    Debouncing,
    /// Source with current advertisement.
    Source(Rp),
    /// Rd and open.
    Sink,
    /// Rd and Ra.
    PoweredCable,
    /// Ra and open.
    Cable,
    /// Analog audio accessory.
    Audio,
    /// Debug accessory.
    Debug,
    /// Noncompliant Rp.
    Short,
    /// Unrecognized combination.
    Unknown,
}

/// Type-C status snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port {
    /// Debounced connection.
    pub partner: Partner,
    /// Active CC pin.
    pub orientation: Option<Orientation>,
    /// Local source mode.
    pub source: bool,
    /// Water protection flag.
    pub water: bool,
    /// VBUS error.
    pub vbus_error: bool,
    /// Legacy cable.
    pub legacy: bool,
    /// Noncompliant legacy cable.
    pub noncompliant: bool,
}

impl Port {
    /// Current advertised by the sink accessory comparator. Linux
    /// smblib_get_prop_ufp_mode, Oplus branch. Require one result bit.
    pub const fn accessory_rp(sink: u8) -> Option<Rp> {
        match sink & 0x7f {
            0x40 => Some(Rp::Default),
            0x20 => Some(Rp::A1_5),
            0x10 => Some(Rp::A3),
            _ => None,
        }
    }
    /// linux: smblib_get_prop_typec_mode and the UFP/DFP status readers.
    pub const fn decode(misc: u8, sink: u8, source: u8, legacy: u8) -> Self {
        let src = misc & 0x40 != 0;
        let orientation = match misc & 3 {
            1 => Some(Orientation::Cc1),
            3 => Some(Orientation::Cc2),
            _ => None,
        };
        let partner = if orientation.is_none() {
            Partner::Detached
        } else if misc & 8 == 0 {
            Partner::Debouncing
        } else if src {
            match source & 0x1f {
                1 => Partner::Audio,
                2 => Partner::Cable,
                4 => Partner::PoweredCable,
                8 => Partner::Sink,
                16 => Partner::Debug,
                _ => Partner::Unknown,
            }
        } else {
            match sink & 0x7f {
                1 => Partner::Short,
                2 => Partner::Source(Rp::A3),
                4 => Partner::Source(Rp::A1_5),
                8 => Partner::Source(Rp::Default),
                16 | 32 | 64 => Partner::Debug,
                _ => Partner::Unknown,
            }
        };
        Self {
            partner,
            orientation,
            source: src,
            water: misc & 0x80 != 0,
            vbus_error: misc & 0x10 != 0,
            legacy: legacy & 2 != 0,
            noncompliant: legacy & 1 != 0,
        }
    }
    /// Orientation of the opposite pin for VCONN.
    pub const fn vconn_bits(self) -> Result<u8> {
        if self.water {
            return Err(Error::Device(Fault::Water));
        }
        if self.vbus_error
            || !matches!(
                self.partner,
                Partner::Source(_) | Partner::PoweredCable | Partner::Sink | Partner::Cable
            )
        {
            return Err(Error::Invalid(Invalid::Port));
        }
        match self.orientation {
            Some(Orientation::Cc1) => Ok(7),
            Some(Orientation::Cc2) => Ok(3),
            None => Err(Error::Invalid(Invalid::Port)),
        }
    }
}
impl Controller {
    /// A legacy cable reset needs a confirmed disable or the remainder
    /// of its 50 ms dwell. Retain this controller and clock on cancellation.
    pub const fn legacy_pending(&self) -> bool {
        self.legacy.pending()
    }
    async fn disable_cc<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let cc = self.cfg.pages.typec;
        // linux: smb5_configure_typec. VBUS may have arrived before CC
        // across reboot, leaving the legacy detection logic latched.
        if cc.byte(b, h, LEGACY_CABLE).await.map_err(bus)? & 2 != 0 {
            self.legacy.request();
        }
        if self.legacy.pending() {
            self.legacy.confirm(b, h).await
        } else {
            checked(b, h, cc, TYPE_C_MODE, 31, Role::Disabled.bits()).await
        }
    }
    /// Recover a legacy indication on a cable already present at handoff.
    /// Quiesce USB data and PD, suspend USB input and turn off charging,
    /// VCONN and boost first. Leave CC disabled for [`Self::role`] to
    /// restore the authorized role after the hold. Returns false if the
    /// PMIC has no legacy indication and there is no interrupted reset.
    pub async fn reset_legacy<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        let p = self.independent()?;
        if !self.legacy.pending() && p.typec.byte(b, h, LEGACY_CABLE).await.map_err(bus)? & 2 == 0 {
            return Ok(false);
        }
        if p.typec.byte(b, h, U_USB_CFG).await.map_err(bus)? & 1 != 0 {
            return Err(Unsupported::Micro.into());
        }
        if p.usb.byte(b, h, CMD_IL).await.map_err(bus)? & 1 == 0
            || p.charger.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0
            || p.typec.byte(b, h, VCONN).await.map_err(bus)? & 2 != 0
            || p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0
        {
            return Err(Invalid::Conflict.into());
        }
        self.legacy.request();
        self.legacy.confirm(b, h).await?;
        Ok(true)
    }
    /// Configure Type-C interrupts and controls. Use only on a detached
    /// Type-C port with the external power path quiesced.
    pub async fn typec<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        role: Role,
        rp: Rp,
        water_irq: bool,
    ) -> Result<()> {
        let p = self.independent()?;
        let cc = p.typec;
        self.validate_rp(rp)?;
        if !matches!(role, Role::Disabled | Role::Sink) && self.cfg.cap.otg_ma < 500 {
            return Err(Error::Invalid(Invalid::Limit));
        }
        if p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        if cc.byte(b, h, U_USB_CFG).await.map_err(bus)? & 1 != 0 {
            return Err(Error::Unsupported(Unsupported::Micro));
        }
        if cc.byte(b, h, TYPE_C_MISC).await.map_err(bus)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        self.disable_cc(b, h).await?;
        checked(b, h, cc, VCONN, 3, 1).await?;
        checked(b, h, cc, TYPE_C_INT1, 255, 0).await?;
        checked(b, h, cc, TYPE_C_INT2, 255, 0x40 | u8::from(water_irq) << 2).await?;
        checked(b, h, cc, DEBUG_SRC, 1, 1).await?;
        checked(b, h, cc, EXIT_STATE, 4, 4).await?;
        checked(b, h, p.usb, TYPE_C_CFG, 0x80, 0).await?;
        checked(b, h, p.usb, USB_LOAD, 15, 0).await?;
        self.advertise(b, h, rp).await?;
        self.role(b, h, role).await
    }
    /// Select local Rp independently of the data role.
    pub async fn advertise<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        rp: Rp,
    ) -> Result<()> {
        self.validate_rp(rp)?;
        checked(b, h, self.independent()?.typec, CURRSRC, 3, rp as u8).await
    }
    fn validate_rp(&self, rp: Rp) -> Result<()> {
        let required = match rp {
            Rp::Default => 0,
            Rp::A1_5 => 1500,
            Rp::A3 => 3000,
        };
        if required > self.cfg.cap.otg_ma {
            return Err(Error::Invalid(Invalid::Limit));
        }
        Ok(())
    }
    /// Set the Type-C power role. Set the PD PHY roles separately.
    /// An active role finishes any outstanding legacy reset first.
    pub async fn role<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        role: Role,
    ) -> Result<()> {
        let p = self.independent()?;
        if !matches!(role, Role::Disabled | Role::Sink) && self.cfg.cap.otg_ma < 500 {
            return Err(Error::Invalid(Invalid::Limit));
        }
        if role != Role::Disabled {
            self.legacy.finish(b, h).await?;
        }
        if !matches!(role, Role::Disabled | Role::Sink) {
            if p.typec.byte(b, h, TYPE_C_MISC).await.map_err(bus)? & 0x80 != 0 {
                return Err(Error::Device(Fault::Water));
            }
        } else if p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        if role == Role::Disabled {
            return self.disable_cc(b, h).await;
        }
        checked(b, h, p.typec, TYPE_C_MODE, 0x1f, role.bits()).await
    }
    /// Observe orientation before and after reading the comparators.
    /// A changing cable is reported for a later retry by the worker.
    pub async fn port<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Port> {
        self.active()?;
        self.read_port(b, h).await
    }

    /// Acknowledge a stable dual-Rp accessory and read its advertised
    /// level. Use after [`crate::input::Conditioning::Oplus`] setup.
    /// The host must authorize any input change independently. This
    /// leaves [`Self::port`] classification and PD eligibility unchanged.
    pub async fn accessory<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Rp> {
        let p = self.independent()?;
        let before = self.read_port(b, h).await?;
        if before.water {
            return Err(Fault::Water.into());
        }
        if before.source
            || before.vbus_error
            || before.legacy
            || before.noncompliant
            || before.partner != Partner::Debug
            || !matches!(
                p.typec.byte(b, h, DEBUG_SNK).await.map_err(bus)? & 31,
                7 | 0x17
            )
        {
            return Err(Invalid::Port.into());
        }
        let read = p.typec.byte(b, h, TYPE_C_SNK).await.map_err(bus)?;
        let rp = Port::accessory_rp(read).ok_or(Invalid::Port)?;
        checked(b, h, p.typec, DEBUG_SNK, 31, 0x17).await?;
        if self.read_port(b, h).await? != before
            || p.typec.byte(b, h, TYPE_C_SNK).await.map_err(bus)? & 0x7f != read & 0x7f
        {
            return Err(Fault::Unstable.into());
        }
        Ok(rp)
    }

    pub(crate) async fn check_sink<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let p = self.cfg.pages;
        let rt = p.usb.byte(b, h, RT_STS).await.map_err(bus)?;
        if rt & 0x3f != 0x10 {
            return Err(Fault::Input(rt).into());
        }
        let port = self.read_port(b, h).await?;
        if port.water {
            return Err(Fault::Water.into());
        }
        if port.source
            || port.vbus_error
            || port.noncompliant
            || !(matches!(port.partner, Partner::Source(_))
                || port.legacy && port.partner == Partner::Detached)
        {
            return Err(Invalid::Port.into());
        }
        Ok(())
    }

    async fn read_port<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Port> {
        let cc = self.cfg.pages.typec;
        let misc = cc.byte(b, h, TYPE_C_MISC).await.map_err(bus)?;
        let sink = cc.byte(b, h, TYPE_C_SNK).await.map_err(bus)?;
        let source = cc.byte(b, h, TYPE_C_SRC).await.map_err(bus)?;
        let legacy = cc.byte(b, h, LEGACY_CABLE).await.map_err(bus)?;
        if misc != cc.byte(b, h, TYPE_C_MISC).await.map_err(bus)? {
            return Err(Error::Device(Fault::Unstable));
        }
        Ok(Port::decode(misc, sink, source, legacy))
    }
    /// Drive the inactive pin. linux: smblib_vconn_regulator_enable.
    pub async fn vconn<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let cc = self.independent()?.typec;
        let bits = if on {
            self.port(b, h).await?.vconn_bits()?
        } else {
            1
        };
        checked(b, h, cc, VCONN, 7, bits).await
    }
    /// Enter or leave a policy-authorized PD power role swap.
    /// linux: smblib_set_prop_pr_swap_in_progress.
    pub async fn swapping<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        enabled: bool,
    ) -> Result<()> {
        let cc = self.independent()?.typec;
        let orientation = if enabled {
            let port = self.port(b, h).await?;
            port.vconn_bits()?;
            if port.orientation == Some(Orientation::Cc2) {
                7
            } else {
                5
            }
        } else {
            0
        };
        checked(b, h, cc, DEBOUNCE, 4, u8::from(enabled) << 2).await?;
        checked(b, h, cc, EXIT_STATE, 8, u8::from(enabled) << 3).await?;
        checked(b, h, cc, CCOUT, 7, orientation).await
    }
}
