//! PON control fields. linux: qpnp_pon_reset_config,
//! qpnp_resin_pon_reset_config and qpnp_pon_read_gen2_pon_reasons.
use crate::{
    Action, Fault, Mode, Pmic, Result, Unsupported,
    error::bus,
    regs::{
        FAULT_REASON1, OFF_REASON, PERPH_SUBTYPE, POFF_REASON1, PON_REASON1, POWER_OFF_MASK,
        PS_HOLD_RST_CTL, PS_HOLD_RST_CTL_GEN3, RESET_EN, RESIN_S2_CNTL, WARM_RESET_REASON1,
    },
};
use core::time::Duration;
use hw::{Diag, Sleep, wait::delay};
use spmi::{Peripheral, Spmi};
/// Gen2 reasons in hardware bit order, without clearing any latch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Causes {
    /// Power-on source.
    pub on: u8,
    /// Warm restart sources.
    pub warm: u8,
    /// Last power-off source.
    pub off: u8,
    /// Power-off class.
    pub class: u8,
    /// Combined fault sources.
    pub fault: u16,
    /// Stage-three reset sources.
    pub stage3: u8,
}

impl Causes {
    pub(crate) async fn read<B: Spmi + ?Sized>(
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        page: Peripheral,
    ) -> Result<Self> {
        let mut faults = [0; 3];
        page.read(b, h, FAULT_REASON1, &mut faults)
            .await
            .map_err(bus)?;
        Ok(Self {
            on: page.byte(b, h, PON_REASON1).await.map_err(bus)?,
            warm: page.byte(b, h, WARM_RESET_REASON1).await.map_err(bus)?,
            off: page.byte(b, h, POFF_REASON1).await.map_err(bus)?,
            class: page.byte(b, h, OFF_REASON).await.map_err(bus)?,
            fault: u16::from_le_bytes([faults[0], faults[1]]),
            stage3: faults[2],
        })
    }
}
pub(crate) async fn update<B: Spmi + ?Sized>(
    b: &mut B,
    h: &(impl Sleep + Diag + ?Sized),
    page: Peripheral,
    reg: u8,
    mask: u8,
    value: u8,
) -> Result<()> {
    if !page
        .update_checked(b, h, reg, mask, value)
        .await
        .map_err(bus)?
    {
        return Err(Fault::Field(reg).into());
    }
    Ok(())
}
#[derive(Clone, Copy)]
struct Fields {
    action: u8,
    enabled: bool,
}
impl Fields {
    const EMPTY: Self = Self {
        action: 0,
        enabled: false,
    };
    async fn read<B: Spmi + ?Sized>(
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        page: Peripheral,
        reg: u8,
    ) -> Result<Self> {
        let mut pair = [0; 2];
        page.read(b, h, reg, &mut pair).await.map_err(bus)?;
        Ok(Self {
            action: pair[0] & POWER_OFF_MASK,
            enabled: pair[1] & RESET_EN != 0,
        })
    }
    fn target(self, action: Option<Action>) -> Self {
        action.map_or(
            Self {
                enabled: false,
                ..self
            },
            |v| Self {
                enabled: true,
                action: v as u8,
            },
        )
    }
    async fn write<B: Spmi + ?Sized>(
        self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        page: Peripheral,
        reg: u8,
        settle: Duration,
    ) -> Result<()> {
        update(b, h, page, reg + 1, RESET_EN, 0).await?;
        // Ten sleep clock cycles plus tolerance. A retry restarts this
        // interval because the controller may have lost the acknowledgement.
        delay(h, settle).await;
        update(b, h, page, reg, POWER_OFF_MASK, self.action).await?;
        if self.enabled {
            update(b, h, page, reg + 1, RESET_EN, RESET_EN).await?;
        }
        Ok(())
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Saved {
    reg: u8,
    hold: Fields,
    resin: Fields,
}
impl Saved {
    pub(crate) const EMPTY: Self = Self {
        reg: 0,
        hold: Fields::EMPTY,
        resin: Fields::EMPTY,
    };
    pub(crate) const fn gen2(self) -> bool {
        self.reg == PS_HOLD_RST_CTL
    }
    pub(crate) async fn probe<B: Spmi + ?Sized>(
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        pmic: Pmic,
    ) -> Result<Self> {
        let page = pmic.page;
        let reg = match page.byte(b, h, PERPH_SUBTYPE).await.map_err(bus)? {
            4 | 5 => PS_HOLD_RST_CTL,
            8 | 9 => PS_HOLD_RST_CTL_GEN3,
            v => return Err(Unsupported::Page(v).into()),
        };
        let hold = Fields::read(b, h, page, reg).await?;
        let resin = if pmic.resin.is_some() {
            Fields::read(b, h, page, RESIN_S2_CNTL).await?
        } else {
            Fields::EMPTY
        };
        Ok(Self { reg, hold, resin })
    }
    pub(crate) async fn program<B: Spmi + ?Sized>(
        self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        pmic: Pmic,
        mode: Option<Mode>,
        settle: Duration,
    ) -> Result<()> {
        let hold = mode.map_or(self.hold, |v| self.hold.target(pmic.hold.action(v)));
        hold.write(b, h, pmic.page, self.reg, settle).await?;
        if let Some(routes) = pmic.resin {
            let fields = mode.map_or(self.resin, |v| self.resin.target(routes.action(v)));
            fields.write(b, h, pmic.page, RESIN_S2_CNTL, settle).await?;
        }
        Ok(())
    }
}
