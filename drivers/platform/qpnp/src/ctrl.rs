//! PM6350 power-on block and PMIC timings.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus, wire};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::us};
use spmi::{Peripheral, Spmi};

/// Control waits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// LDO VREG_READY.
    pub vreg: Bound,
}
impl Timeouts {
    /// linux: leds-qpnp-vibrator-ldo.c qpnp_vib_ldo_poll_status.
    pub const LINUX: Self = Self {
        vreg: Bound::new(us(1000), us(100)),
    };
}
/// Power-on block wiring.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// PON page.
    pub page: Peripheral,
    /// Pull up KPDPWR.
    pub power_pull: bool,
    /// Pull up RESIN.
    pub resin_pull: bool,
    /// Gen2 contact filter.
    pub debounce_us: u32,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No PMIC access.
    Attached,
    /// Programming keys.
    Starting,
    /// Key status valid.
    Running,
    /// Configuration failed.
    Failed,
    /// Interrupts detached by caller.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// One sample, true for pressed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Keys {
    /// Power button.
    pub power: bool,
    /// Active reset input.
    pub resin: bool,
}
/// PON keys. The hardware reset timers belong to firmware.
pub struct Controller {
    config: Config,
    state: State,
    gen3: bool,
}
impl Controller {
    /// Bind PON.
    pub const fn new(config: Config) -> Self {
        Self {
            config,
            state: State::Attached,
            gen3: false,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Identify the PON generation. Gen3 exposes separate PBS and HLOS
    /// pages and has no software pull control.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let result = self.setup(b, h).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    async fn setup<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let cfg = self.config;
        let p = cfg.page;
        let subtype = p.byte(b, h, 0x05).await.map_err(bus)?;
        self.gen3 = match subtype {
            4 | 5 => false,
            9 => true,
            _ => return Err(Error::Unsupported(Unsupported::Page(subtype))),
        };
        if !self.gen3 {
            let pull = u8::from(cfg.resin_pull) | (u8::from(cfg.power_pull) << 1);
            for (offset, mask, value) in
                [(0x70, 3, pull), (0x71, 15, wire::debounce(cfg.debounce_us))]
            {
                if !p
                    .update_checked(b, h, offset, mask, value)
                    .await
                    .map_err(bus)?
                {
                    return Err(Fault::Key(offset).into());
                }
            }
        }
        Ok(())
    }
    /// Sample both physical keys in one SPMI operation.
    /// linux: qpnp-power-on.c qpnp_pon_input_dispatch.
    pub async fn keys<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Keys> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let rt = self.config.page.byte(b, h, 0x10).await.map_err(bus)?;
        let (power, resin) = if self.gen3 { (128, 64) } else { (1, 2) };
        Ok(Keys {
            power: rt & power != 0,
            resin: rt & resin != 0,
        })
    }
    /// Read the effective hardware interval for software power-key
    /// debounce. Supply the PBS page only on Gen3 where it is mapped.
    /// linux: qpnp_pon_get_dbc().
    pub async fn reporter<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        pbs: Option<Peripheral>,
    ) -> Result<crate::input::Reporter> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let page = if self.gen3 {
            pbs.unwrap_or(self.config.page)
        } else {
            self.config.page
        };
        let ctrl = page.byte(b, h, 0x71).await.map_err(bus)?;
        Ok(crate::input::Reporter::new(us(u64::from(
            wire::debounce_us(ctrl),
        ))))
    }
    /// Stop after the caller masks both interrupts. Keep the wake pulls.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Stopped);
    }
}
