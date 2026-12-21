//! Charge manager interface for the primary path.
//!
//! linux: max77779_get_usecase, max77779_set_insel and
//! max77779_set_charger_current_max_ua. During a direct charge the
//! converter regulates pack current. The primary controller isolates
//! the unused input and enforces configured overcurrent protection.
use crate::{
    Error, Fault, Input, Invalid, Limits, Result,
    paths::{Buck, Route, Router, State},
    protection::Overcurrent,
};
use charger::{Input as Supply, Route as Request};
use gpio::Output;
use hw::{Diag, Sleep, error::BusError};
use i2c::I2c;

/// Bypass path for wired direct charge. Wireless always uses all-off
/// mode on the buck with CP_EN asserted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bypass {
    /// Enable the primary's internal bypass.
    Internal,
    /// Keep internal bypass off for an external reverse 1:2 path.
    External,
}
/// Temporary borrow of an exclusively controlled primary charger.
/// Keep the same bindings and protection throughout a pump session.
pub struct Primary<'a, P, G: ?Sized> {
    /// Owner of the charger and saved limits.
    pub router: &'a mut Router<P>,
    /// External controls shared with other bus users.
    pub outputs: &'a mut G,
    /// Hardware selection for USB direct charging.
    pub bypass: Bypass,
    /// Expected, previously programmed COP limits. Supply `None` only
    /// when equivalent external protection is provided. Live alert
    /// and enabled threshold checks always apply.
    pub protection: Option<Overcurrent>,
}
fn input(src: Supply) -> Input {
    match src {
        Supply::Usb => Input::Wired,
        Supply::Wireless => Input::Wireless,
    }
}
impl<P: Copy + Eq, G: ?Sized> Primary<'_, P, G> {
    /// Translate and validate the primary charger request. This does
    /// not enable a converter, enable a source or inspect hardware.
    pub fn plan(&self, request: Request) -> Result<Route> {
        let route = match request {
            Request::Off => Route::Suspend,
            Request::Isolate(src) => Route::Isolate(input(src)),
            Request::System {
                input: src,
                input_ua,
                float_uv,
            } => Route::Buck(Buck {
                charge: false,
                limits: Limits {
                    input: input(src),
                    input_ua,
                    // A valid threshold is required even in buck-only mode.
                    charge_ua: crate::charger::MIN_CURRENT_UA,
                    voltage_uv: float_uv,
                },
            }),
            Request::Charge(src, load) => Route::Buck(Buck {
                charge: true,
                limits: Limits {
                    input: input(src),
                    input_ua: load.input_ua,
                    charge_ua: load.charge_ua,
                    voltage_uv: load.float_uv,
                },
            }),
            Request::Direct {
                input: src,
                input_ua,
                charge_ua,
            } => {
                if charge_ua == 0 {
                    return Err(Invalid::Limits.into());
                }
                Route::Direct {
                    input: input(src),
                    input_ua,
                    reverse: src == Supply::Usb && self.bypass == Bypass::External,
                }
            }
        };
        self.router.cfg.resolve(route).map(|(route, _)| route)
    }
    async fn guard<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        charge_ua: u32,
    ) -> Result<()> {
        let info = self.router.charger().overcurrent(b, h).await?;
        let cfg = info.config;
        if info.alert
            || cfg.enable && (cfg.limit_ua < charge_ua || cfg.warn_ua < charge_ua)
            || self.protection.is_some_and(|expected| {
                !expected.enable
                    || cfg
                        != Overcurrent {
                            warn_ua: expected.warn_ua / 500 * 500,
                            limit_ua: expected.limit_ua / 500 * 500,
                            ..expected
                        }
            })
        {
            return Err(Fault::Overcurrent.into());
        }
        Ok(())
    }
}
impl<B: I2c + ?Sized, P: Copy + Eq, G: Output<B, Pin = P> + ?Sized> charger::Buck<B>
    for Primary<'_, P, G>
where
    G::Error: BusError,
{
    type Error = Error;
    async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        request: Request,
    ) -> Result<()> {
        let route = self.plan(request)?;
        match request {
            Request::Off => {
                // Failed or cancelled transitions retain their snapshots.
                // A repeated cutoff must repair a brownout too.
                if matches!(
                    self.router.state(),
                    State::Changing | State::Stopping | State::Failed
                ) || self.router.route() == Some(Route::Suspend)
                {
                    self.router.stop(self.outputs, b, h).await?;
                }
            }
            Request::Charge(_, load) => self.guard(b, h, load.charge_ua).await?,
            Request::Direct { charge_ua, .. } => self.guard(b, h, charge_ua).await?,
            Request::Isolate(_) | Request::System { .. } => (),
        }
        self.router.set(self.outputs, b, h, route).await?;
        self.router.verify(b, h).await
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H) -> Result<()> {
        let route = self.router.route().ok_or(Invalid::State)?;
        if !matches!(
            route,
            Route::Buck(_) | Route::Direct { .. } | Route::Isolate(_) | Route::Suspend
        ) {
            return Err(Invalid::Route.into());
        }
        self.router.verify(b, h).await?;
        if matches!(route, Route::Buck(_) | Route::Direct { .. }) {
            self.guard(b, h, 0).await?;
        }
        self.router.kick(b, h).await
    }
}
