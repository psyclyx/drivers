//! Railway votes and consumer-specific settings for physical supplies.
use crate::{Controller, Error, Key, Parameters, Request, Scope};
use hw::{Diag, Sleep};
use rpm::Rpm;
/// One slot and its target context.
pub struct Port<'a, const N: usize> {
    rail: &'a mut Controller<N>,
    client: usize,
    scope: Scope,
    key: Key,
}
impl<const N: usize> Controller<N> {
    /// Borrow a dedicated slot. Nonzero demands enable and vote a level.
    /// Zero withdraws that slot, leaving all other consumers unchanged.
    pub fn port(&mut self, client: usize, scope: Scope, floor: bool) -> Port<'_, N> {
        Port {
            rail: self,
            client,
            scope,
            key: if floor { Key::FloorLevel } else { Key::Level },
        }
    }
}
impl<B: Rpm + ?Sized, const N: usize> regulator::Level<B> for Port<'_, N> {
    type Error = Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> crate::Result<()> {
        if level == 0 {
            return self.rail.remove(b, h, self.client).await;
        }
        self.request(b, h, level, true).await
    }
}
impl<B: Rpm + ?Sized, const N: usize> regulator::Standby<B> for Port<'_, N> {
    async fn standby<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> crate::Result<()> {
        self.request(b, h, level, false).await
    }
}
impl<const N: usize> Port<'_, N> {
    // linux: rpm_vreg_set_voltage and rpm_vreg_disable. Keep the
    // level KVP when clearing this client's enable contribution.
    async fn request<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
        enabled: bool,
    ) -> crate::Result<()> {
        let params = Parameters::EMPTY.enabled(enabled).with(
            self.rail.cfg.ty,
            self.key,
            u32::from(level),
        )?;
        self.rail
            .set(
                b,
                h,
                self.client,
                Request {
                    scope: self.scope,
                    params,
                },
            )
            .await
    }
}

/// One resource client with caller-supplied, one-based regulator levels.
/// See [`Controller::preset`].
pub struct Preset<'a, const N: usize> {
    pub(crate) rail: &'a mut Controller<N>,
    pub(crate) client: usize,
    pub(crate) scope: Scope,
    pub(crate) levels: &'a [Parameters],
}

pub(crate) fn select(levels: &[Parameters], level: u16) -> crate::Result<Option<Parameters>> {
    let Some(index) = level.checked_sub(1) else {
        return Ok(None);
    };
    let params = levels
        .get(usize::from(index))
        .ok_or(Error::Invalid(crate::Invalid::Preset))?;
    Ok(Some(params.enabled(true)))
}

impl<B: Rpm + ?Sized, const N: usize> regulator::Level<B> for Preset<'_, N> {
    type Error = Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> crate::Result<()> {
        if let Some(params) = select(self.levels, level)? {
            self.rail
                .set(
                    b,
                    h,
                    self.client,
                    Request {
                        scope: self.scope,
                        params,
                    },
                )
                .await
        } else {
            self.rail.remove(b, h, self.client).await
        }
    }
}
