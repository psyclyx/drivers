//! Regulator consumers with independent enable, voltage and load votes.
//!
//! Linux `drivers/regulator/core.c` aggregates voltage ranges and
//! enabled-device loads before calling `rpm-smd-regulator.c`. Keep the
//! constraints on this side of the firmware boundary. RPM only sees the
//! resulting voltage, SMPS current or generation-specific LDO mode.
//!
//! Install identical ranges and a common LDO threshold on all ports for
//! a resource. Use a dedicated client slot for each consumer. Raw RPM
//! requests and preset levels may contribute a mode floor in addition
//! to the physical loads from these ports.

mod bank;
use crate::{Controller, Error, Invalid, Key, Parameters, Request, Result, Scope, Type};
pub use bank::{Bank, Rail, Slot};
use hw::{Diag, Sleep};
use regulator::{
    LinearRange,
    demand::{Consumer, Demand},
};
use rpm::Rpm;

/// Borrowed physical supply consumer. See [`Controller::consumer`].
pub struct Port<'a, const N: usize> {
    pub(crate) rail: &'a mut Controller<N>,
    pub(crate) client: usize,
    pub(crate) scope: Scope,
    pub(crate) ty: Type,
    pub(crate) ranges: &'a [LinearRange],
    pub(crate) hpm_ua: u32,
}

/// Minima already expressed in firmware units, with the constraints
/// that still apply when requests from other clients are merged.
#[derive(Clone, Copy)]
pub(crate) struct Contribution {
    pub(crate) request: Request,
    limits: Limits,
}
impl From<Request> for Contribution {
    fn from(request: Request) -> Self {
        Self {
            request,
            limits: Limits::NONE,
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Limits {
    ceiling: u32,
    ldo_ua: u32,
    hpm_ua: u32,
}
impl Limits {
    const NONE: Self = Self {
        ceiling: u32::MAX,
        ldo_ua: 0,
        hpm_ua: 0,
    };
    pub(crate) fn merge(self, other: Self) -> Result<Self> {
        if self.hpm_ua != 0 && other.hpm_ua != 0 && self.hpm_ua != other.hpm_ua {
            return Err(Error::Invalid(Invalid::Load));
        }
        Ok(Self {
            ceiling: self.ceiling.min(other.ceiling),
            ldo_ua: self
                .ldo_ua
                .checked_add(other.ldo_ua)
                .ok_or(Error::Invalid(Invalid::Load))?,
            hpm_ua: self.hpm_ua.max(other.hpm_ua),
        })
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Total {
    params: Parameters,
    limits: Limits,
}
impl Total {
    pub(crate) const EMPTY: Self = Self {
        params: Parameters::EMPTY,
        limits: Limits::NONE,
    };
    pub(crate) fn add(&mut self, ty: Type, c: Contribution) -> Result<()> {
        self.params = self.params.aggregate(ty, &c.request.params)?;
        self.limits = self.limits.merge(c.limits)?;
        Ok(())
    }
    pub(crate) fn resolve(self, ty: Type) -> Result<Parameters> {
        if self
            .params
            .get(Key::Voltage)
            .is_some_and(|uv| uv > self.limits.ceiling)
        {
            return Err(Error::Invalid(Invalid::Voltage));
        }
        if self.limits.hpm_ua == 0 {
            return Ok(self.params);
        }
        let mode = Parameters::EMPTY.load(ty, self.limits.ldo_ua, self.limits.hpm_ua)?;
        self.params.aggregate(ty, &mode)
    }
}

impl<const N: usize> Port<'_, N> {
    fn encode(&self, d: Demand) -> Result<Option<Contribution>> {
        if d == Demand::OFF {
            return Ok(None);
        }
        if !d.valid() {
            return Err(Error::Invalid(Invalid::Voltage));
        }
        let mut params = Parameters::EMPTY.enabled(d.enabled);
        let mut limits = Limits::NONE;
        if let Some((lo, hi)) = d.voltage {
            params = params.voltage(self.ty, self.ranges, lo, hi)?;
            limits.ceiling = hi;
        }
        if let Some(ua) = d.load_ua {
            params = params.load(self.ty, ua, self.hpm_ua)?;
            if matches!(self.ty, Type::Ldo(_)) {
                limits.hpm_ua = self.hpm_ua;
                limits.ldo_ua = ua;
            }
        }
        Ok(Some(Contribution {
            request: Request {
                scope: self.scope,
                params,
            },
            limits,
        }))
    }
}
impl<B: Rpm + ?Sized, const N: usize> Consumer<B> for Port<'_, N> {
    type Error = Error;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        request: Demand,
    ) -> Result<()> {
        let next = self.encode(request)?;
        self.rail.change(b, h, self.client, next).await
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn aggregate_constraints() {
        let a = Limits {
            ceiling: kani::any(),
            ldo_ua: kani::any(),
            hpm_ua: kani::any(),
        };
        let b = Limits {
            ceiling: kani::any(),
            ldo_ua: kani::any(),
            hpm_ua: kani::any(),
        };
        let result = a.merge(b);
        let sum = u64::from(a.ldo_ua) + u64::from(b.ldo_ua);
        let same = a.hpm_ua == 0 || b.hpm_ua == 0 || a.hpm_ua == b.hpm_ua;
        assert_eq!(result.is_ok(), same && u32::try_from(sum).is_ok());
        if let Ok(c) = result {
            assert_eq!(u64::from(c.ldo_ua), sum);
            assert_eq!(c.ceiling, a.ceiling.min(b.ceiling));
            assert_eq!(c.hpm_ua, a.hpm_ua.max(b.hpm_ua));
        }
    }
}
