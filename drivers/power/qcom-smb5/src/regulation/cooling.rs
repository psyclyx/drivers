//! Aggregate FCC vote. linux: smblib_set_prop_system_temp_level.
use crate::{
    Charge, Controller, Error, Invalid, Result,
    error::bus,
    io::checked,
    regs::{CHG_ENABLE, CHG_PAUSE, FCC},
    secondary::combine,
    wire::encode,
};
use hw::{Diag, Sleep};
use spmi::Spmi;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Vote {
    level: u32,
    ma: Option<u16>,
}
impl Vote {
    pub(crate) const NONE: Self = Self { level: 0, ma: None };
    pub(crate) const fn maximum_ma(self, current: u16) -> u16 {
        match self.ma {
            Some(ma) if ma < current => ma,
            _ => current,
        }
    }
    pub(crate) const fn apply(self, mut charge: Charge) -> Option<Charge> {
        charge.current_ma = self.maximum_ma(charge.current_ma);
        if charge.current_ma == 0 {
            None
        } else {
            Some(charge)
        }
    }
}
/// System thermal voter. Level zero removes the vote. Level one uses
/// the first supplied FCC limit. The level after the final limit
/// disables charging. Supply a descending, nonzero table in mA.
///
/// Retain the same table across borrows. A terminal vote and a failed
/// change leave the charger off. Enable explicitly after requalification.
/// Stop a secondary before applying a vote. A conflicting thermal
/// restriction immediately inhibits SMB_EN and requests device cleanup.
pub struct Governor<'a> {
    controller: &'a mut Controller,
    levels: &'a [u16],
}
impl Controller {
    /// Bind a descending table of intermediate limits in mA. The host
    /// retains control over initial and terminal charging permission.
    pub fn governor<'a>(&'a mut self, levels: &'a [u16]) -> Result<Governor<'a>> {
        if levels.len() >= u32::MAX as usize {
            return Err(Invalid::Range.into());
        }
        let mut previous = self.cfg.cap.charge_ma;
        for &level in levels {
            encode(level, 50, previous, 50)?;
            previous = level;
        }
        let bound = Governor {
            controller: self,
            levels,
        };
        if bound.vote(bound.controller.cooling.level)? != bound.controller.cooling {
            return Err(Invalid::Conflict.into());
        }
        Ok(bound)
    }
    /// Last accepted system thermal level.
    pub const fn cooling_level(&self) -> u32 {
        self.cooling.level
    }
}
impl Governor<'_> {
    fn vote(&self, level: u32) -> Result<Vote> {
        if level == 0 {
            return Ok(Vote::NONE);
        }
        let index = (level - 1) as usize;
        let ma = if index == self.levels.len() {
            0
        } else {
            *self.levels.get(index).ok_or(Invalid::Range)?
        };
        Ok(Vote {
            level,
            ma: Some(ma),
        })
    }
}
impl<B: Spmi + ?Sized> thermal::Cooling<B> for Governor<'_> {
    type Error = Error;
    fn maximum(&self) -> u32 {
        self.levels.len() as u32 + 1
    }
    fn current(&self) -> u32 {
        self.controller.cooling_level()
    }
    async fn cool<H: Sleep + Diag + ?Sized>(&mut self, b: &mut B, h: &H, level: u32) -> Result<()> {
        let next = self.vote(level)?;
        let c = &mut *self.controller;
        let page = c.active()?.charger;
        // An unchanged vote can outlive a read-only firmware handoff.
        // Reassert the cutoff until a profile is installed.
        if c.cooling == next && (level == 0 || c.profile().is_some()) {
            return Ok(());
        }
        if c.grant().is_some() {
            if level != 0 {
                let gate = c.isolate(b, h).await;
                let main = checked(b, h, page, CHG_ENABLE, 1, 0).await;
                combine(gate, main)?;
            }
            return Err(Invalid::Conflict.into());
        }
        c.exclusive()?;
        let profile = c.profile;
        let zone = c.zone;
        let target = profile.and_then(|charge| next.apply(charge));
        let restore = target.is_some()
            && page.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0
            && page.byte(b, h, CHG_PAUSE).await.map_err(bus)? & 1 == 0;
        c.begin(b, h).await?;
        let result = if let Some(charge) = target {
            checked(b, h, page, FCC, 255, (charge.current_ma / 50) as u8).await
        } else {
            Ok(())
        };
        c.finish(h, result, profile)?;
        c.zone = zone;
        c.cooling = next;
        if restore {
            c.enable(b, h, true).await?;
        }
        Ok(())
    }
}
#[cfg(kani)]
#[kani::proof]
fn cooling_ceiling() {
    let current = kani::any();
    let cap = kani::any();
    let vote = Vote {
        level: 1,
        ma: Some(cap),
    };
    let effective = vote.maximum_ma(current);
    assert_eq!(effective, current.min(cap));
    assert_eq!(Vote::NONE.maximum_ma(current), current);
}
