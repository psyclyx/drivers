//! One idempotent regulator consumer over the GDSC's reference count.
//! linux: gdsc-regulator.c gdsc_enable and gdsc_disable.
use crate::{Controller, Error, Invalid, Result};
use hw::{Diag, Mmio, Sleep};

/// Independent software vote for a single started GDSC. Level one
/// acquires one reference and zero releases it. Keep the vote bound
/// to the same controller and do not release its reference directly.
///
/// After an interrupted transition restore the controller with
/// [Controller::restore] before repeating or withdrawing the request.
/// Quiesce the client before withdrawing. Return the domain to software
/// control before accessing clients that cannot tolerate idle collapse.
#[derive(Debug, Default)]
#[must_use]
pub struct Vote {
    held: bool,
}

impl Vote {
    /// Begin without a reference.
    pub const fn new() -> Self {
        Self { held: false }
    }
    /// Last confirmed ownership, unchanged across interrupted updates.
    pub const fn held(&self) -> bool {
        self.held
    }
    fn change(&self, level: u16) -> Result<Option<bool>> {
        if level > 1 {
            return Err(Invalid::Level.into());
        }
        let on = level == 1;
        Ok((self.held != on).then_some(on))
    }
}

impl<M: Mmio> regulator::Level<Controller<M>> for Vote {
    type Error = Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        controller: &mut Controller<M>,
        h: &H,
        level: u16,
    ) -> Result<()> {
        controller.ready()?;
        if let Some(on) = self.change(level)? {
            if on {
                controller.acquire(h).await?;
            } else {
                controller.release(h).await?;
            }
            self.held = on;
        }
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn single_balanced_vote() {
    let vote = Vote { held: kani::any() };
    let level: u16 = kani::any();
    match vote.change(level) {
        Err(_) => assert!(level > 1),
        Ok(Some(on)) => {
            assert_ne!(on, vote.held);
            assert_eq!(u16::from(on), level);
        }
        Ok(None) => assert_eq!(u16::from(vote.held), level),
    }
}
