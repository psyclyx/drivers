//! Supply order from cm4_reg_ctrl_desc. The caller maps each logical
//! supply to a regulator or a firmware operation. Serialize all changes.
use crate::{Error, Fault, Invalid, Result};
use hw::{Kind, Sleep, time::ms, wait};
use regulator::sequence::Step;

mod managed;
pub(crate) use managed::gpio;
pub use managed::{Pins, Power, State};

fn supply(k: Kind) -> Error {
    if k == Kind::Gone {
        Error::Gone
    } else {
        Error::Device(Fault::Power(k))
    }
}

const fn steps([a, b, c]: [u16; 3]) -> [Step; 3] {
    [
        Step {
            after_on: ms(1),
            after_off: ms(1),
            ..Step::new(a)
        },
        Step {
            after_on: ms(10),
            after_off: ms(1),
            ..Step::new(b)
        },
        Step {
            after_on: ms(1),
            after_off: ms(1),
            ..Step::new(c)
        },
    ]
}
const WAITS: [Step; 3] = steps([1; 3]);

/// Panel power input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rail {
    /// Interface supply.
    Vddi,
    /// Analog supply.
    Vci,
    /// Digital supply.
    Vddd,
}

/// Access to the caller's supply controls.
pub trait Rails {
    /// Request a rail change. An error leaves its previous state in effect.
    fn set(&mut self, rail: Rail, on: bool) -> core::result::Result<(), Kind>;
}
/// State of a power sequence, including partial startup. Keep the same
/// monotonic clock through recovery. After interruption, complete
/// [Self::pre_disable] before asserting reset and [Self::off] afterwards.
pub struct Supplies {
    enabled: usize,
    settling: wait::Delay,
}
/// Vote order in the [Power] operations.
pub const ORDER: [Rail; 3] = [Rail::Vddi, Rail::Vci, Rail::Vddd];
impl Supplies {
    /// All three supplies off.
    pub const OFF: Self = Self {
        enabled: 0,
        settling: wait::Delay::new(),
    };
    /// Adopt firmware-enabled rails.
    pub const ON: Self = Self {
        enabled: 3,
        ..Self::OFF
    };
    /// Number of powered rails.
    pub const fn enabled(&self) -> usize {
        self.enabled
    }
    async fn set(
        &mut self,
        rails: &mut (impl Rails + ?Sized),
        h: &(impl Sleep + ?Sized),
        index: usize,
        on: bool,
    ) -> Result<()> {
        rails.set(ORDER[index], on).map_err(supply)?;
        self.enabled = index + usize::from(on);
        let hold = if on {
            WAITS[index].after_on
        } else {
            WAITS[index].after_off
        };
        self.settling.arm(h.now(), hold);
        self.settling.finish(h).await;
        Ok(())
    }
    /// Enable the interface and analog rails before panel prepare.
    pub async fn prepare(
        &mut self,
        rails: &mut (impl Rails + ?Sized),
        h: &(impl Sleep + ?Sized),
    ) -> Result<()> {
        if self.enabled != 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        self.settling.finish(h).await;
        self.set(rails, h, 0, true).await?;
        self.set(rails, h, 1, true).await
    }
    /// After reset and identification, before the DCS wake sequence.
    pub async fn post_enable(
        &mut self,
        rails: &mut (impl Rails + ?Sized),
        h: &(impl Sleep + ?Sized),
    ) -> Result<()> {
        if self.enabled != 2 {
            return Err(Error::Invalid(Invalid::State));
        }
        self.settling.finish(h).await;
        self.set(rails, h, 2, true).await
    }
    /// Drop VDDD after panel sleep, before asserting reset.
    pub async fn pre_disable(
        &mut self,
        rails: &mut (impl Rails + ?Sized),
        h: &(impl Sleep + ?Sized),
    ) -> Result<()> {
        self.settling.finish(h).await;
        if self.enabled == 3 {
            self.set(rails, h, 2, false).await?;
        }
        Ok(())
    }
    /// Unwind successful rail votes in reverse order after reset.
    pub async fn off(
        &mut self,
        rails: &mut (impl Rails + ?Sized),
        h: &(impl Sleep + ?Sized),
    ) -> Result<()> {
        self.settling.finish(h).await;
        while self.enabled != 0 {
            self.set(rails, h, self.enabled - 1, false).await?;
        }
        Ok(())
    }
}
