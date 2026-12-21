//! Ordered requests over a shared regulator and GPIO bus.
//!
//! linux: gs_panel.c _gs_panel_set_power, gs_panel_reset_helper,
//! gs_panel_set_vddd_voltage and drm_bridge_funcs.c. The VDDD vote
//! follows the panel reset and first identity reads. It precedes the
//! display-on command sequence. Withdrawal precedes reset assertion.

use super::{steps, supply};
use crate::{Controller, Error, Fault, Invalid, Result};
use gpio::{Line, Output};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter};
use regulator::{Level, sequence::Sequence};

const BAD: Error = Error::Invalid(Invalid::State);

/// Configured logical pins. The caller handles muxing and initial levels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins<P> {
    /// Assert when true, normally active low.
    pub reset: Line<P>,
    /// Select normal voltage when true, ambient voltage when false.
    /// Omit for a fixed or externally managed voltage.
    pub normal: Option<Line<P>>,
}

/// Supply state, independently of DSI and scanout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// All requests withdrawn.
    Off,
    /// An interrupted transition requires shutdown before reuse.
    Changing,
    /// Interface and analog supplies on.
    Powered,
    /// Reset sequence complete. First identification can run.
    Prepared,
    /// Digital supply also on, normal voltage.
    Active,
    /// Digital supply also on, ambient voltage.
    Ambient,
}
hw::staged! {
    State {
        Off=>Stopped,
        Changing=>Handoff,
        Powered=>Configured,
        Prepared=>Configured,
        Active=>Running,
        Ambient=>Running,
    }
}

/// A power session for three level providers in [super::ORDER].
/// A single bus can serve all the regulator ports and GPIO outputs.
pub struct Power<P> {
    pins: Pins<P>,
    supplies: Sequence<3>,
    state: State,
}

pub(crate) fn gpio(e: impl BusError) -> Error {
    if e.bus_kind() == Kind::Gone {
        Error::Gone
    } else {
        Error::Device(Fault::Gpio)
    }
}

impl<P: Copy> Power<P> {
    /// Start off. Supply nonzero active levels in [super::ORDER].
    pub fn new(pins: Pins<P>, levels: [u16; 3]) -> Result<Self> {
        let supplies = Sequence::new(steps(levels)).map_err(|_| Error::Invalid(Invalid::Supply))?;
        Ok(Self {
            pins,
            supplies,
            state: State::Off,
        })
    }
    /// Adopt three settled votes on an already running display.
    /// The caller first reconciles each provider and pin.
    pub fn adopt(pins: Pins<P>, levels: [u16; 3], ambient: bool) -> Result<Self> {
        let supplies =
            Sequence::adopt(steps(levels)).map_err(|_| Error::Invalid(Invalid::Supply))?;
        Ok(Self {
            pins,
            supplies,
            state: if ambient {
                State::Ambient
            } else {
                State::Active
            },
        })
    }
    /// Electrical stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active votes including an interrupted transition.
    pub const fn held(&self) -> usize {
        self.supplies.held()
    }

    async fn voltage<B: ?Sized, G: Output<B, Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        ambient: bool,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if let Some(normal) = self.pins.normal {
            normal.drive(g, b, h, !ambient).await.map_err(gpio)?;
        }
        Ok(())
    }

    /// Select normal voltage and raise VDDI and VCI in order.
    pub async fn prepare<
        B: ?Sized,
        V: Level<B>,
        G: Output<B, Pin = P> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        votes: &mut [V; 3],
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state != State::Off {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Changing);
        self.voltage(false, g, b, h).await?;
        self.supplies.set(2, votes, b, h).await.map_err(supply)?;
        enter(h, &mut self.state, State::Powered);
        Ok(())
    }

    /// Perform the panel reset with the DSI host ready.
    pub async fn reset<B: ?Sized, G: Output<B, Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        panel: &mut Controller,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state != State::Powered {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Changing);
        panel.reset_output(g, self.pins.reset, b, h).await?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }

    /// Vote VDDD after [Controller::identify], before [Controller::enable].
    /// A caller with a known revision can omit the identification read.
    pub async fn post_enable<B: ?Sized, V: Level<B>, H: Sleep + Diag + ?Sized>(
        &mut self,
        votes: &mut [V; 3],
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Prepared {
            return Err(BAD);
        }
        enter(h, &mut self.state, State::Changing);
        self.supplies.set(3, votes, b, h).await.map_err(supply)?;
        enter(h, &mut self.state, State::Active);
        Ok(())
    }

    /// Select the lower voltage after entering low-power scan. Restore the
    /// normal voltage before leaving it. Skip on a retained blank.
    pub async fn ambient<B: ?Sized, G: Output<B, Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        on: bool,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Active | State::Ambient) {
            return Err(BAD);
        }
        let target = if on { State::Ambient } else { State::Active };
        if self.state != target {
            enter(h, &mut self.state, State::Changing);
            self.voltage(on, g, b, h).await?;
            enter(h, &mut self.state, target);
        }
        Ok(())
    }

    /// After panel sleep or a failed operation with the transport stopped,
    /// withdraw VDDD, assert reset, then release VCI and VDDI. This is also
    /// the recovery operation after cancellation. Restore the underlying bus
    /// and reconcile interrupted providers before retrying.
    pub async fn off<
        B: ?Sized,
        V: Level<B>,
        G: Output<B, Pin = P> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        panel: &mut Controller,
        votes: &mut [V; 3],
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state == State::Off {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        panel.power_down(h, false);
        panel.settle_power(h).await;
        if self.held() == 3 {
            self.supplies.set(2, votes, b, h).await.map_err(supply)?;
        }
        self.pins.reset.drive(g, b, h, true).await.map_err(gpio)?;
        self.supplies.set(0, votes, b, h).await.map_err(supply)?;
        panel.power_down(h, true);
        enter(h, &mut self.state, State::Off);
        Ok(())
    }
}
