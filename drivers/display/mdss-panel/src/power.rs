//! Reset and supply order for MDSS panels with optional retained bias.
//!
//! linux: dsi_panel_pre_prepare, dsi_panel_prepare, dsi_panel_unprepare
//! and dsi_panel_power_off in techpack/display/msm/dsi/dsi_panel.c.
//! The caller quiesces touch activity before a shared reset, establishes
//! LP11 between the two preparation phases, and controls backlight,
//! pin multiplexing, sleep policy and the PHY. Only use retained power
//! if the touchscreen and display both permit it.

use crate::{Controller, Error, Fault, Invalid, Result};
use core::time::Duration;
use gpio::{Line, Output};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, wait::delay};
use regulator::{Level, sequence::Sequence};

/// Interval with reset asserted. The panel supplies its regular wake sequence.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub struct Delays {
    /// On a retained wake, before entering LP11.
    pub retained_reset: Duration,
    /// Before touch shutdown and removal of supplies.
    pub off_reset: Duration,
}

/// Power decision taken by the caller at unprepare.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Retention {
    /// Keep reset deasserted and all votes unchanged for touch wake.
    Keep,
    /// Assert reset and permit supply withdrawal.
    Off,
}

/// Reset and vote ownership during startup, shutdown and cancellation.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Every vote withdrawn.
    Off,
    /// During or after an interrupted startup or reset. Unprepare with off.
    Changing,
    /// Rails ready. Establish LP11 before preparing the panel.
    Powered,
    /// Normal operation after reset, or adopted firmware state.
    Active,
    /// The panel sleeps with reset released and all supplies active.
    Retained,
    /// Reset asserted. The caller can stop the host and release supplies.
    Reset,
    /// Withdrawal in progress or interrupted. Retry [Power::off].
    Stopping,
}
hw::staged! {
    State {
        Off=>Stopped,
        Changing=>Handoff,
        Powered=>Configured,
        Active=>Running,
        Retained=>Stopped,
        Reset=>Reset,
        Stopping=>Handoff,
    }
}

/// Owns the display's ordered requests and reset line.
pub struct Power<P, const N: usize> {
    line: Line<P>,
    delays: Delays,
    supplies: Sequence<N>,
    state: State,
}

fn supply(e: Kind) -> Error {
    match e {
        Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Power(k)),
    }
}

impl<P: Copy, const N: usize> Power<P, N> {
    /// Start off with a fresh sequence or adopt a fully powered display.
    /// An incomplete sequence must first be released via [Self::unprepare]
    /// with [Retention::Off] and then [Self::off].
    #[must_use]
    pub fn new(reset: Line<P>, delays: Delays, supplies: Sequence<N>) -> Self {
        let state = match supplies.held() {
            0 => State::Off,
            n if n == N && !supplies.pending() => State::Active,
            _ => State::Changing,
        };
        Self {
            line: reset,
            delays,
            supplies,
            state,
        }
    }

    /// Current electrical stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// Active votes, including a possibly interrupted request.
    #[must_use]
    pub const fn held(&self) -> usize {
        self.supplies.held()
    }

    async fn assert_reset<B: ?Sized, G: Output<B, Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        g: &mut G,
        b: &mut B,
        h: &H,
        hold: Duration,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.line
            .drive(g, b, h, true)
            .await
            .map_err(crate::error::gpio)?;
        delay(h, hold).await;
        Ok(())
    }

    /// Vote for supplies on cold start. A retained wake instead holds
    /// panel reset for the configured interval without duplicating votes.
    pub async fn pre_prepare<
        B: ?Sized,
        V: Level<B>,
        G: Output<B, Pin = P> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        votes: &mut [V; N],
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let retained = match self.state {
            State::Off => false,
            State::Retained => true,
            _ => return Err(Error::Invalid(Invalid::State)),
        };
        enter(h, &mut self.state, State::Changing);
        if retained {
            self.assert_reset(g, b, h, self.delays.retained_reset)
                .await?;
        } else {
            self.supplies.set(N, votes, b, h).await.map_err(supply)?;
        }
        enter(h, &mut self.state, State::Powered);
        Ok(())
    }

    /// Reset after LP11. Signal any shared touch worker only after success.
    pub async fn prepare<B: ?Sized, G: Output<B, Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        panel: &mut Controller<'_>,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state != State::Powered {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Changing);
        panel.reset_output(g, self.line, b, h).await?;
        enter(h, &mut self.state, State::Active);
        Ok(())
    }

    /// End a managed panel session. Quiesce the transport and shared
    /// consumers first. Complete outstanding command and reset intervals
    /// before asserting reset, even after cancellation. Use the same
    /// monotonic clock throughout the sequence. Retain only after sleep.
    pub async fn unprepare_panel<
        B: ?Sized,
        G: Output<B, Pin = P> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        panel: &mut Controller<'_>,
        retention: Retention,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if retention == Retention::Keep {
            if panel.state() != crate::State::Stopped {
                return Err(Error::Invalid(Invalid::State));
            }
        } else {
            panel.power_down(h, false);
        }
        panel.settle_power(h).await;
        self.unprepare(retention, g, b, h).await?;
        if retention == Retention::Off {
            panel.power_down(h, true);
        }
        Ok(())
    }
    /// Low-level power operation for an already settled panel. When
    /// recovering a [Controller] prefer [Self::unprepare_panel].
    /// After successful panel sleep the caller may retain the supply and
    /// reset state. For a shutdown, ESD recovery or interrupted operation,
    /// quiesce the consumers and use [Retention::Off]. This can also end
    /// retention without starting the display again.
    pub async fn unprepare<B: ?Sized, G: Output<B, Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        retention: Retention,
        g: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if retention == Retention::Keep {
            if !matches!(self.state, State::Active | State::Retained) {
                return Err(Error::Invalid(Invalid::State));
            }
            enter(h, &mut self.state, State::Retained);
        } else if !matches!(self.state, State::Off | State::Reset | State::Stopping) {
            enter(h, &mut self.state, State::Changing);
            self.assert_reset(g, b, h, self.delays.off_reset).await?;
            enter(h, &mut self.state, State::Reset);
        }
        Ok(())
    }

    /// After touch shutdown and host/PHY stop, release active requests in
    /// reverse order. Recover the transport and any interrupted providers
    /// before retrying a cancelled or failed withdrawal.
    pub async fn off<B: ?Sized, V: Level<B>, H: Sleep + Diag + ?Sized>(
        &mut self,
        votes: &mut [V; N],
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        match self.state {
            State::Off => return Ok(()),
            State::Reset | State::Stopping => {}
            _ => return Err(Error::Invalid(Invalid::State)),
        }
        enter(h, &mut self.state, State::Stopping);
        self.supplies.set(0, votes, b, h).await.map_err(supply)?;
        enter(h, &mut self.state, State::Off);
        Ok(())
    }
}
