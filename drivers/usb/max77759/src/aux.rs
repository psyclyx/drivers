//! Sideband switching for negotiated DisplayPort modes.
//!
//! Isolate the lanes and stop AUX traffic before changing the route.
//! Use one mux for each port. Keep the GPIO, rail vote and TCPCI owner
//! exclusive during each transition and do not use [`Controller::sbu`]
//! or the contaminant detector independently while connected.
//!
//! linux: tcpci_max77759.c, dp_notification_work_item.
use crate::{
    Controller, Detected, Fault, Invalid, Orientation, Result, Sbu,
    charging::{Attachment, path},
    regs::{TCPC_CTRL, VENDOR_SBUSW_CTRL},
};
use core::convert::Infallible;
use gpio::{Line, Output};
use hw::{Diag, Sleep, error::BusError, lifecycle::enter};
use i2c::I2c;
use regulator::Level;

/// External resources in addition to the internal switch.
#[derive(Debug, Clone, Copy)]
pub struct Config<P> {
    /// Optional logical enable for an external switch.
    pub enable: Option<Line<P>>,
    /// Optional polarity output. True selects CC2.
    pub select: Option<Line<P>>,
    /// Nonzero minimum regulator level to sustain the AUX pull-ups.
    pub level: u16,
}

impl Config<Infallible> {
    /// No external GPIOs. Supply `&mut ()` as the output provider.
    pub const fn internal(level: u16) -> Self {
        Self {
            enable: None,
            select: None,
            level,
        }
    }
}

/// Confirmed route or outstanding reconciliation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Internal switch not yet verified.
    Unknown,
    /// A partial transition requires a fresh isolation.
    Changing,
    /// Switches disconnected and voltage vote withdrawn.
    Isolated,
    /// Connected to the AUX pins for this orientation.
    Active(Orientation),
}
hw::staged! {
    State {
        Unknown => Attached,
        Changing => Handoff,
        Isolated => Stopped,
        Active => Running,
    }
}

/// One SBU path, with durable state across rebinding and cancellation.
pub struct Mux<P> {
    cfg: Config<P>,
    state: State,
}
impl<P: Copy + Eq> Mux<P> {
    /// Validate the resource selectors. Call [`Binding::isolate`] before
    /// the first enable, on every config change and after controller reset.
    pub fn new(cfg: Config<P>) -> Result<Self> {
        if cfg.level == 0
            || matches!((cfg.enable, cfg.select), (Some(a), Some(b)) if a.pin == b.pin)
        {
            return Err(Invalid::Aux.into());
        }
        Ok(Self {
            cfg,
            state: State::Unknown,
        })
    }
    /// Last confirmed operation.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Borrow GPIOs on the TCPCI bus and the AUX supply on its own
    /// transport. Use [`regulator::FixedLevel`] and `&mut ()` for an
    /// externally guaranteed supply. Use a [`regulator::Manager`] port
    /// when USB or another client shares the supply.
    pub fn bind<'a, G: ?Sized, V: ?Sized, R: ?Sized>(
        &'a mut self,
        pins: &'a mut G,
        supply: &'a mut V,
        power: &'a mut R,
    ) -> Binding<'a, P, G, V, R> {
        Binding {
            mux: self,
            pins,
            supply,
            power,
        }
    }
}

/// Temporary access to the state and the resources used by one mux.
pub struct Binding<'a, P, G: ?Sized, V: ?Sized, R: ?Sized> {
    mux: &'a mut Mux<P>,
    pins: &'a mut G,
    supply: &'a mut V,
    power: &'a mut R,
}

impl Controller {
    async fn checked_sbu<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        route: Sbu,
    ) -> Result<()> {
        self.sbu(b, h, route).await?;
        let actual = self.read(b, h, VENDOR_SBUSW_CTRL).await?;
        if actual != route.bits(self.detected().is_some_and(Detected::max77779)) {
            return Err(Fault::Sbu(actual).into());
        }
        Ok(())
    }
    async fn attached<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        line: Orientation,
    ) -> Result<()> {
        let status = self.status(b, h).await?;
        if matches!(status.attachment(), Attachment::RemoteSink(l,_) | Attachment::RemoteSource(l,_) if l==line)
            && self.read(b, h, TCPC_CTRL).await? & 1 == u8::from(line == Orientation::Cc2)
        {
            return Ok(());
        }
        Err(Invalid::Orientation.into())
    }
}

impl<P: Copy, G: ?Sized, V: Level<R> + ?Sized, R: ?Sized> Binding<'_, P, G, V, R> {
    /// Connect after DP Configure has succeeded. Check the CC state again
    /// after the supply and external mux settle. Start AUX only on success.
    pub async fn enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller,
        b: &mut B,
        h: &H,
        line: Orientation,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        if self.mux.state != State::Isolated {
            return Err(Invalid::State.into());
        }
        c.idle()?;
        c.attached(b, h, line).await?;
        let cfg = self.mux.cfg;
        enter(h, &mut self.mux.state, State::Changing);
        self.supply
            .level(self.power, h, cfg.level)
            .await
            .map_err(path)?;
        if let Some(select) = cfg.select {
            select
                .drive(self.pins, b, h, line == Orientation::Cc2)
                .await
                .map_err(path)?;
        }
        if let Some(enable) = cfg.enable {
            enable.drive(self.pins, b, h, true).await.map_err(path)?;
        }
        c.attached(b, h, line).await?;
        c.checked_sbu(b, h, Sbu::DisplayPort(line)).await?;
        enter(h, &mut self.mux.state, State::Active(line));
        Ok(())
    }

    /// Disconnect the internal switch before dropping external controls.
    /// Retry after a failed or cancelled transition. First recover any
    /// interrupted supply transaction with the same regulator manager.
    pub async fn isolate<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        enter(h, &mut self.mux.state, State::Changing);
        c.checked_sbu(b, h, Sbu::Open).await?;
        self.withdraw(b, h).await?;
        enter(h, &mut self.mux.state, State::Isolated);
        Ok(())
    }

    /// Release only external resources after the host has confirmed the
    /// TCPC is reset, removed or powered down. Isolate again before use.
    pub async fn release_removed<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        enter(h, &mut self.mux.state, State::Changing);
        self.withdraw(b, h).await?;
        enter(h, &mut self.mux.state, State::Unknown);
        Ok(())
    }

    async fn withdraw<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G: Output<B, Pin = P>,
        G::Error: BusError,
    {
        let cfg = self.mux.cfg;
        if let Some(enable) = cfg.enable {
            enable.drive(self.pins, b, h, false).await.map_err(path)?;
        }
        if let Some(select) = cfg.select {
            select.drive(self.pins, b, h, false).await.map_err(path)?;
        }
        self.supply.level(self.power, h, 0).await.map_err(path)
    }
}
