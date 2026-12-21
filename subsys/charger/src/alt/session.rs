//! DisplayPort DFP_D mode owner.
//! linux: dp_altmode_work, dp_altmode_configure_vdm, dp_altmode_status_update.
use super::{
    Attention, CONFIGURE, Capability, Diag, Fault, Frame, Invalid, Mode, Phy, Pin, Result, Retries,
    STATUS_UPDATE, Sleep, Sop, Unsupported, Worker, vdm,
};
use crate::{Error, pd};
use hw::{Kind, lifecycle::enter};

/// Connector capabilities supplied by the owner after debouncing CC.
#[derive(Clone, Copy, Debug)]
pub struct Config<'a> {
    /// Local Discover Modes VDO for the DP source.
    pub source: Capability,
    /// Supported wiring in priority order. Omit assignments the local
    /// PHY, mux or cable cannot carry. The partner's multi-function
    /// preference is applied first within this set.
    pub preference: &'a [Pin],
    /// Discover and configure a DP Alt Mode endpoint on SOP'. Enable
    /// VCONN and cable reception first. A missing mode then fails closed.
    pub active_cable: bool,
    /// SVID and delayed BUSY retry limits for this session.
    pub retries: Retries,
}

/// Physical operation on the serialized connector worker. Operations
/// must be bounded and idempotent, including after a partial failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Stop any DP stream and isolate SBU and the high-speed lane mux.
    /// Leave unused pairs safe until a fresh mapping is acknowledged.
    Isolate,
    /// The peer and any cable have acknowledged the assignment. Route
    /// precisely these lanes and prepare AUX before returning success.
    Display(Pin),
    /// Return the connector to USB routing with SBU disconnected.
    Usb,
    /// Deliver HPD level and optional IRQ after the physical mapping is
    /// active. Stop display traffic on a falling edge.
    Hotplug {
        /// HPD level.
        high: bool,
        /// A pulse while asserted. Multiple pulses may arrive at one level.
        irq: bool,
    },
}
/// A route callback preserves transport removal separately from errors.
pub type Applied = core::result::Result<(), Kind>;

/// Managed DP Alt Mode lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Identity and modes known. No side effects on the connector.
    Discovered,
    /// A VDM or physical transition is incomplete. Recover with stop,
    /// or release after PD reset or detach if synchronization was lost.
    Changing,
    /// Mode entered, connector still routed to USB.
    Entered,
    /// A DP assignment is active. HPD may still be low.
    Active,
    /// Ownership returned or invalidated by disconnect.
    Closed,
}
hw::staged! {
    State {
        Discovered=>Attached,
        Changing=>Handoff,
        Entered=>Configured,
        Active=>Running,
        Closed=>Stopped,
    }
}

/// One attachment. Keep it on the same PD port from
/// [`Worker::discover_display`] through [`Worker::stop_display`] or
/// [`Worker::release_display`]. Do not interleave manual mode commands.
#[must_use]
pub struct Display<'a> {
    cfg: Config<'a>,
    epoch: u64,
    peer: Mode,
    plug: Option<Mode>,
    entered: u8,
    state: State,
    status: Option<Attention>,
    pin: Option<Pin>,
    hpd: bool,
}
impl Display<'_> {
    /// Current lifecycle, retained across a cancelled operation.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Negotiated mode on SOP.
    pub const fn partner(&self) -> Mode {
        self.peer
    }
    /// Negotiated mode on SOP', if any.
    pub const fn cable(&self) -> Option<Mode> {
        self.plug
    }
    /// Last partner Status Update or Attention.
    pub const fn status(&self) -> Option<Attention> {
        self.status
    }
    /// A confirmed mapping only while in the active state.
    pub const fn pin(&self) -> Option<Pin> {
        if matches!(self.state, State::Active) {
            self.pin
        } else {
            None
        }
    }
    /// HPD can only be acted upon after successful routing.
    pub const fn hpd(&self) -> bool {
        matches!(self.state, State::Active) && self.hpd
    }
    fn preferred(&self, multi: bool) -> Option<Pin> {
        let common =
            self.cfg.source.source_pins() & self.peer.pins() & self.plug.map_or(0x3c, Mode::pins);
        let preferred = if multi { 0x28 } else { 0x14 };
        let find = |mask: u8| {
            self.cfg
                .preference
                .iter()
                .copied()
                .find(|p| *p as u8 & mask != 0)
        };
        find(common & preferred).or_else(|| find(common))
    }
    fn can_update(&self) -> bool {
        matches!(self.state, State::Active | State::Entered)
    }
}

impl<B: ?Sized, P: Phy<B> + ?Sized, H: Sleep + Diag + ?Sized> Worker<'_, B, P, H> {
    fn mode_allowed(&self, cable: bool) -> Result<()> {
        if self.port.state() != pd::State::Ready || self.port.contract(self.now()).is_none() {
            return Err(Invalid::State.into());
        }
        if !self.port.roles().host || cable && !self.port.vconn() {
            return Err(Invalid::Role.into());
        }
        Ok(())
    }
    /// Discover partner and optional active cable on a contracted DFP.
    /// Select the first compatible pair of modes. An unsupported cable
    /// never falls back to a direct route implicitly.
    pub async fn discover_display<'a>(&mut self, cfg: Config<'a>) -> Result<Display<'a>> {
        self.mode_allowed(cfg.active_cable)?;
        if self.port.in_mode() {
            return Err(Invalid::State.into());
        }
        let allowed = cfg.source.source_pins();
        if !cfg.preference.iter().any(|p| *p as u8 & allowed != 0) {
            return Err(Invalid::Mode.into());
        }
        let peer = self.display_modes(Sop::Partner, cfg.retries).await?;
        let cable = if cfg.active_cable {
            Some(self.display_modes(Sop::Prime, cfg.retries).await?)
        } else {
            None
        };
        for &pin in cfg.preference {
            if pin as u8 & allowed == 0 {
                continue;
            }
            let Some(peer) = peer.supporting(pin) else {
                continue;
            };
            let plug = if let Some(c) = &cable {
                let Some(mode) = c.supporting(pin) else {
                    continue;
                };
                Some(mode)
            } else {
                None
            };
            return Ok(Display {
                cfg,
                epoch: self.port.epoch,
                peer,
                plug,
                entered: 0,
                state: State::Discovered,
                status: None,
                pin: None,
                hpd: false,
            });
        }
        Err(Unsupported::Mode.into())
    }

    async fn physical(
        &mut self,
        action: Action,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        match apply(self.phy, self.b, action).await {
            Ok(()) => Ok(()),
            Err(Kind::Gone) => Err(Error::Gone),
            Err(k) => Err(Fault::Route(k).into()),
        }
    }

    async fn level(
        &mut self,
        d: &mut Display<'_>,
        high: bool,
        irq: bool,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        if d.hpd != high || irq {
            // A cancelled high notification can already have started
            // display traffic. Keep the obligation to deliver low.
            d.hpd |= high;
            self.physical(Action::Hotplug { high, irq }, apply).await?;
            d.hpd = high;
        }
        Ok(())
    }
    async fn isolate(
        &mut self,
        d: &mut Display<'_>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        self.level(d, false, false, apply).await?;
        self.physical(Action::Isolate, apply).await?;
        d.pin = None;
        Ok(())
    }

    async fn change_display(
        &mut self,
        d: &mut Display<'_>,
        pin: Option<Pin>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        self.isolate(d, apply).await?;
        let value = pin.map_or(0, Pin::configure_sink);
        for mode in [d.plug, Some(d.peer)].into_iter().flatten() {
            self.display_command(mode, CONFIGURE, &[value], d.cfg.retries)
                .await?;
        }
        self.physical(pin.map_or(Action::Usb, Action::Display), apply)
            .await?;
        d.pin = pin;
        Ok(())
    }

    async fn update_display(
        &mut self,
        d: &mut Display<'_>,
        status: Attention,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        d.status = Some(status);
        if status.exit() {
            return self.stop_display(d, apply).await;
        }
        let target = if status.usb() || !status.sink() {
            None
        } else {
            Some(
                d.pin
                    .or_else(|| d.preferred(status.multifunction()))
                    .ok_or(Unsupported::Mode)?,
            )
        };
        if target != d.pin {
            self.change_display(d, target, apply).await?;
        }
        let state = if target.is_some() {
            self.level(d, status.hpd(), status.irq(), apply).await?;
            State::Active
        } else {
            State::Entered
        };
        self.mode_allowed(d.plug.is_some())?;
        enter(self.h, &mut d.state, state);
        Ok(())
    }
    async fn query_display(
        &mut self,
        d: &mut Display<'_>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        let status = self
            .display_command(d.peer, STATUS_UPDATE, &[1], d.cfg.retries)
            .await?;
        self.update_display(d, Attention(status.object(1).ok_or(Fault::Vendor)?), apply)
            .await
    }

    /// Enter the cable first, then the partner. Query the DP status and
    /// configure a connected sink. Initial HPD and IRQ are held until
    /// both peers and the physical mux acknowledge the assignment.
    pub async fn start_display(
        &mut self,
        d: &mut Display<'_>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        self.mode_allowed(d.plug.is_some())?;
        if self.port.in_mode() || d.epoch != self.port.epoch || d.state != State::Discovered {
            return Err(Invalid::State.into());
        }
        self.port.modal = Some(d.plug.is_some());
        enter(self.h, &mut d.state, State::Changing);
        for mode in [d.plug, Some(d.peer)].into_iter().flatten() {
            // An ambiguous Enter requires Exit or a reset even without ACK.
            let bit = mode.target.bit();
            d.entered |= bit;
            if let Err(e) = self
                .display_command(mode, vdm::ENTER, &[], d.cfg.retries)
                .await
            {
                if matches!(
                    e,
                    Error::Invalid(_) | Error::Device(Fault::Reject | Fault::Wait | Fault::Discard)
                ) {
                    d.entered &= !bit;
                }
                return Err(e);
            }
        }
        self.query_display(d, apply).await
    }
    fn active_mode(&self, d: &Display<'_>) -> Result<()> {
        if d.epoch != self.port.epoch || !self.port.in_mode() {
            return Err(Invalid::State.into());
        }
        self.mode_allowed(d.plug.is_some())
    }
    /// Request a fresh DP Status Update, for example after resume.
    pub async fn refresh_display(
        &mut self,
        d: &mut Display<'_>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        self.active_mode(d)?;
        if !d.can_update() {
            return Err(Invalid::State.into());
        }
        enter(self.h, &mut d.state, State::Changing);
        self.query_display(d, apply).await
    }

    /// Handle an Attention returned by [`Worker::poll`]. Forward each
    /// interrupt at a steady HPD level. Route back to USB on request or
    /// loss of the remote sink, retaining mode ownership until exit.
    pub async fn display_attention(
        &mut self,
        d: &mut Display<'_>,
        frame: &Frame,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        self.active_mode(d)?;
        if !d.can_update() {
            return Err(Invalid::State.into());
        }
        let status = d.peer.attention(frame)?;
        enter(self.h, &mut d.state, State::Changing);
        self.update_display(d, status, apply).await
    }

    /// Disconnect HPD, isolate the lanes, exit partner then cable and
    /// restore USB. A failed step leaves mode ownership in place. Drain
    /// unsolicited packets before retrying. After PD reset or detach use
    /// [`Self::release_display`] instead.
    pub async fn stop_display(
        &mut self,
        d: &mut Display<'_>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        if matches!(d.state, State::Closed | State::Discovered) {
            enter(self.h, &mut d.state, State::Closed);
            return Ok(());
        }
        self.active_mode(d)?;
        enter(self.h, &mut d.state, State::Changing);
        self.isolate(d, apply).await?;
        for mode in [Some(d.peer), d.plug].into_iter().flatten() {
            let bit = mode.target.bit();
            if d.entered & bit != 0 {
                self.display_command(mode, vdm::EXIT, &[], d.cfg.retries)
                    .await?;
                d.entered &= !bit;
            }
        }
        self.physical(Action::Usb, apply).await?;
        self.port.modal = None;
        enter(self.h, &mut d.state, State::Closed);
        Ok(())
    }

    /// After hard reset or physical detach, stop local traffic and
    /// leave the connector isolated. Complete this before reattaching.
    /// No PD traffic is sent on a lost connection.
    pub async fn release_display(
        &mut self,
        d: &mut Display<'_>,
        apply: &mut impl AsyncFnMut(&mut P, &mut B, Action) -> Applied,
    ) -> Result<()> {
        if d.state == State::Closed {
            return Ok(());
        }
        if self.port.in_mode() || self.port.epoch == d.epoch {
            return Err(Invalid::State.into());
        }
        enter(self.h, &mut d.state, State::Changing);
        self.isolate(d, apply).await?;
        d.entered = 0;
        enter(self.h, &mut d.state, State::Closed);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn assignments_intersect_every_participant() {
    const ORDER: [Pin; 4] = [Pin::C, Pin::D, Pin::E, Pin::F];
    let mode = |target| Mode {
        target,
        version: vdm::Version::V2,
        position: 1,
        capability: Capability(kani::any()),
    };
    let d = Display {
        cfg: Config {
            source: Capability(kani::any()),
            preference: &ORDER,
            active_cable: true,
            retries: Retries::LINUX,
        },
        epoch: 0,
        peer: mode(Sop::Partner),
        plug: Some(mode(Sop::Prime)),
        entered: 0,
        state: State::Discovered,
        status: None,
        pin: None,
        hpd: false,
    };
    let multi: bool = kani::any();
    let common = d.peer.pins() & d.plug.unwrap().pins() & d.cfg.source.source_pins();
    let pin = d.preferred(multi);
    assert_eq!(pin.is_some(), common != 0);
    if let Some(p) = pin {
        assert_ne!(common & p as u8, 0);
        let mask = if multi { 0x28 } else { 0x14 };
        assert!(common & mask == 0 || mask & p as u8 != 0);
    }
}
