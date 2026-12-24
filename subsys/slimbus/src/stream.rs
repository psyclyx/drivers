//! SLIMbus grouped channel state and recoverable connection sequences.
//!
//! linux: `drivers/slimbus/stream.c` slim_stream_prepare,
//! slim_stream_enable, slim_stream_disable and slim_stream_unprepare.
//! `drivers/slimbus/slimbus.c` slim_control_ch groups channel changes
//! across one reconfiguration.
use crate::{Flow, Framer, Invalid, Logical, Manager, Result, Schedule, adapter, schedule};
use hw::{Diag, Hal, lifecycle::enter};

/// Number of physical data ports per device.
pub const PORTS: u8 = 32;
/// Device port and direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port {
    /// Owner of the port.
    pub device: Logical,
    /// Physical port number, below [`PORTS`].
    pub number: u8,
    /// Device direction.
    pub flow: Flow,
}
/// Mapping between a port on one function and a data channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Physical port.
    pub port: u8,
    /// Channel number, allocated by the host.
    pub channel: u8,
}
/// Channel state change pending reconfiguration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Action {
    /// Enable sample transfer.
    Activate = 0,
    /// Keep the reservation but stop samples.
    Suspend = 1,
    /// Release the reservation.
    Remove = 2,
}
/// A single manager operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command<'a> {
    /// Associate a port with a channel.
    Connect {
        /// Physical port.
        port: Port,
        /// Channel number.
        channel: u8,
    },
    /// Disassociate a port.
    Disconnect {
        /// Physical port.
        port: Port,
    },
    /// Schedule a group with common channel properties.
    Define {
        /// Function that owns this reservation.
        owner: Logical,
        /// Unique channel numbers.
        channels: &'a [u8],
        /// Channel parameters.
        schedule: Schedule,
        /// Activate upon reconfiguration.
        activate: bool,
    },
    /// Stage an action on a group.
    Manage {
        /// Function that owns this reservation.
        owner: Logical,
        /// Unique channel numbers.
        channels: &'a [u8],
        /// Requested change.
        action: Action,
    },
    /// Reserve message bandwidth.
    Reserve {
        /// Function that owns the reservation.
        owner: Logical,
        /// Slots per superframe, or zero to release.
        slots: u16,
    },
    /// Commit staged changes together.
    Reconfigure {
        /// Function that requested the changes.
        owner: Logical,
    },
}
impl Command<'_> {
    /// Validate the common aspects of a request before any I/O.
    pub fn validate(self, framer: Framer) -> Result<()> {
        match self {
            Self::Connect { port, .. } | Self::Disconnect { port } if port.number >= PORTS => {
                Err(Invalid::Route.into())
            }
            Self::Define {
                schedule, channels, ..
            } => {
                check_channels(channels)?;
                if framer != schedule.framer() {
                    return Err(Invalid::Clock.into());
                }
                schedule.cost(channels.len())?;
                Ok(())
            }
            Self::Manage { channels, .. } => check_channels(channels),
            Self::Reserve { slots, .. } if slots > schedule::SLOTS => Err(Invalid::Capacity.into()),
            _ => Ok(()),
        }
    }
}
fn check_channels(channels: &[u8]) -> Result<()> {
    if channels.is_empty() || channels.len() > usize::from(PORTS) {
        return Err(Invalid::Count.into());
    }
    for (i, ch) in channels.iter().enumerate() {
        if channels[..i].contains(ch) {
            return Err(Invalid::Route.into());
        }
    }
    Ok(())
}

/// Some peripherals need the port disconnected before a fractional-rate
/// channel is removed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Disconnect {
    /// Disconnect before releasing bandwidth.
    First,
    /// Disconnect after releasing bandwidth.
    Last,
    /// Removing the channels disconnects their ports. A request on top of
    /// that leaves the ports of some peripherals shut until they are reset, so
    /// it is only made when a failed start may have left no channels.
    /// linux: btfm_slim_disable_ch.
    Implied,
}
/// Channel group ownership.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Validated without bus activity.
    New,
    /// Connections or scheduling in progress.
    Starting,
    /// A prefix of the route list is connected. No definition has been staged.
    Connected,
    /// Channels active.
    Active,
    /// Suspending or activating.
    Changing,
    /// Channels remain scheduled.
    Paused,
    /// Releasing connections or reservations.
    Stopping,
    /// No outstanding ownership.
    Stopped,
    /// Stop before reusing the stream.
    Failed,
}
hw::staged! {
    State{New=>Attached,Starting=>Handoff,Connected=>Configured,Active=>Running,Changing=>Handoff,Paused=>Configured,Stopping=>Handoff,Stopped=>Stopped,Failed=>Failed,}
}

/// Group with at most `N` routes. No drop-time bus accesses.
/// The host must exclusively own the specified ports and channel
/// reservations until [`Self::stop`] succeeds or the bus has reset.
#[derive(Debug)]
pub struct Stream<const N: usize> {
    owner: Logical,
    schedule: Schedule,
    disconnect: Disconnect,
    ports: [u8; N],
    channels: [u8; N],
    count: u8,
    claimed: u8,
    defined: bool,
    /// The definition is known to have taken effect.
    committed: bool,
    state: State,
}
impl<const N: usize> Stream<N> {
    /// Validate a group and copy its routing table.
    pub fn new(
        owner: Logical,
        schedule: Schedule,
        routes: &[Route],
        disconnect: Disconnect,
    ) -> Result<Self> {
        if routes.len() > N || routes.len() > usize::from(PORTS) {
            return Err(Invalid::Count.into());
        }
        schedule.cost(routes.len())?;
        let mut ports = [0; N];
        let mut channels = [0; N];
        for (i, route) in routes.iter().enumerate() {
            if route.port >= PORTS
                || ports[..i].contains(&route.port)
                || channels[..i].contains(&route.channel)
            {
                return Err(Invalid::Route.into());
            }
            ports[i] = route.port;
            channels[i] = route.channel;
        }
        Ok(Self {
            owner,
            schedule,
            disconnect,
            ports,
            channels,
            count: routes.len() as u8,
            claimed: 0,
            defined: false,
            committed: false,
            state: State::New,
        })
    }
    /// Current phase. A transition left in progress by cancellation
    /// needs a stop after the caller recovers the transport.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Logical address that owns these ports.
    #[must_use]
    pub const fn owner(&self) -> Logical {
        self.owner
    }
    /// Active route count and ordering are preserved.
    #[must_use]
    pub fn channels(&self) -> &[u8] {
        &self.channels[..usize::from(self.count)]
    }
    /// Requirements for one channel.
    #[must_use]
    pub const fn schedule(&self) -> Schedule {
        self.schedule
    }
    fn port(&self, i: u8) -> Port {
        Port {
            device: self.owner,
            number: self.ports[usize::from(i)],
            flow: self.schedule.flow(),
        }
    }

    /// Connect each port then define and activate the group atomically.
    pub async fn start<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        for _ in 0..self.count {
            self.connect_next(m, h).await?;
        }
        self.activate(m, h).await
    }
    /// Connect just the next route in list order. Use this to interleave
    /// device-specific setup and one port association at a time. After
    /// connecting every port call [`Self::activate`].
    pub async fn connect_next<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped | State::Connected)
            || self.claimed >= self.count
        {
            return Err(Invalid::State.into());
        }
        if m.framer() != self.schedule.framer() {
            return Err(Invalid::Clock.into());
        }
        let i = self.claimed;
        enter(h, &mut self.state, State::Starting);
        // A lost response may follow a completed operation.
        self.claimed += 1;
        let command = Command::Connect {
            port: self.port(i),
            channel: self.channels[usize::from(i)],
        };
        let result = m.command(h, command).await.map_err(adapter);
        self.finish(h, State::Connected, result)
    }
    /// Define and activate an already connected group in one transaction.
    pub async fn activate<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Connected || self.claimed != self.count {
            return Err(Invalid::State.into());
        }
        if m.framer() != self.schedule.framer() {
            return Err(Invalid::Clock.into());
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.activate_inner(m, h).await;
        self.finish(h, State::Active, result)
    }
    async fn activate_inner<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        self.defined = true;
        m.command(
            h,
            Command::Define {
                owner: self.owner,
                channels: self.channels(),
                schedule: self.schedule,
                activate: true,
            },
        )
        .await
        .map_err(adapter)?;
        self.commit(m, h).await?;
        self.committed = true;
        Ok(())
    }
    async fn commit<M: Manager + ?Sized, H: Hal + ?Sized>(&self, m: &mut M, h: &H) -> Result<()> {
        m.command(h, Command::Reconfigure { owner: self.owner })
            .await
            .map_err(adapter)
    }
    async fn manage<M: Manager + ?Sized, H: Hal + ?Sized>(
        &self,
        m: &mut M,
        h: &H,
        action: Action,
    ) -> Result<()> {
        m.command(
            h,
            Command::Manage {
                owner: self.owner,
                channels: self.channels(),
                action,
            },
        )
        .await
        .map_err(adapter)?;
        self.commit(m, h).await
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), ok: State, result: Result<()>) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { ok } else { State::Failed },
        );
        result
    }
    /// Stop samples while preserving the reservation.
    pub async fn pause<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Active {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        let result = self.manage(m, h, Action::Suspend).await;
        self.finish(h, State::Paused, result)
    }
    /// Activate a paused group.
    pub async fn resume<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Paused {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        let result = self.manage(m, h, Action::Activate).await;
        self.finish(h, State::Active, result)
    }
    /// Disconnect and remove all possibly published channels. Retry after
    /// a transport failure or cancellation. A manager that rejects repeated
    /// releases after a lost reply may require external reset.
    pub async fn stop<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = self.stop_inner(m, h).await;
        self.finish(h, State::Stopped, result)
    }
    async fn stop_inner<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        if self.disconnect == Disconnect::First {
            self.disconnect_all(m, h).await?;
        }
        if self.defined {
            self.manage(m, h, Action::Remove).await?;
            self.defined = false;
            let committed = core::mem::take(&mut self.committed);
            if self.disconnect == Disconnect::Implied && committed {
                self.claimed = 0;
            }
        }
        self.disconnect_all(m, h).await
    }
    async fn disconnect_all<M: Manager + ?Sized, H: Hal + ?Sized>(
        &mut self,
        m: &mut M,
        h: &H,
    ) -> Result<()> {
        while self.claimed != 0 {
            let port = self.port(self.claimed - 1);
            m.command(h, Command::Disconnect { port })
                .await
                .map_err(adapter)?;
            self.claimed -= 1;
        }
        Ok(())
    }
    /// Forget ownership after an external bus reset removed all channels
    /// and connections. Rebuild the group if re-enumeration changed its
    /// logical address or framer.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.claimed = 0;
        self.defined = false;
        self.committed = false;
        enter(h, &mut self.state, State::Stopped);
    }
}
