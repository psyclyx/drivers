//! Coupled mono AUX PCM ports and LPASS clocks.
//!
//! The first user starts *both* ports. A second user in the opposite
//! direction must agree on the full bus format. Closing the last user
//! stops both ports before releasing their two votes. Keep one
//! controller for each physical pair and coordinate pin ownership with
//! other modes sharing the same serial hardware.
//!
//! linux: msm-dai-q6-v2.c msm_dai_q6_auxpcm_hw_params,
//! msm_dai_q6_auxpcm_prepare and msm_dai_q6_auxpcm_shutdown.
use crate::{
    Client, DeviceState, Error, FrontEnd, Invalid, Result,
    error::{BUSY, ENDPOINT, PEER, STATE, request},
    serial::BitClocks,
};
use hw::{Diag, Sleep, lifecycle};
use ipc::Packet;
use q6::{
    Direction, Layout,
    afe::{self, Aux, Media, Pcm},
};
use serial_audio::{Endpoint, Frame, Idle, Sync, Timing};

/// Bit clock request protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// V2 clock set with the interface's internal bit clock ID.
    Internal,
    /// V2 gate of the external bit clock ID, frequency zero.
    External,
    /// V1 internal bit clock parameter on each port.
    Legacy,
}

/// Shared 16-bit mono DAI setup for both directions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    media: Media,
    pcm: Pcm,
    source: Source,
    slots: u8,
}
impl Plan {
    /// Validate a hardware profile for 8 kHz or 16 kHz mono transport.
    /// Use a one-based slot, with the three unused entries set to zero.
    pub fn new(rate: u32, pcm: Pcm, source: Source) -> Result<Self> {
        let media = pcm.linux(rate).map_err(request)?;
        let slots = (pcm.frame_bits().map_err(request)? / 16) as u8;
        Ok(Self {
            media,
            pcm,
            source,
            slots,
        })
    }
    /// Q6 PCM parameters.
    pub const fn pcm(self) -> Pcm {
        self.pcm
    }
    /// Mono media at the selected sample rate.
    pub const fn media(self) -> Media {
        self.media
    }
    /// Clock ownership and command type.
    pub const fn source(self) -> Source {
        self.source
    }
    /// Wire bit rate, including idle slots, for either clock direction.
    pub const fn bclk(self) -> u32 {
        self.media.rate * self.slots as u32 * 16
    }
    /// Pin-level contract for ports with a common bit and frame clock
    /// provider. Supply the hardware's sync polarity and data phase.
    /// The invoker configures the actual pad and external device timing.
    pub fn endpoint(self, timing: Timing) -> Result<Endpoint> {
        let sync = if self.pcm.aux { Sync::Long } else { Sync::Bit };
        if timing.sync != sync {
            return Err(ENDPOINT);
        }
        if self.pcm.internal == (self.source == Source::External) {
            return Err(Error::Invalid(Invalid::Clock));
        }
        let frame = Frame::new(timing, self.media.rate, self.slots, 16).map_err(|_| ENDPOINT)?;
        let bit = frame
            .add(0, (self.pcm.slots[0] - 1) as u8)
            .map_err(|_| ENDPOINT)?;
        Ok(Endpoint {
            frame,
            provider: self.pcm.internal,
            tx: bit,
            rx: bit,
            idle: if self.pcm.drive {
                Idle::Release
            } else {
                Idle::Drive
            },
        })
    }
    fn clocks(self, pair: Aux) -> BitClocks {
        let hz = if self.source == Source::External {
            0
        } else {
            self.bclk()
        };
        BitClocks::auxiliary(pair, hz, self.source == Source::Legacy)
    }
    fn config(self, port: afe::Port, layout: Layout) -> afe::Config<'static> {
        afe::Config::linux(port, layout, self.media, afe::Interface::Aux(self.pcm))
    }
}

/// Physical pair lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No user or clock lease.
    Idle,
    /// First user requested, both ports must start.
    Opening,
    /// Both ports active for one or two users.
    Running,
    /// Winding down the final user.
    Closing,
    /// Both ports and votes released.
    Stopped,
}
hw::staged! {
    State {
        Idle => Attached,
        Opening => Configured,
        Running => Running,
        Closing => Running,
        Stopped => Stopped,
    }
}
const fn bit(direction: Direction) -> u8 {
    match direction {
        Direction::Playback => 1,
        Direction::Capture => 2,
    }
}
struct Active {
    plan: Plan,
    clocks: BitClocks,
    users: u8,
    generation: u64,
}
/// Ownership of an auxiliary PCM block.
#[must_use]
pub struct Controller {
    pair: Aux,
    rx: FrontEnd,
    tx: FrontEnd,
    active: Option<Active>,
    state: State,
}
impl Controller {
    /// Attach the physical AFE pair without issuing requests.
    pub const fn new(pair: Aux) -> Self {
        Self {
            pair,
            rx: FrontEnd::new(pair.port(Direction::Playback)),
            tx: FrontEnd::new(pair.port(Direction::Capture)),
            active: None,
            state: State::Idle,
        }
    }
    /// AFE interface and shared hardware identifier.
    pub const fn pair(&self) -> Aux {
        self.pair
    }
    /// Lifecycle stage, including a partially completed operation.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active or pending hardware profile.
    pub fn plan(&self) -> Option<Plan> {
        self.active.as_ref().map(|a| a.plan)
    }
    /// Observe either physical port, including during recovery.
    pub const fn device(&self, direction: Direction) -> &FrontEnd {
        match direction {
            Direction::Playback => &self.rx,
            Direction::Capture => &self.tx,
        }
    }
    /// Is the specified logical user active or awaiting completion?
    pub fn held(&self, direction: Direction) -> bool {
        self.active
            .as_ref()
            .is_some_and(|a| a.users & bit(direction) != 0)
    }
    /// Acknowledged clock votes. See [`BitClocks::held`].
    pub fn clocks(&self) -> u8 {
        self.active.as_ref().map_or(0, |a| a.clocks.held())
    }

    /// Start the first user or join the opposite direction. On a
    /// confirmed rejection, retry with the same arguments or call
    /// [`Self::stop`] for the pending user. Until both ports are running
    /// a second direction cannot join.
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        direction: Direction,
        plan: Plan,
    ) -> Result<()> {
        c.running()?;
        let who = bit(direction);
        if let Some(a) = &mut self.active {
            c.belongs(a.generation)?;
            if a.plan != plan || self.state == State::Closing {
                return Err(BUSY);
            }
            if self.state == State::Running {
                if a.users & who != 0 {
                    return Err(BUSY);
                }
                a.users |= who;
                return Ok(());
            }
            if a.users != who {
                return Err(BUSY);
            }
        } else {
            for port in [self.rx.port(), self.tx.port()] {
                c.validate(&plan.config(port, c.config().layout))?;
            }
            self.active = Some(Active {
                plan,
                clocks: plan.clocks(self.pair),
                users: who,
                generation: c.generation(),
            });
            lifecycle::enter(h, &mut self.state, State::Opening);
        }
        let active = self.active.as_mut().ok_or(STATE)?;
        active.clocks.set(h, c, true).await?;
        for port in [&mut self.rx, &mut self.tx] {
            if port.state() == DeviceState::Running {
                continue;
            }
            if port.state() != DeviceState::Configured {
                let cfg = plan.config(port.port(), c.config().layout);
                port.configure(h, c, cfg).await?;
            }
            port.start(h, c).await?;
        }
        lifecycle::enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Remove one user. The last departure releases RX and TX and
    /// subsequently their clock votes. Rejection preserves the prefix
    /// of successful releases. Call again with the same direction.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        direction: Direction,
    ) -> Result<()> {
        let active = self.active.as_mut().ok_or(STATE)?;
        c.belongs(active.generation)?;
        let who = bit(direction);
        if active.users & who == 0 {
            return Err(STATE);
        }
        if active.users != who {
            active.users &= !who;
            return Ok(());
        }
        lifecycle::enter(h, &mut self.state, State::Closing);
        for port in [&mut self.rx, &mut self.tx] {
            match port.state() {
                DeviceState::Running => port.stop(h, c).await?,
                DeviceState::Configured => port.discard(h),
                _ => (),
            }
        }
        active.clocks.set(h, c, false).await?;
        self.active = None;
        lifecycle::enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Invalidate both users and port leases after DSP reset.
    pub fn after_reset<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &crate::Controller<'_>,
    ) -> Result<()> {
        if self
            .active
            .as_ref()
            .is_some_and(|a| a.generation == c.generation())
        {
            return Err(PEER);
        }
        self.active = None;
        self.rx.discard(h);
        self.tx.discard(h);
        lifecycle::enter(h, &mut self.state, State::Idle);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(6)]
fn pin_clock_and_slot() {
    let pcm = Pcm {
        aux: false,
        internal: true,
        frame: kani::any(),
        quantization: kani::any(),
        drive: kani::any(),
        slots: [kani::any(), 0, 0, 0],
    };
    let rate: u32 = kani::any();
    if let Ok(plan) = Plan::new(rate, pcm, Source::Internal) {
        let pin = plan.endpoint(Timing::DSP_A).unwrap();
        assert_eq!(plan.bclk(), pin.frame.bclk());
        assert_eq!(pin.tx, pin.rx);
        assert_eq!(pin.tx.count_ones(), 1);
        assert_eq!(pin.tx & !pin.frame.mask(), 0);
    }
}
