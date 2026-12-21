//! Clock votes with one caller-owned lease across both directions.
//! linux: q6afe.c afe_set_lpass_clock{,_v2}, msm-dai-q6-v2.c
//! msm_dai_q6_auxpcm_set_clk and qcs405.c msm_spdif_set_clk.
use crate::{
    Client, Controller, Error, Invalid, Result,
    error::{PEER, request},
};
use hw::{Diag, Sleep};
use ipc::Packet;
use q6::{
    Direction, Layout,
    afe::{self, Clock, ClockSet, Extra, Options},
};

#[derive(Clone, Copy)]
enum Vote {
    Service(Clock),
    Port(afe::Port, u32),
}
impl Vote {
    fn legacy(port: afe::Port, hz: u32, layout: Layout, on: bool) -> Options<'static> {
        Options {
            port,
            layout,
            value: Extra::SerialClock(if on { hz } else { 0 }, 0, 1, 0, 1),
        }
    }
    fn check<P: Packet + ?Sized>(self, c: &mut Client<'_, '_, P>, on: bool) -> Result<()> {
        let layout = c.config().layout;
        match self {
            Self::Service(clock) => c.validate(&ClockSet {
                layout,
                clock,
                enable: on,
            })?,
            Self::Port(port, hz) => c.validate(&Self::legacy(port, hz, layout, on))?,
        };
        Ok(())
    }
    async fn send<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        on: bool,
    ) -> Result<()> {
        match self {
            Self::Service(clock) => c.rate(h, clock, on).await,
            Self::Port(port, hz) => {
                let cmd = Self::legacy(port, hz, c.config().layout, on);
                c.command(h, &cmd).await?;
                Ok(())
            }
        }
    }
}

/// Persistent LPASS bit clock votes. Use one instance per physical
/// interface. Share the same instance between playback and capture.
/// The caller arbitrates pins and aliases with other clock consumers.
#[must_use]
pub struct BitClocks {
    votes: [Option<Vote>; 2],
    held: u8,
    generation: u64,
}
impl BitClocks {
    const fn from_votes(first: Vote, second: Option<Vote>) -> Self {
        Self {
            votes: [Some(first), second],
            held: 0,
            generation: 0,
        }
    }
    /// One service vote. Supply a serial plan's clock or a configured
    /// external divider for this interface.
    pub const fn new(clock: Clock) -> Self {
        Self::from_votes(Vote::Service(clock), None)
    }
    /// Derive the LPASS bit clock ID from the serial port. As in
    /// holi.c, retain the pin frequency for an external MI2S source.
    pub fn serial(port: afe::Port, plan: &super::Plan) -> Result<Self> {
        let _ = plan.config(port, Layout::Legacy)?;
        let id = port
            .serial_clock(!plan.provider)
            .ok_or(Error::Invalid(Invalid::Clock))?;
        let rate = plan.clock(id);
        Ok(Self::new(rate))
    }
    /// Capture needs a caller-supplied input core frequency. Playback
    /// uses the stream clock for both the core and output NPL clock.
    pub fn spdif(setup: &afe::spdif::Setup<'_>, receiver_hz: Option<u32>) -> Result<Self> {
        let (core, npl) = setup.clocks(receiver_hz).map_err(request)?;
        Ok(Self::from_votes(
            Vote::Service(core),
            npl.map(Vote::Service),
        ))
    }
    pub(crate) const fn auxiliary(pair: afe::Aux, hz: u32, legacy: bool) -> Self {
        if legacy {
            Self::from_votes(
                Vote::Port(pair.port(Direction::Playback), hz),
                Some(Vote::Port(pair.port(Direction::Capture), hz)),
            )
        } else {
            let rate = Vote::Service(Clock::internal(pair.clock_id(hz == 0), hz));
            // Both PCM ports vote, including with the shared service ID.
            Self::from_votes(rate, Some(rate))
        }
    }
    /// Bit 0 marks the main or RX vote. Bit 1 marks the second or TX vote.
    pub const fn held(&self) -> u8 {
        self.held
    }
    /// Enable the complete set, or release it after the ports stop.
    /// A confirmed rejection retains the successful prefix. Call again
    /// to continue or pass false to release a partially acquired set.
    pub async fn set<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        on: bool,
    ) -> Result<()> {
        c.running()?;
        if self.generation != 0 {
            c.belongs(self.generation)?;
        }
        for (i, vote) in self.votes.iter().flatten().enumerate() {
            if (self.held & (1 << i) != 0) != on {
                vote.check(c, on)?;
            }
        }
        for (i, vote) in self.votes.iter().flatten().enumerate() {
            let bit = 1 << i;
            if (self.held & bit != 0) == on {
                continue;
            }
            if on {
                c.available()?;
            }
            vote.send(h, c, on).await?;
            if on {
                self.generation = c.claim();
                self.held |= bit;
            } else {
                c.release()?;
                self.held &= !bit;
            }
        }
        if self.held == 0 {
            self.generation = 0;
        }
        Ok(())
    }
    /// Forget acknowledged votes after a confirmed subsystem reset.
    pub fn after_reset(&mut self, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        self.held = 0;
        self.generation = 0;
        Ok(())
    }
}
