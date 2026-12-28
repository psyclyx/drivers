//! AFE clock backend for `lpass_clock::Manager` and LPASS codec
//! clients. linux: audio-ext-clk-up.c lpass_hw_vote_prepare,
//! audio_ext_clk_prepare and q6afe.c afe_set_lpass_clk_cfg.
use crate::{Client, Controller, Error, Fault, Invalid, Result, State, Unsupported, error::PEER};
use hw::{Diag, Kind, Sleep};
use ipc::Packet;
use lpass_clock::{Clock, Mask, Provider};
use q6::afe::{Block, Clock as Specification, ClockSet, Hardware, Vote};
const CLOCK: Error = Error::Invalid(Invalid::Clock);
/// One physical LPASS resource. Duplicate identical sources are
/// coalesced while multiple logical clocks depend on them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Remote LPASS hardware vote.
    Hardware(Block),
    /// LPASS clock set request.
    Rate(Specification),
    /// External divider with an internal clock to use when the DSP
    /// explicitly reports unsupported. Both must address the same ID.
    External(Specification, Specification),
}
impl Source {
    fn id(self) -> Option<u32> {
        match self {
            Self::Hardware(_) => None,
            Self::Rate(c) | Self::External(c, _) => Some(c.id),
        }
    }
    fn check(self) -> Result<()> {
        if self.id() == Some(0) {
            return Err(CLOCK);
        }
        if let Self::External(c, fallback) = self
            && (c.divider.is_none() || fallback.divider.is_some() || c.id != fallback.id)
        {
            return Err(CLOCK);
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Active {
    Vote(Vote),
    Rate(Specification),
}
/// Persistent hardware-vote handles and selected rate sources. Keep
/// alongside the consumer-side `lpass_clock::Manager`.
#[must_use]
pub struct Clocks {
    sources: [Option<Source>; Clock::ORDER.len()],
    active: [Option<Active>; Clock::ORDER.len()],
    enabled: Mask,
    generation: u64,
}
impl Clocks {
    /// Bind logical resources to caller-supplied hardware blocks or
    /// rates. Omitted resources report unsupported on acquisition.
    pub fn new(entries: &[(Clock, Source)]) -> Result<Self> {
        let mut sources: [Option<Source>; Clock::ORDER.len()] = [None; Clock::ORDER.len()];
        for &(clock, source) in entries {
            source.check()?;
            let i = clock as usize;
            if sources[i].is_some()
                || sources
                    .iter()
                    .flatten()
                    .any(|&s| s.id().is_some() && s.id() == source.id() && s != source)
            {
                return Err(CLOCK);
            }
            sources[i] = Some(source);
        }
        Ok(Self {
            sources,
            active: [None; Clock::ORDER.len()],
            enabled: Mask::NONE,
            generation: 0,
        })
    }
    /// Logical resources confirmed active by the DSP.
    pub const fn enabled(&self) -> Mask {
        self.enabled
    }
    /// Acquired hardware vote or its alias.
    pub const fn vote(&self, clock: Clock) -> Option<Vote> {
        if let Some(Active::Vote(v)) = self.active[clock as usize] {
            Some(v)
        } else {
            None
        }
    }
    /// Actual rate source selected for this clock.
    pub const fn rate(&self, clock: Clock) -> Option<Specification> {
        if let Some(Active::Rate(c)) = self.active[clock as usize] {
            Some(c)
        } else {
            None
        }
    }
    /// Borrow the APR channel as an LPASS gate provider.
    pub fn bind<'a, 'b, 'c, P: Packet + ?Sized>(
        &'a mut self,
        client: &'a mut Client<'b, 'c, P>,
    ) -> Gates<'a, 'b, 'c, P> {
        Gates {
            clocks: self,
            client,
        }
    }
    /// Forget handles after an externally confirmed subsystem reset.
    /// Reset the corresponding LPASS manager at the same time.
    pub fn after_reset(&mut self, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        self.active.fill(None);
        self.enabled = Mask::NONE;
        self.generation = 0;
        Ok(())
    }
}
/// Short-lived provider for a clock manager.
pub struct Gates<'a, 'b, 'c, P: ?Sized> {
    clocks: &'a mut Clocks,
    client: &'a mut Client<'b, 'c, P>,
}
impl<P: Packet + ?Sized> Client<'_, '_, P> {
    pub(crate) async fn rate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Specification,
        enable: bool,
    ) -> Result<()> {
        let layout = self.config().layout;
        self.command(
            h,
            &ClockSet {
                layout,
                clock,
                enable,
            },
        )
        .await?;
        Ok(())
    }
}
impl<P: Packet + ?Sized> Gates<'_, '_, '_, P> {
    async fn acquire<H: Sleep + Diag + ?Sized>(&mut self, h: &H, source: Source) -> Result<Active> {
        self.client.available()?;
        let selected = match source {
            Source::Hardware(block) => {
                let vote = Vote::parse(
                    block,
                    self.client.command(h, &Hardware::lpass(block)).await?,
                );
                Active::Vote(self.client.resource(h, vote)?)
            }
            Source::Rate(clock) => {
                self.client.rate(h, clock, true).await?;
                Active::Rate(clock)
            }
            Source::External(external, internal) => match self.client.rate(h, external, true).await
            {
                Ok(()) => Active::Rate(external),
                Err(Error::Device(Fault::Status(3))) => {
                    self.client.rate(h, internal, true).await?;
                    Active::Rate(internal)
                }
                Err(e) => return Err(e),
            },
        };
        self.clocks.generation = self.client.claim();
        Ok(selected)
    }
    /// Change one gate, retaining the full AVS rejection or transport
    /// error. Prefer the LPASS manager for multiple consumers.
    pub async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> Result<()> {
        self.client.checked(h)?;
        if self.clocks.generation != 0 {
            self.client.belongs(self.clocks.generation)?;
        }
        let i = clock as usize;
        let source = self.clocks.sources[i].ok_or(Error::Unsupported(Unsupported::Clock))?;
        if self.clocks.enabled.contains(clock.mask()) == enable {
            return Ok(());
        }
        let alias = self.clocks.active.iter().enumerate().find_map(|(j, v)| {
            if i != j && self.clocks.sources[j] == Some(source) {
                *v
            } else {
                None
            }
        });
        if enable {
            let active = if let Some(v) = alias {
                v
            } else {
                self.acquire(h, source).await?
            };
            self.clocks.active[i] = Some(active);
            self.clocks.enabled = self.clocks.enabled.with(clock.mask());
        } else {
            if alias.is_none() {
                match self.clocks.active[i].ok_or(CLOCK)? {
                    Active::Vote(vote) => {
                        self.client.command(h, &Hardware::Release(vote)).await?;
                    }
                    Active::Rate(c) => self.client.rate(h, c, false).await?,
                }
                self.client.release()?;
            }
            self.clocks.active[i] = None;
            self.clocks.enabled = self.clocks.enabled.without(clock.mask());
            if self.clocks.enabled == Mask::NONE {
                self.clocks.generation = 0;
            }
        }
        Ok(())
    }
}
impl<P: Packet + ?Sized> Provider for Gates<'_, '_, '_, P> {
    fn current<H: Diag + ?Sized>(&mut self, h: &H, physical: Mask) -> bool {
        self.client.checked(h).is_ok()
            && self.clocks.enabled == physical
            && (self.clocks.generation == 0 || self.clocks.generation == self.client.generation())
    }
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> core::result::Result<(), Kind> {
        self.set(h, clock, enable).await.map_err(|e| {
            // Unknown publication must never be reconciled as a definite rejection.
            if self.client.channel().state() == State::Failed && e.kind() != Kind::Gone {
                Kind::Timeout
            } else if e == PEER {
                Kind::Gone
            } else {
                e.kind()
            }
        })
    }
}
