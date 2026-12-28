//! Counted LPASS votes and a gate provider for the codec clock manager.
//! linux: audio_prm.c audio_prm_set_lpass_clk_cfg and
//! audio_prm_set_lpass_hw_core_req, msm_common.c msm_common_snd_hw_params
//! and msm_common_vote_against_sleep, audio-ext-clk-up.c.
use crate::{
    Client, Controller, Error, Invalid, Result, State, Unsupported,
    error::{PEER, SPACE, request},
};
use audioreach::prm::{Clock as Rate, Core, Resource, Vote};
use hw::{Diag, Kind, Sleep};
use ipc::Packet;
use lpass_clock::{Clock, Mask, Provider};
const CLOCK: Error = Error::Invalid(Invalid::Clock);
/// Users per resource, for up to `N` different resources. The first user
/// sends the request and the last one the release. Keep one ledger per
/// controller.
#[must_use]
pub struct Votes<const N: usize> {
    slots: [Option<(Resource, u32)>; N],
    generation: u64,
}
/// Resources of the same clock or key compete, whatever their rate.
fn same(a: Resource, b: Resource) -> bool {
    match (a, b) {
        (Resource::Clock(a), Resource::Clock(b)) => a.id == b.id,
        (Resource::Core(a), Resource::Core(b)) => a == b,
        (Resource::Awake, Resource::Awake) | (Resource::EarPa(_), Resource::EarPa(_)) => true,
        _ => false,
    }
}
impl<const N: usize> Votes<N> {
    /// No votes.
    pub const fn new() -> Self {
        Self {
            slots: [None; N],
            generation: 0,
        }
    }
    /// Number of users of a resource.
    pub fn users(&self, resource: Resource) -> u32 {
        self.slots
            .iter()
            .flatten()
            .find(|(r, _)| *r == resource)
            .map_or(0, |(_, n)| *n)
    }
    fn check<P: Packet + ?Sized, H: Diag + ?Sized>(
        &self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        c.checked(h)?;
        if self.generation != 0 {
            c.belongs(self.generation)?;
        }
        Ok(())
    }
    /// Add one user. A second user must ask for the same settings.
    pub async fn acquire<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        resource: Resource,
    ) -> Result<()> {
        self.check(h, c)?;
        for (r, n) in self.slots.iter_mut().flatten() {
            if same(*r, resource) {
                if *r != resource {
                    return Err(CLOCK);
                }
                *n = n.checked_add(1).ok_or(CLOCK)?;
                return Ok(());
            }
        }
        let i = self.slots.iter().position(Option::is_none).ok_or(SPACE)?;
        c.vote(
            h,
            Vote {
                resource,
                enable: true,
            },
        )
        .await?;
        self.slots[i] = Some((resource, 1));
        self.generation = c.voted();
        Ok(())
    }
    /// Remove one user. A rejected release keeps the user for a retry.
    pub async fn release<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        resource: Resource,
    ) -> Result<()> {
        self.check(h, c)?;
        let i = self
            .slots
            .iter()
            .position(|s| s.is_some_and(|(r, _)| r == resource))
            .ok_or(CLOCK)?;
        if let Some((_, n)) = &mut self.slots[i]
            && *n > 1
        {
            *n -= 1;
            return Ok(());
        }
        c.vote(
            h,
            Vote {
                resource,
                enable: false,
            },
        )
        .await?;
        self.slots[i] = None;
        c.unvoted()?;
        if self.slots.iter().all(Option::is_none) {
            self.generation = 0;
        }
        Ok(())
    }
    /// Start the bit clock of an I2S interface with the DSP as master. A
    /// fractional rate first takes the codec core, which holds the second
    /// audio PLL.
    pub async fn acquire_i2s<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        clock: BitClock,
    ) -> Result<()> {
        if clock.codec_core {
            self.acquire(h, c, Resource::Core(Core::Codec)).await?;
        }
        let result = self.acquire(h, c, Resource::Clock(clock.rate)).await;
        if result.is_err() && clock.codec_core && c.channel().state() == State::Running {
            self.release(h, c, Resource::Core(Core::Codec)).await?;
        }
        result
    }
    /// Stop what [`Self::acquire_i2s`] started, in reverse order.
    pub async fn release_i2s<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        clock: BitClock,
    ) -> Result<()> {
        // After a rejected core release only that vote is left.
        if self.users(Resource::Clock(clock.rate)) != 0 || !clock.codec_core {
            self.release(h, c, Resource::Clock(clock.rate)).await?;
        }
        if clock.codec_core {
            self.release(h, c, Resource::Core(Core::Codec)).await?;
        }
        Ok(())
    }
    /// Forget all votes after a confirmed DSP reset. Reset the LPASS
    /// manager at the same time.
    pub fn after_reset(&mut self, c: &Controller<'_>) -> Result<()> {
        if self.generation == c.generation() {
            return Err(PEER);
        }
        *self = Self::new();
        Ok(())
    }
}
impl<const N: usize> Default for Votes<N> {
    fn default() -> Self {
        Self::new()
    }
}
/// Bit clock of an I2S interface with the DSP as master.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitClock {
    /// Clock and frequency.
    pub rate: Rate,
    /// The rate also needs the codec hardware core.
    pub codec_core: bool,
}
impl BitClock {
    /// Two slots of 16 or 32 bits per frame, as in Linux. `id` is one of
    /// [`audioreach::prm::clock`]. The machine data says whether the
    /// interface needs the core vote at fractional rates.
    pub fn new(id: u32, frames: u32, bits: u16, vote: bool) -> Result<Self> {
        Ok(Self {
            rate: Rate::i2s(id, frames, bits).map_err(request)?,
            codec_core: vote && matches!(frames, 44_100 | 88_200 | 176_400 | 352_800),
        })
    }
}
/// Resources behind the logical clocks of the codec macros.
#[must_use]
pub struct Clocks {
    sources: [Option<Resource>; 10],
    enabled: Mask,
}
impl Clocks {
    /// Bind logical clocks to resources. Two clocks may share one.
    /// Omitted clocks report unsupported.
    pub fn new(entries: &[(Clock, Resource)]) -> Result<Self> {
        let mut sources: [Option<Resource>; 10] = [None; 10];
        for &(clock, resource) in entries {
            let i = clock as usize;
            if sources[i].is_some()
                || sources
                    .iter()
                    .flatten()
                    .any(|&s| same(s, resource) && s != resource)
            {
                return Err(CLOCK);
            }
            sources[i] = Some(resource);
        }
        Ok(Self {
            sources,
            enabled: Mask::NONE,
        })
    }
    /// Logical clocks confirmed active by the DSP.
    pub const fn enabled(&self) -> Mask {
        self.enabled
    }
    /// Borrow the channel and the ledger as an LPASS gate provider.
    pub fn bind<'a, 'b, 'c, P: Packet + ?Sized, const N: usize>(
        &'a mut self,
        votes: &'a mut Votes<N>,
        client: &'a mut Client<'b, 'c, P>,
    ) -> Gates<'a, 'b, 'c, P, N> {
        Gates {
            clocks: self,
            votes,
            client,
        }
    }
    /// Forget all gates together with [`Votes::after_reset`].
    pub fn after_reset(&mut self) {
        self.enabled = Mask::NONE;
    }
}
/// Short-lived provider for a clock manager.
pub struct Gates<'a, 'b, 'c, P: ?Sized, const N: usize> {
    clocks: &'a mut Clocks,
    votes: &'a mut Votes<N>,
    client: &'a mut Client<'b, 'c, P>,
}
impl<P: Packet + ?Sized, const N: usize> Gates<'_, '_, '_, P, N> {
    /// Change one gate and keep the full error. Prefer the LPASS manager
    /// for several consumers.
    pub async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> Result<()> {
        let source =
            self.clocks.sources[clock as usize].ok_or(Error::Unsupported(Unsupported::Clock))?;
        self.votes.check(h, self.client)?;
        if self.clocks.enabled.contains(clock.mask()) == enable {
            return Ok(());
        }
        if enable {
            self.votes.acquire(h, self.client, source).await?;
            self.clocks.enabled = self.clocks.enabled.with(clock.mask());
        } else {
            self.votes.release(h, self.client, source).await?;
            self.clocks.enabled = self.clocks.enabled.without(clock.mask());
        }
        Ok(())
    }
}
impl<P: Packet + ?Sized, const N: usize> Provider for Gates<'_, '_, '_, P, N> {
    fn current<H: Diag + ?Sized>(&mut self, h: &H, physical: Mask) -> bool {
        self.votes.check(h, self.client).is_ok() && self.clocks.enabled == physical
    }
    async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        clock: Clock,
        enable: bool,
    ) -> core::result::Result<(), Kind> {
        self.set(h, clock, enable).await.map_err(|e| {
            let failed = self.client.channel().state() == State::Failed;
            match e.kind() {
                Kind::Gone => Kind::Gone,
                _ if e == PEER => Kind::Gone,
                // Unknown publication is never a definite rejection.
                _ if failed => Kind::Timeout,
                // The compensating release restored the previous state.
                Kind::Timeout => Kind::Device,
                kind => kind,
            }
        })
    }
}
