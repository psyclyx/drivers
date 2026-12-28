//! Performance domains: the frequency of each CPU cluster.
//!
//! On the SM8850 PDP0 has domain 0 for CPUs 0 to 5 and domain 1 for CPUs
//! 6 and 7.
use crate::{Agent, Fault, Invalid, Result, Unsupported};
use hw::{Diag, Mmio, Reg, Sleep};
use scmi::{
    Doorbell, FastChannel, Refusal, Version, common,
    perf::{self, Attributes, Level, Levels},
};

/// A domain and what the firmware allows with it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    /// Number.
    pub id: u32,
    /// Attributes.
    pub info: perf::Domain,
}
/// A message that may have a fast channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fast {
    /// Set the level.
    SetLevel,
    /// Read the level.
    GetLevel,
    /// Set the limits.
    SetLimits,
    /// Read the limits.
    GetLimits,
}
impl Fast {
    const fn message(self) -> (u8, u32) {
        match self {
            Self::SetLevel => (perf::LEVEL_SET, 4),
            Self::GetLevel => (perf::LEVEL_GET, 4),
            Self::SetLimits => (perf::LIMITS_SET, 8),
            Self::GetLimits => (perf::LIMITS_GET, 8),
        }
    }
}

/// The performance protocol of one processor.
#[derive(Debug)]
pub struct Perf<M, T> {
    agent: Agent<M, T>,
    found: Option<(Version, Attributes)>,
}
impl<M: Mmio, T: Mmio> Perf<M, T> {
    /// Nothing is sent yet.
    pub const fn new(agent: Agent<M, T>) -> Self {
        Self { agent, found: None }
    }
    /// The channel, for other protocols of the same processor.
    pub const fn agent(&mut self) -> &mut Agent<M, T> {
        &mut self.agent
    }
    /// Read the version and the number of domains. Call it again after the
    /// firmware restarted. linux: `scmi_perf_protocol_init()`.
    pub async fn start<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Attributes> {
        self.found = None;
        let [version] = self.ask(hal, common::VERSION, &[]).await?;
        let version = Version(version);
        // Later major versions may change the messages.
        if !(1..=4).contains(&version.major()) {
            return Err(Unsupported::Version(version.0).into());
        }
        let reply: [u32; 4] = self.ask(hal, common::ATTRIBUTES, &[]).await?;
        let info = Attributes::parse(&reply, version).ok_or(Fault::Reply)?;
        self.found = Some((version, info));
        Ok(info)
    }
    async fn ask<H: Sleep + Diag, const N: usize>(
        &mut self,
        hal: &H,
        message: u8,
        request: &[u32],
    ) -> Result<[u32; N]> {
        let mut reply = [0; N];
        let to = (perf::PROTOCOL, message);
        let n = self.agent.call(hal, to, request, &mut reply).await?;
        if n < N {
            return Err(Fault::Reply.into());
        }
        Ok(reply)
    }
    fn started(&self) -> Result<(Version, Attributes)> {
        self.found.ok_or(Invalid::State.into())
    }
    /// The attributes of a domain.
    pub async fn domain<H: Sleep + Diag>(&mut self, hal: &H, id: u32) -> Result<Domain> {
        let (version, info) = self.started()?;
        if id >= u32::from(info.domains) {
            return Err(Invalid::Domain(id).into());
        }
        let r: [u32; perf::Domain::WORDS] = self.ask(hal, perf::DOMAIN_ATTRIBUTES, &[id]).await?;
        let info = perf::Domain::parse(&r, version).ok_or(Fault::Reply)?;
        Ok(Domain { id, info })
    }
    /// Read the levels of a domain into `out`, sorted by performance and
    /// without duplicates. Returns their number.
    /// linux: `scmi_perf_describe_levels_get()`.
    pub async fn levels<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        domain: &Domain,
        out: &mut [Level],
    ) -> Result<usize> {
        let (version, _) = self.started()?;
        // `read` counts all levels of the firmware, `kept` the ones in `out`.
        let (mut read, mut kept) = (0, 0);
        loop {
            let mut reply = [0; 120];
            let to = (perf::PROTOCOL, perf::DESCRIBE_LEVELS);
            let ask = [domain.id, read];
            let n = self.agent.call(hal, to, &ask, &mut reply).await?;
            let part = Levels::parse(&reply[..n], version).ok_or(Fault::Reply)?;
            for level in part.iter() {
                read += 1;
                let used = &out[..kept];
                let Err(at) = used.binary_search_by_key(&level.perf, |l| l.perf) else {
                    continue;
                };
                if kept == out.len() {
                    return Err(Fault::Levels(kept).into());
                }
                out[at..=kept].rotate_right(1);
                out[at] = level;
                kept += 1;
            }
            if part.remaining == 0 {
                return Ok(kept);
            }
            // An empty part would never end.
            if part.iter().len() == 0 {
                return Err(Fault::Reply.into());
            }
        }
    }
    /// Ask for a level. linux: `scmi_perf_level_set()`.
    pub async fn set<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        domain: &Domain,
        level: &Level,
    ) -> Result<()> {
        self.started()?;
        if !domain.info.set_level {
            return Err(Invalid::ReadOnly(domain.id).into());
        }
        let msg = [domain.id, domain.info.value(level)];
        self.ask::<H, 0>(hal, perf::LEVEL_SET, &msg).await?;
        Ok(())
    }
    /// The present level, as [`perf::Domain::value`] gives it.
    /// linux: `scmi_perf_level_get()`.
    pub async fn get<H: Sleep + Diag>(&mut self, hal: &H, domain: &Domain) -> Result<u32> {
        self.started()?;
        let [level] = self.ask(hal, perf::LEVEL_GET, &[domain.id]).await?;
        Ok(level)
    }
    /// Keep the level between two others. linux: `scmi_perf_limits_set()`.
    pub async fn limit<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        domain: &Domain,
        min: &Level,
        max: &Level,
    ) -> Result<()> {
        self.started()?;
        if !domain.info.set_limits {
            return Err(Invalid::ReadOnly(domain.id).into());
        }
        if min.perf > max.perf || max.perf == 0 {
            return Err(Invalid::Limits.into());
        }
        let v = |l| domain.info.value(l);
        let msg = [domain.id, v(max), v(min)];
        self.ask::<H, 0>(hal, perf::LIMITS_SET, &msg).await?;
        Ok(())
    }
    /// Report changes of the level and the limits in the event channel.
    /// linux: `scmi_perf_level_limits_notify()`.
    pub async fn notify<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        domain: &Domain,
        on: bool,
    ) -> Result<()> {
        self.started()?;
        let msg = [domain.id, u32::from(on)];
        self.ask::<H, 0>(hal, perf::NOTIFY_LEVEL, &msg).await?;
        self.ask::<H, 0>(hal, perf::NOTIFY_LIMITS, &msg).await?;
        Ok(())
    }
    /// Where the fast channel of a message is, if it has one.
    /// linux: `scmi_common_fastchannel_init()`.
    pub async fn fast_channel<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        domain: &Domain,
        what: Fast,
    ) -> Result<Option<FastChannel>> {
        self.started()?;
        if !domain.info.fast_channels {
            return Ok(None);
        }
        let (message, bytes) = what.message();
        let id = u32::from(message);
        let refused = crate::Error::from(Fault::Refused(Refusal::NotSupported));
        match self.ask(hal, common::MESSAGE_ATTRIBUTES, &[id]).await {
            Ok([a]) if a & common::HAS_FAST_CHANNEL != 0 => (),
            Ok([_]) => return Ok(None),
            Err(e) if e == refused => return Ok(None),
            Err(e) => return Err(e),
        }
        let msg = [domain.id, id];
        let reply: [u32; FastChannel::WORDS] =
            match self.ask(hal, perf::DESCRIBE_FAST_CHANNEL, &msg).await {
                Err(e) if e == refused => return Ok(None),
                r => r?,
            };
        let c = FastChannel::parse(&reply).ok_or(Fault::Reply)?;
        if c.bytes != bytes {
            return Err(Fault::Reply.into());
        }
        Ok(Some(c))
    }
}

/// A mapped fast channel that sets a level. The write needs no wait, so a
/// scheduler can do it.
#[derive(Clone, Copy, Debug)]
pub struct FastLevel<M, D> {
    m: M,
    bell: Option<(D, Doorbell)>,
}
const VALUE: Reg<u32> = Reg::new(0);
impl<M: Mmio, D: Mmio> FastLevel<M, D> {
    /// `value` is mapped at [`FastChannel::address`], `bell` at
    /// [`Doorbell::address`].
    pub fn new(channel: &FastChannel, value: M, bell: Option<D>) -> Result<Self> {
        if channel.bytes != 4 || channel.doorbell.is_some() != bell.is_some() {
            return Err(Invalid::FastChannel.into());
        }
        let bell = bell.zip(channel.doorbell);
        Ok(Self { m: value, bell })
    }
    /// Ask for a level. The caller keeps [`FastChannel::rate_limit_us`]
    /// between two calls. linux: `__scmi_perf_level_set()`,
    /// `scmi_common_fastchannel_db_ring()`.
    pub fn set(&self, domain: &Domain, level: &Level) {
        self.m.write(VALUE, domain.info.value(level));
        let Some((m, bell)) = &self.bell else {
            return;
        };
        macro_rules! ring {
            ($t:ty) => {{
                const BELL: Reg<$t> = Reg::new(0);
                let old = if bell.preserve == 0 { 0 } else { m.read(BELL) };
                m.write(BELL, bell.value(u64::from(old)) as $t);
            }};
        }
        match bell.width {
            1 => ring!(u8),
            2 => ring!(u16),
            4 => ring!(u32),
            _ => ring!(u64),
        }
    }
}
