//! Division of the TCSes, slot assignment and the vote cache.
use crate::{Error, Invalid, Result, Unsupported};
use rpmh::{Command, PAYLOAD, Set};

/// What a TCS is reserved for. linux: include/dt-bindings/soc/qcom,rpmh-rsc.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Sent by the hardware on the way down.
    Sleep,
    /// Sent by the hardware on the way up.
    Wake,
    /// Sent by software.
    Active,
    /// Holds the next wakeup. Has no place among the numbered TCSes.
    Control,
    /// Sent by one software client that must not wait.
    FastPath,
}
/// A run of TCSes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Group {
    /// First TCS in the DRV.
    pub first: u8,
    /// Number of TCSes.
    pub count: u8,
}
impl Group {
    /// Bit per TCS.
    pub const fn mask(self) -> u32 {
        ((1 << self.count) - 1) << self.first
    }
    /// TCS numbers.
    pub fn iter(self) -> impl Iterator<Item = u8> {
        self.first..self.first + self.count
    }
}
/// Groups of one channel, indexed by [`Kind`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Groups([Group; 5]);
impl Groups {
    /// linux: MAX_TCS_PER_TYPE.
    pub const PER_KIND: u8 = 3;
    /// Number the TCSes from `first` on in `qcom,tcs-config` order. The
    /// control TCS is not numbered. linux: rpmh_probe_channel_tcs_config.
    pub fn new(config: [(Kind, u8); 5], first: u8) -> Result<Self> {
        let mut out = Self::default();
        let mut seen = 0u8;
        let mut next = first;
        for (kind, count) in config {
            let bit = 1 << kind as u8;
            if seen & bit != 0 || count > Self::PER_KIND || next > 32 - Self::PER_KIND {
                return Err(Invalid::Layout.into());
            }
            seen |= bit;
            out.0[kind as usize] = Group { first: next, count };
            if kind != Kind::Control {
                next += count;
            }
        }
        Ok(out)
    }
    /// TCSes of one kind.
    pub const fn get(&self, kind: Kind) -> Group {
        self.0[kind as usize]
    }
    /// TCSes for active requests. Without any, the wake TCSes are borrowed.
    /// linux: get_tcs_for_msg.
    pub const fn active(&self) -> Group {
        let own = self.get(Kind::Active);
        if own.count == 0 {
            self.get(Kind::Wake)
        } else {
            own
        }
    }
    /// Bit per numbered TCS.
    pub fn mask(&self) -> u32 {
        [Kind::Sleep, Kind::Wake, Kind::Active, Kind::FastPath]
            .into_iter()
            .fold(0, |m, k| m | self.get(k).mask())
    }
}

/// Fill level of the sleep or wake TCSes. linux: find_slots.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Slots {
    group: Group,
    ncpt: u8,
    used: [u8; Groups::PER_KIND as usize],
}
impl Slots {
    pub(crate) const fn new(group: Group, ncpt: u8) -> Self {
        Self {
            group,
            ncpt,
            used: [0; Groups::PER_KIND as usize],
        }
    }
    /// First TCS and command index with room for all `n` in one TCS.
    pub(crate) fn place(&mut self, n: u8) -> Result<(u8, u8)> {
        for (i, used) in self.used[..usize::from(self.group.count)]
            .iter_mut()
            .enumerate()
        {
            if n <= self.ncpt - *used {
                let at = *used;
                *used += n;
                return Ok((self.group.first + i as u8, at));
            }
        }
        Err(Error::Unsupported(Unsupported::Slots))
    }
}

/// Values kept for one resource. linux: struct cache_req.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Resource {
    addr: u32,
    sleep: Option<u32>,
    wake: Option<u32>,
}
/// Sleep and wake votes between flushes.
pub(crate) struct Cache<const R: usize, const B: usize> {
    resources: [Resource; R],
    used: usize,
    batch: [Batch<B>; 2],
    pub(crate) dirty: bool,
}
#[derive(Clone, Copy)]
struct Batch<const B: usize> {
    commands: [Command; B],
    // Set on the last command of each request.
    ends: [bool; B],
    used: usize,
}
impl<const R: usize, const B: usize> Cache<R, B> {
    pub(crate) const fn new() -> Self {
        Self {
            resources: [Resource {
                addr: 0,
                sleep: None,
                wake: None,
            }; R],
            used: 0,
            batch: [Batch {
                commands: [Command::new(0, 0); B],
                ends: [false; B],
                used: 0,
            }; 2],
            dirty: false,
        }
    }
    /// Keep every command or none. linux: cache_rpm_request.
    pub(crate) fn keep(&mut self, set: Set, commands: &[Command]) -> Result<()> {
        let known = |addr| self.resources[..self.used].iter().any(|r| r.addr == addr);
        let new = commands
            .iter()
            .enumerate()
            .filter(|(i, c)| !known(c.addr) && commands[..*i].iter().all(|b| b.addr != c.addr))
            .count();
        if new > R - self.used {
            return Err(Invalid::Resources.into());
        }
        for c in commands {
            let known = self.resources[..self.used]
                .iter()
                .position(|r| r.addr == c.addr);
            let i = if let Some(i) = known {
                i
            } else {
                self.resources[self.used] = Resource {
                    addr: c.addr,
                    sleep: None,
                    wake: None,
                };
                self.used += 1;
                self.used - 1
            };
            let r = &mut self.resources[i];
            let old = *r;
            if set == Set::Sleep {
                r.sleep = Some(c.data);
            } else {
                r.wake = Some(c.data);
            }
            self.dirty |= *r != old && r.sleep.is_some() && r.wake.is_some();
        }
        Ok(())
    }
    /// Replace a batch. `sizes` has been checked against `commands`.
    pub(crate) fn replace(&mut self, set: Set, commands: &[Command], sizes: &[u8]) -> Result<()> {
        if commands.len() > B {
            return Err(Invalid::Resources.into());
        }
        let b = &mut self.batch[set as usize];
        b.commands[..commands.len()].copy_from_slice(commands);
        b.ends = [false; B];
        let mut at = 0;
        for n in sizes {
            at += usize::from(*n);
            b.ends[at - 1] = true;
        }
        b.used = commands.len();
        self.dirty = true;
        Ok(())
    }
    pub(crate) fn invalidate(&mut self) {
        self.batch[0].used = 0;
        self.batch[1].used = 0;
        self.dirty = true;
    }
    /// Visit every request of a set in the order it is programmed, batches
    /// first. The flag asks for an answer: wake votes must hold before the
    /// processors run. linux: _rpmh_flush, send_single.
    pub(crate) fn each(
        &self,
        set: Set,
        mut f: impl FnMut(&[Command], bool) -> Result<()>,
    ) -> Result<()> {
        let b = &self.batch[set as usize];
        let mut start = 0;
        for i in 0..b.used {
            if b.ends[i] {
                f(&b.commands[start..=i], false)?;
                start = i + 1;
            }
        }
        for r in &self.resources[..self.used] {
            if let (Some(sleep), Some(wake)) = (r.sleep, r.wake)
                && sleep != wake
            {
                let v = if set == Set::Sleep { sleep } else { wake };
                f(&[Command::new(r.addr, v)], set == Set::Wake)?;
            }
        }
        Ok(())
    }
    /// Whether both sets fit before any register changes.
    pub(crate) fn fits(&self, groups: &Groups, ncpt: u8) -> Result<()> {
        for (set, kind) in [(Set::Sleep, Kind::Sleep), (Set::Wake, Kind::Wake)] {
            let mut slots = Slots::new(groups.get(kind), ncpt);
            self.each(set, |c, _| slots.place(c.len() as u8).map(|_| ()))?;
        }
        Ok(())
    }
}
/// Check the shape of a batch.
pub(crate) fn sized(commands: &[Command], sizes: &[u8]) -> Result<()> {
    let ok = sizes.iter().all(|n| *n != 0 && usize::from(*n) <= PAYLOAD)
        && sizes.iter().map(|n| usize::from(*n)).sum::<usize>() == commands.len()
        && !commands.is_empty();
    if ok {
        Ok(())
    } else {
        Err(Invalid::Payload.into())
    }
}
