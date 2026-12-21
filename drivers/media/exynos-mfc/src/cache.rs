//! Optional external MFC SLC routing. See Linux mfc_slc_enable and
//! mfc_slc_enable_more_partitions. This controller owns the two sets of
//! stream attributes and the MFC SYSREG word. The embedding implements
//! physical partition allocation, resize policy and power control.

use crate::{Allocation, Cache, Error, Fault, Invalid, Result, ctrl::read, regs};
use gs_ssmt::{Config, Controller, Policy, Rule, Setting, prefix, stream};
use hw::{Barrier, Diag, Fence, Mmio, lifecycle::enter};
use video::Size;

/// Physical partition grants. Supply IDs from successful enable operations.
/// A caller sharing an allocation between streams may repeat its ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partitions {
    /// Internal buffers, bank zero, reads and writes.
    pub internal: u8,
    /// DPB reference reads.
    pub references: Option<u8>,
    /// Reconstructed picture writes.
    pub pictures: Option<u8>,
}

const COUNT: u8 = 16;
const STREAMS: u128 = prefix(COUNT);
const INTERNAL: u128 = stream(4) | stream(6) | stream(7) | stream(8) | stream(9) | stream(13);
const ALLOC: Rule = Rule::new(STREAMS, Policy::client_allocation());

struct Profile {
    entries: [Rule; 4],
    count: usize,
}

impl Profile {
    fn rules(&self) -> &[Rule] {
        &self.entries[..self.count]
    }
    fn add(&mut self, streams: u128, policy: Policy) {
        self.entries[self.count] = Rule::new(streams, policy);
        self.count += 1;
    }
}

impl Partitions {
    /// Mask covering exactly the supplied physical IDs.
    pub fn mask(self) -> Result<u64> {
        let mut mask = 0u64;
        for id in [Some(self.internal), self.references, self.pictures]
            .into_iter()
            .flatten()
        {
            if id >= 64 {
                return Err(Invalid::Partition.into());
            }
            mask |= 1 << id;
        }
        Ok(mask)
    }
    /// Validate per-instance hints against these live routes and dimensions
    /// before passing them to [`crate::Instance::with_cache`].
    pub fn check(self, cache: Cache, size: Size) -> Result<Cache> {
        self.mask()?;
        if (cache.references && self.references.is_none())
            || (cache.pictures != Allocation::None && self.pictures.is_none())
        {
            return Err(Invalid::Partition.into());
        }
        cache.words(size)?;
        Ok(cache)
    }
    fn profile(self, second: bool) -> Profile {
        let mut p = Profile {
            entries: [ALLOC; 4],
            count: 1,
        };
        if !second {
            p.add(INTERNAL, Policy::partition(Setting::Fixed(self.internal)));
        }
        if let Some(id) = self.pictures {
            p.add(
                stream(if second { 3 } else { 10 }),
                Policy {
                    write_pid: Setting::Fixed(id),
                    ..Policy::KEEP
                },
            );
        }
        if let Some(id) = self.references {
            p.add(
                prefix(if second { 8 } else { 4 }),
                Policy {
                    read_pid: Setting::Fixed(id),
                    ..Policy::KEEP
                },
            );
        }
        p
    }
}

/// Lifecycle of the external routes, independent of firmware state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheState {
    /// No registers touched.
    Attached,
    /// An update is in progress.
    Updating,
    /// Both banks match the last request.
    Running,
    /// All inherited words restored.
    Stopped,
    /// A partial update may be live. Retry stop.
    Failed,
    /// Physical isolation is required.
    Gone,
}
hw::staged! {CacheState{
    Attached=>Attached,Updating=>Configured,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// Exclusive MFC SYSREG and cache-only SSMT apertures.
pub struct CacheRoute<S, M> {
    sysreg: S,
    first: Controller<M, 16>,
    second: Controller<M, 16>,
    original: Option<u32>,
    current: Option<Partitions>,
    state: CacheState,
}

fn route_error(e: gs_ssmt::Error) -> Error {
    match e {
        gs_ssmt::Error::Gone => Error::Gone,
        _ => Fault::Route(e).into(),
    }
}

impl<S: Mmio, M: Mmio> CacheRoute<S, M> {
    /// Own the MFC SYSREG view and bank zero and one starting at
    /// PID_R. The physical ID mask bounds every later configuration.
    pub fn new(sysreg: S, first: M, second: M, allowed: u64) -> Result<Self> {
        if allowed == 0 {
            return Err(Invalid::Partition.into());
        }
        let cfg = Config::cache(STREAMS, allowed);
        Ok(Self {
            sysreg,
            first: Controller::new(first, cfg).map_err(route_error)?,
            second: Controller::new(second, cfg).map_err(route_error)?,
            original: None,
            current: None,
            state: CacheState::Attached,
        })
    }
    /// Current state of the three apertures.
    pub const fn state(&self) -> CacheState {
        self.state
    }
    /// Present only when every programmed word has been verified.
    pub const fn active(&self) -> Option<Partitions> {
        self.current
    }
    fn system(&self, value: u32) -> Result<()> {
        self.sysreg.write(regs::AX_CACHE, value);
        let got = read(&self.sysreg, regs::AX_CACHE)?;
        if got != value {
            return Err(Fault::AxCache(got).into());
        }
        Ok(())
    }
    fn install<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        a: &Profile,
        b: &Profile,
    ) -> Result<()> {
        let start = self.original.is_none();
        if start {
            self.original = Some(read(&self.sysreg, regs::AX_CACHE)?);
        }
        self.system(0xeeee)?;
        for (controller, profile) in [(&mut self.first, a), (&mut self.second, b)] {
            if start {
                controller.start(h, profile.rules())
            } else {
                controller.replace(h, profile.rules())
            }
            .map_err(route_error)?;
        }
        Ok(())
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        enter(
            h,
            &mut self.state,
            if e == Error::Gone {
                CacheState::Gone
            } else {
                CacheState::Failed
            },
        );
        e
    }

    /// Install, replay or change grants with the MFC quiescent. Keep
    /// every old and new partition enabled until success or a verified
    /// stop. Configuration errors leave existing routes in place.
    pub fn apply<H: Diag + Barrier + ?Sized>(&mut self, h: &H, p: Partitions) -> Result<()> {
        match self.state {
            CacheState::Attached | CacheState::Running | CacheState::Stopped => {}
            CacheState::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        if p.mask()? & !self.first.config().pids != 0 {
            return Err(Invalid::Partition.into());
        }
        let a = p.profile(false);
        let b = p.profile(true);
        self.first.check(a.rules()).map_err(route_error)?;
        self.second.check(b.rules()).map_err(route_error)?;
        self.current = None;
        enter(h, &mut self.state, CacheState::Updating);
        let result = self.install(h, &a, &b);
        h.fence(Fence::Full);
        result.map_err(|e| self.fail(h, e))?;
        self.current = Some(p);
        enter(h, &mut self.state, CacheState::Running);
        Ok(())
    }
    fn restore<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.second.stop(h).map_err(route_error)?;
        self.first.stop(h).map_err(route_error)?;
        if let Some(v) = self.original {
            self.system(v)?;
        }
        self.original = None;
        Ok(())
    }

    /// Restore all inherited attributes while clocks and partition
    /// grants are still present and the MFC bus is idle.
    pub fn stop<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            CacheState::Stopped => return Ok(()),
            CacheState::Gone => return Err(Error::Gone),
            _ => {}
        }
        self.current = None;
        let result = self.restore(h);
        h.fence(Fence::Full);
        result.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, CacheState::Stopped);
        Ok(())
    }
}
