//! Read-only monitoring of a host-approved firmware mapping. The
//! platform validates the physical range against its reservations.
use crate::{Error, Fault, Features, Invalid, Result, Snapshot, Source, Unsupported};
use hw::{Barrier, Diag, Fence, Mmio, Reg, lifecycle::enter};

hw::regs! {
    /// Common header at the start of either shared diagnostic image.
    pub map HEADER {
        /// Immutable magic.
        MAGIC:u32=0,unordered;
        /// Variable part of the header. Ten words including magic.
        FIELD:u32=4,array(9,4),unordered;
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready to verify the mapping.
    Attached,
    /// Accepting snapshots.
    Running,
    /// No access until the next start.
    Stopped,
    /// Lost the mapping.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// Host-provided region. Pass the actual extent of the mapped window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Source of the firmware records.
    pub source: Source,
    /// Mapped length in bytes.
    pub bytes: usize,
    /// Negotiated feature and protection policy.
    pub features: Features,
}

/// One monitor or hypervisor image.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    state: State,
    magic: u32,
}

impl<M: Mmio> Controller<M> {
    /// Validate configuration before touching the region. A protected
    /// monitor only supports opaque exports via [`crate::Shared`].
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if cfg.source == Source::Monitor && cfg.features.sealed {
            return Err(Unsupported::Sealed.into());
        }
        if !cfg.bytes.is_multiple_of(4) || cfg.bytes < 40 || cfg.bytes > u32::MAX as usize {
            return Err(Invalid::Size.into());
        }
        Ok(Self {
            m,
            cfg,
            state: State::Attached,
            magic: 0,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    fn check(&self) -> Result<u32> {
        match self.m.read(MAGIC) {
            u32::MAX => Err(Error::Gone),
            0 => Err(Fault::Layout.into()),
            magic => Ok(magic),
        }
    }

    /// Pin the current identity. The caller has already mapped the page
    /// for read-only HLOS consumption.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        let result = self.check();
        self.magic = result.unwrap_or(0);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result.map(drop)
    }

    fn unchanged(&self) -> Result<()> {
        if self.check()? != self.magic {
            return Err(Fault::Changed.into());
        }
        Ok(())
    }

    /// Copy the specified extent into caller storage. The producer may
    /// change counters independently. Reject an identity, layout or
    /// producer cursor change. Discard the scratch area on failure.
    pub fn snapshot<'s>(
        &self,
        h: &(impl Barrier + ?Sized),
        out: &'s mut [u8],
    ) -> Result<Snapshot<'s>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let b = out.get_mut(..self.cfg.bytes).ok_or(Invalid::Size)?;
        self.unchanged()?;
        h.fence(Fence::Full);
        for (i, word) in b.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            *word = self.m.read(MAGIC.at(i, 4)).to_le_bytes();
        }
        h.fence(Fence::Full);
        self.unchanged()?;
        let image = Snapshot::parse(b, self.cfg.source, self.cfg.features)?;
        let words = if self.cfg.source == Source::Monitor {
            10
        } else {
            5
        };
        let mut changed = false;
        for (i, word) in b.as_chunks::<4>().0.iter().take(words).enumerate() {
            changed |= self.m.read(MAGIC.at(i, 4)) != u32::from_le_bytes(*word);
        }
        if let Some((off, width, pos)) = image.position() {
            let mut tail = [0; 8];
            for (i, v) in tail[..width.bytes()]
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .enumerate()
            {
                *v = self.m.read(Reg::<u32>::new(off + i * 4)).to_le_bytes();
            }
            changed |= width.position(&tail)? != pos;
        }
        self.unchanged()?;
        if changed {
            return Err(Fault::Changed.into());
        }
        Ok(image)
    }
    /// Release this consumer. The firmware owns publication.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Stopped);
    }
}
