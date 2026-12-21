//! Optional Bigwave SLC policy. Stream IDs belong to the hardware
//! datapath, as defined by bigo_slc.c. The physical ID and lifetime
//! of its allocation are provided by the embedding.

use crate::{Error, Fault, Invalid, Result};
use gs_ssmt::{Config, Controller, Policy, Rule, Setting, State, prefix, stream};
use hw::{Barrier, Diag, Mmio};
use video::Direction;

const COMMON: u128 = stream(2) | stream(3) | stream(6) | stream(21) | stream(26);
/// Temporal, reference, compression, filtering and tile-column reads.
pub const READ_DECODE: u128 = COMMON | stream(5) | (prefix(27) & !prefix(19));
/// Raw and auxiliary encoder reads.
pub const READ_ENCODE: u128 = COMMON | stream(1);
/// Reconstructed decoder output.
pub const WRITE_DECODE: u128 = stream(3);

/// Live allocation and most recently reported size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partition {
    /// Physical cache ID.
    pub id: u8,
    /// Granted capacity in bytes.
    pub bytes: u64,
}
fn error(e: gs_ssmt::Error) -> Error {
    if e == gs_ssmt::Error::Gone {
        Error::Gone
    } else {
        Fault::Route(e).into()
    }
}

/// An exclusive 32-stream cache subwindow.
pub struct Cache<M> {
    route: Controller<M, 32>,
    current: Option<(Direction, Partition)>,
}
impl<M: Mmio> Cache<M> {
    /// Supply a cache aperture starting at PID_R and a mask of valid IDs.
    pub fn new(m: M, allowed: u64) -> Result<Self> {
        if allowed == 0 {
            return Err(Invalid::Partition.into());
        }
        Ok(Self {
            route: Controller::new(m, Config::cache(prefix(32), allowed)).map_err(error)?,
            current: None,
        })
    }
    /// Last verified routing and allocation.
    pub const fn active(&self) -> Option<(Direction, Partition)> {
        self.current
    }
    /// Update the reported capacity after an ownership-checked notification.
    pub fn resize(&mut self, id: u8, bytes: u64) -> Result<()> {
        let (_, p) = self
            .current
            .as_mut()
            .filter(|(_, p)| p.id == id)
            .ok_or(Invalid::Partition)?;
        p.bytes = bytes;
        Ok(())
    }
    /// Set the next direction with the master idle. This also replays a
    /// complete profile after register loss. Restore with [`Self::stop`]
    /// before releasing the grant.
    pub fn apply<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        direction: Direction,
        p: Partition,
    ) -> Result<()> {
        if p.id >= 64 || self.route.config().pids & (1 << p.id) == 0 {
            return Err(Invalid::Partition.into());
        }
        let decode = direction == Direction::Decode;
        let rules = [
            Rule::new(
                prefix(32),
                Policy {
                    axcache: Setting::Fixed(14),
                    ..Policy::client_allocation()
                },
            ),
            Rule::new(
                if decode { READ_DECODE } else { READ_ENCODE },
                Policy {
                    read_pid: Setting::Fixed(p.id),
                    ..Policy::KEEP
                },
            ),
            Rule::new(
                WRITE_DECODE,
                Policy {
                    write_pid: Setting::Fixed(p.id),
                    ..Policy::KEEP
                },
            ),
        ];
        let rules = &rules[..if decode { 3 } else { 2 }];
        self.current = None;
        match self.route.state() {
            State::Running => self.route.replace(h, rules),
            _ => self.route.start(h, rules),
        }
        .map_err(error)?;
        self.current = Some((direction, p));
        Ok(())
    }
    /// Restore every inherited stream field. Retry after a rejected write.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.current = None;
        self.route.stop(h).map_err(error)
    }
}
