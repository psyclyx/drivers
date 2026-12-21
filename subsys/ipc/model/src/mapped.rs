//! Synthetic peer for mapped byte counters. The caller supplies
//! payload storage separately when testing a live DMA provider.
use hw::Kind;
use ipc::{
    Cyclic,
    cyclic::{Flow, Snapshot},
};
/// One direction, explicit peer movement and transport fault injection.
#[derive(Debug)]
pub struct Mapped {
    position: Snapshot,
    /// Fail snapshots while set.
    pub snapshot_error: Option<Kind>,
    /// Fail the next publication before committing data.
    pub publish_error: Option<Kind>,
}
impl Mapped {
    /// Bind the initial position. Invalid geometry fails on first use.
    #[must_use]
    pub const fn new(position: Snapshot) -> Self {
        Self {
            position,
            snapshot_error: None,
            publish_error: None,
        }
    }
    /// Produce input or consume outstanding output.
    pub fn advance(&mut self, bytes: u32) -> Result<(), Kind> {
        let s = self.snapshot()?;
        match s.flow {
            Flow::Input => self.position.tx = s.tx.wrapping_add(bytes),
            Flow::Output if bytes <= s.pending() => self.position.rx = s.rx.wrapping_add(bytes),
            Flow::Output => return Err(Kind::Invalid),
        }
        Ok(())
    }
}
impl Cyclic for Mapped {
    type Error = Kind;
    fn snapshot(&self) -> Result<Snapshot, Kind> {
        if let Some(e) = self.snapshot_error {
            return Err(e);
        }
        self.position
            .valid()
            .then_some(self.position)
            .ok_or(Kind::Invalid)
    }
    fn publish(&mut self, seen: Snapshot, bytes: u32) -> Result<(), Kind> {
        if let Some(e) = self.publish_error.take() {
            return Err(e);
        }
        let current = self.snapshot()?;
        if !current.follows(seen) || seen.advanced(bytes).is_none() {
            return Err(Kind::Invalid);
        }
        self.position = current.advanced(bytes).ok_or(Kind::Invalid)?;
        Ok(())
    }
}
