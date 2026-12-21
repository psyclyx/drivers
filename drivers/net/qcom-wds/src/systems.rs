//! Data system determination reports.
use crate::{
    Event, Result, State,
    controller::private::{Operation, Service},
};
use hw::{Diag, lifecycle::enter};
use qmi::{Header, Kind, Message, ServiceResult, dsd, radio::Notice};

/// A priority-ordered, caller-sized snapshot. The original event still
/// exposes every entry if the supplied cache is smaller than the list.
pub struct Availability<'a> {
    state: State,
    entries: &'a mut [dsd::System],
    reported: Option<usize>,
    changed: bool,
}
impl<'a> Availability<'a> {
    /// Attach the storage without reading existing entries.
    pub fn new(entries: &'a mut [dsd::System]) -> Self {
        Self {
            state: State::Attached,
            entries,
            reported: None,
            changed: false,
        }
    }
    /// Most recent list in order. An absent list differs from an empty list.
    pub fn systems(&self) -> Option<&[dsd::System]> {
        let n = self.reported?;
        Some(&self.entries[..n.min(self.entries.len())])
    }
    /// Full reported count, including any uncached tail.
    pub const fn reported(&self) -> Option<usize> {
        self.reported
    }
    /// Whether the snapshot omitted lower priority entries.
    pub fn truncated(&self) -> bool {
        self.reported.is_some_and(|n| n > self.entries.len())
    }
    fn read(&mut self, r: dsd::Systems<'_>) {
        self.reported = r.available.map(|systems| {
            for (dst, src) in self.entries.iter_mut().zip(systems.iter()) {
                *dst = src;
            }
            systems.len()
        });
    }
}
impl Service for Availability<'_> {
    const SERVICE: u32 = dsd::SERVICE;
    fn state(&self) -> State {
        self.state
    }
    fn set<H: Diag + ?Sized>(&mut self, h: &H, value: State) {
        enter(h, &mut self.state, value);
    }
    fn forget(&mut self) {
        self.reported = None;
        self.changed = false;
    }
    fn published(&mut self) {
        self.changed = false;
    }
    fn observe<H: Diag + ?Sized>(
        &mut self,
        _: &H,
        msg: Message<'_>,
        _: Option<Header>,
        notice: &mut impl FnMut(Event<'_>),
    ) -> ServiceResult<()> {
        if msg.header.kind == Kind::Indication && msg.header.id == dsd::Changed::ID {
            let data = dsd::Changed.read(msg)?;
            self.changed = true;
            self.read(data);
            notice(Event::Systems(data));
            return Ok(());
        }
        notice(Event::Other(msg));
        Ok(())
    }
}
impl Operation<Availability<'_>> for dsd::GetSystems {
    fn commit<H: Diag + ?Sized>(
        d: &mut Availability<'_>,
        h: &H,
        r: &dsd::Systems<'_>,
    ) -> Result<()> {
        if !d.changed {
            d.read(*r);
        }
        d.set(h, State::Ready);
        Ok(())
    }
}
impl Operation<Availability<'_>> for dsd::Register {
    fn commit<H: Diag + ?Sized>(
        d: &mut Availability<'_>,
        h: &H,
        _: &Self::Output<'_>,
    ) -> Result<()> {
        d.set(h, State::Ready);
        Ok(())
    }
}
impl Operation<Availability<'_>> for dsd::GetApn {}
impl Operation<Availability<'_>> for dsd::SetApn {}
