//! Poll whole records, bracket the common tick, then commit the batch.
use crate::{
    BYTES, Change, Config, Error, Fault, Invalid, Record, Result, Sample, Slot, Source, State,
    Wait, duration,
    error::{MAPPING, STATE, TIMELINE},
};
use hw::{
    Barrier, Bound, BusAddr, Diag, DmaBuffer, DmaBytes, Fence, Hal, Kind, Label, Waited,
    lifecycle::enter, wait::Paced,
};
fn acquire(
    h: &(impl Barrier + ?Sized),
    mem: &(impl DmaBuffer + ?Sized),
    offset: usize,
) -> Option<Record> {
    if mem.len().checked_sub(offset)? < BYTES {
        return None;
    }
    mem.sync_for_cpu(offset, BYTES);
    h.fence(Fence::DmaRead);
    Record::parse_at(&DmaBytes(mem), offset)
}
/// Read a single RPMh record twice until stable, with the caller's wait
/// vocabulary. An absent record means the backing item is too short.
/// No value is synthesized when the two reads disagree.
pub async fn stable<W: Label + Copy>(
    h: &(impl Hal + ?Sized),
    item: &(impl DmaBuffer + ?Sized),
    offset: usize,
    label: W,
    bound: Bound,
) -> core::result::Result<Option<Record>, Waited<W>> {
    let Some(mut previous) = acquire(h, item, offset) else {
        return Ok(None);
    };
    let mut wait = Paced::start(h, label, bound);
    loop {
        let Some(current) = acquire(h, item, offset) else {
            return Ok(None);
        };
        if current == previous {
            return wait.ready(Ok(Some(current)));
        }
        previous = current;
        wait.not_yet_unread().await?;
    }
}
fn timer(e: Kind) -> Error {
    if e == Kind::Gone {
        Error::Gone
    } else {
        Error::Device(Fault::Counter(e))
    }
}
/// Batched subsystem sleep collector for a common SMEM mapping.
#[must_use]
pub struct Controller<'a> {
    state: State,
    slots: &'a mut [Slot],
    config: Config,
    mapping: Option<(BusAddr, usize)>,
}
impl<'a> Controller<'a> {
    /// Validate a nonempty set of independently identified records.
    pub fn new(slots: &'a mut [Slot], config: Config) -> Result<Self> {
        if config.frequency == 0 {
            return Err(Error::Invalid(Invalid::Frequency));
        }
        if slots.is_empty() {
            return Err(Error::Invalid(Invalid::Empty));
        }
        for (i, v) in slots.iter().enumerate() {
            let b = v.binding;
            if slots[..i]
                .iter()
                .any(|p| p.binding.source == b.source || p.binding.overlaps(b))
            {
                return Err(Error::Invalid(Invalid::Duplicate));
            }
        }
        for slot in slots.iter_mut() {
            *slot = Slot::new(slot.binding);
        }
        Ok(Self {
            state: State::Attached,
            slots,
            config,
            mapping: None,
        })
    }
    /// Current acquisition lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Inspect the latest committed observations in binding order.
    pub fn slots(&self) -> &[Slot] {
        self.slots
    }
    /// Retrieve the latest sample by partition and item number.
    pub fn sample(&self, source: Source) -> Option<Sample> {
        self.slots
            .iter()
            .find(|s| s.binding.source == source)?
            .sample
    }
    /// Validate all payload extents before any DMA access.
    pub fn start(
        &mut self,
        h: &(impl Diag + ?Sized),
        memory: &(impl DmaBuffer + ?Sized),
    ) -> Result<()> {
        if self.state == State::Running {
            return Err(STATE);
        }
        if memory
            .bus_addr()
            .0
            .checked_add(memory.len() as u64)
            .is_none()
            || self.slots.iter().any(|v| !v.binding.fits(memory.len()))
        {
            return Err(MAPPING);
        }
        self.mapping = Some((memory.bus_addr(), memory.len()));
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Discard history after an independently observed processor restart.
    pub fn invalidate(&mut self, source: Source) -> Result<()> {
        if self.state != State::Running {
            return Err(STATE);
        }
        let slot = self
            .slots
            .iter_mut()
            .find(|v| v.binding.source == source)
            .ok_or(Error::Invalid(Invalid::Source))?;
        *slot = Slot::new(slot.binding);
        Ok(())
    }
    fn first(
        &mut self,
        h: &(impl Barrier + ?Sized),
        mem: &(impl DmaBuffer + ?Sized),
    ) -> Result<()> {
        for slot in &mut *self.slots {
            slot.candidate = Some(acquire(h, mem, slot.binding.offset).ok_or(MAPPING)?);
        }
        Ok(())
    }
    fn unchanged(
        &self,
        h: &(impl Barrier + ?Sized),
        mem: &(impl DmaBuffer + ?Sized),
    ) -> Result<bool> {
        for slot in &*self.slots {
            let value = acquire(h, mem, slot.binding.offset).ok_or(MAPPING)?;
            if slot.candidate != Some(value) {
                return Ok(false);
            }
        }
        Ok(true)
    }
    fn commit(&mut self, tick: u64) -> Result<()> {
        for slot in &mut *self.slots {
            let record = slot.candidate.ok_or(MAPPING)?;
            let observation = record.observe(tick).ok_or(TIMELINE)?;
            let total = duration(observation.asleep, self.config.frequency).ok_or(TIMELINE)?;
            let change = Change::between(slot.sample.map(|v| v.observation), observation);
            slot.prepared = Some(Sample {
                record,
                observation,
                total,
                change,
            });
        }
        for slot in &mut *self.slots {
            slot.sample = slot.prepared.take();
            slot.candidate = None;
        }
        Ok(())
    }
    /// Read all records, sample the timer and re-read all records.
    /// Retry the complete batch on disagreement. The timer callback may
    /// be invoked more than once and must use the firmware tick domain.
    pub async fn collect(
        &mut self,
        h: &(impl Hal + ?Sized),
        mem: &(impl DmaBuffer + ?Sized),
        mut counter: impl FnMut() -> core::result::Result<u64, Kind>,
    ) -> Result<u64> {
        if self.state != State::Running {
            return Err(STATE);
        }
        if self.mapping != Some((mem.bus_addr(), mem.len())) {
            return Err(MAPPING);
        }
        let mut wait = Paced::start(h, Wait::Stable, self.config.stable);
        loop {
            self.first(h, mem)?;
            h.fence(Fence::Full);
            let tick = counter().map_err(timer)?;
            h.fence(Fence::Full);
            if self.unchanged(h, mem)? {
                self.commit(tick)?;
                return wait.ready(Ok(tick));
            }
            wait.not_yet(tick).await?;
        }
    }
    /// Detach the mapping and clear all previous baselines.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        self.mapping = None;
        for v in &mut *self.slots {
            *v = Slot::new(v.binding);
        }
        enter(h, &mut self.state, State::Stopped);
    }
}
