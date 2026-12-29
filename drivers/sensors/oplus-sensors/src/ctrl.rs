//! Shared-memory ownership, publication and snapshot acquisition.
use crate::{
    Error, Fault, Invalid, Result, Wait,
    error::{MEMORY, STATE},
    feedback::{self, Record as Entry},
    layout::{self, Profile},
    sm8850,
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, DmaBytes, Fence, Hal,
    lifecycle::enter,
    time::{ms, us},
};
use rpmh_stats::Record;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No firmware access yet.
    Attached,
    /// Receiving firmware notifications.
    Running,
    /// Host access quiesced.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Host sampling policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum wait for two equal RPMh reads.
    pub master: Bound,
}

impl Timeouts {
    /// Host bound for sampling a live record with no generation counter.
    pub const LINUX: Self = Self {
        master: Bound::new(ms(4), us(50)),
    };
}
/// Shared-memory controller policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// RPMh sampling limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Standard sampling policy.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
    };
}
/// A feedback count captured while a particular SSC session is live.
/// Queue this alongside the embedding's ownership of the firmware item.
/// A notification does not pin the item or suppress same-boot duplicates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notification {
    generation: u64,
    count: usize,
}
impl Notification {
    /// Number of published entries.
    pub const fn count(self) -> usize {
        self.count
    }
    /// Host session in which the notification was captured.
    pub const fn generation(self) -> u64 {
        self.generation
    }
}
/// Host-side SSC state. This object retains no borrowed DMA views.
#[must_use]
pub struct Controller {
    state: State,
    generation: u64,
    config: Config,
}
impl Controller {
    /// Construct without reading or publishing shared state.
    pub const fn new(config: Config) -> Self {
        Self {
            state: State::Attached,
            generation: 0,
            config,
        }
    }
    /// Current session stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last successful start or listen on this controller. Discard
    /// queued notifications when replacing the controller itself.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    fn next(&self) -> Result<u64> {
        if self.state == State::Running {
            return Err(STATE);
        }
        self.generation
            .checked_add(1)
            .ok_or(Error::Invalid(Invalid::Generation))
    }
    fn commit(&mut self, h: &(impl Diag + ?Sized), generation: u64) {
        self.generation = generation;
        enter(h, &mut self.state, State::Running);
    }
    /// Publish the complete validated descriptor table. The caller must
    /// keep firmware from reading the region until this returns successfully.
    /// linux: oplus_devinfo_probe and oplus_sensor_parse_dts.
    pub fn start<H: Barrier + Diag + ?Sized, D: DmaBuffer + ?Sized>(
        &mut self,
        h: &H,
        item: &mut D,
        profile: Profile<'_>,
    ) -> Result<()> {
        let generation = self.next()?;
        profile.write(item)?;
        item.sync_for_device(0, layout::BYTES);
        h.fence(Fence::DmaWrite);
        self.commit(h, generation);
        Ok(())
    }
    /// The same with the table of SM8850.
    pub fn start_sm8850<H: Barrier + Diag + ?Sized, D: DmaBuffer + ?Sized>(
        &mut self,
        h: &H,
        item: &mut D,
        profile: sm8850::Profile<'_>,
    ) -> Result<()> {
        let generation = self.next()?;
        profile.write(item)?;
        item.sync_for_device(0, sm8850::BYTES);
        h.fence(Fence::DmaWrite);
        self.commit(h, generation);
        Ok(())
    }
    /// Attach to an already configured service. No memory is modified.
    pub fn listen<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let generation = self.next()?;
        self.commit(h, generation);
        Ok(())
    }
    /// Capture an out-of-band feedback count before queuing work.
    #[inline]
    pub fn notify(&self, count: usize) -> Result<Notification> {
        if self.state != State::Running {
            return Err(STATE);
        }
        feedback::span(count)?;
        Ok(Notification {
            generation: self.generation,
            count,
        })
    }
    /// Copy a queued delivery after verifying that it belongs to this
    /// live session. Stale work fails without synchronizing the item.
    #[inline]
    pub fn receive_checked<'a, B: Barrier + ?Sized, D: DmaBuffer + ?Sized, E: Entry>(
        &self,
        h: &B,
        item: &D,
        notice: Notification,
        out: &'a mut [E],
    ) -> Result<&'a [E]> {
        if self.state != State::Running || notice.generation != self.generation {
            return Err(Error::Gone);
        }
        self.receive(h, item, notice.count, out)
    }
    /// Copy the published prefix of the feedback item to host-owned
    /// storage. The count comes from an out-of-band notification. The type
    /// of `out` selects the record, [`feedback::Event`] or [`sm8850::Event`].
    /// linux: adsp_notify_store, read_data_from_share_mem.
    #[inline]
    pub fn receive<'a, B: Barrier + ?Sized, D: DmaBuffer + ?Sized, E: Entry>(
        &self,
        h: &B,
        item: &D,
        count: usize,
        out: &'a mut [E],
    ) -> Result<&'a [E]> {
        if self.state != State::Running {
            return Err(STATE);
        }
        feedback::span(count)?;
        let bytes = count * E::BYTES;
        if item.len() < bytes {
            return Err(MEMORY);
        }
        let events = out
            .get_mut(..count)
            .ok_or(Error::Invalid(Invalid::Storage))?;
        if count != 0 {
            item.sync_for_cpu(0, bytes);
            h.fence(Fence::DmaRead);
            let src = DmaBytes(item);
            for (index, event) in events.iter_mut().enumerate() {
                *event = E::read(&src, index).ok_or(Error::Device(Fault::Length))?;
            }
        }
        Ok(events)
    }
    /// Read two equal complete records. This detects a concurrent change
    /// between samples. The producer supplies no atomic sequence field.
    /// Sample the corresponding architectural counter after this call.
    pub async fn master<H: Hal + ?Sized, D: DmaBuffer + ?Sized>(
        &self,
        h: &H,
        item: &D,
    ) -> Result<Record> {
        if self.state != State::Running {
            return Err(STATE);
        }
        qcom_sleep_stats::stable(h, item, 0, Wait::Master, self.config.timeouts.master)
            .await?
            .ok_or(MEMORY)
    }
    /// Stop issuing host accesses. The caller retires the remote separately
    /// before reusing shared storage.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state != State::Stopped {
            enter(h, &mut self.state, State::Stopped);
        }
    }
}
