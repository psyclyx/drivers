//! Observable DMA channel for peripheral client tests. Models the
//! cursor and completion boundaries without dereferencing payloads.
#![forbid(unsafe_code)]
use dma::{Channel, Direction, Peripheral, Transfer};
use hw::{BusAddr, Hal, Kind, Segment};
pub mod bam;

/// A recorded provider action.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// A transfer was submitted.
    Start {
        /// Whether the transfer repeats.
        cyclic: bool,
        /// Fixed endpoint, absent on a memory copy.
        peripheral: Option<(Direction, Peripheral)>,
        /// Single-pass length.
        bytes: u64,
    },
    /// The engine stopped.
    Stop,
}
/// A DMA channel whose progress is driven by [`Model::advance`].
#[derive(Default)]
pub struct Model {
    memory: Vec<Segment>,
    active: bool,
    cyclic: bool,
    total: u64,
    period: u64,
    offset: u64,
    log: Vec<Action>,
    error: Option<Kind>,
    gone: bool,
    latency: core::time::Duration,
}
impl Model {
    /// Delay before each start or stop takes effect, zero by default.
    pub const fn set_latency(&mut self, latency: core::time::Duration) {
        self.latency = latency;
    }
    /// Record of successful operations.
    #[must_use]
    pub fn actions(&self) -> &[Action] {
        &self.log
    }
    /// Whether the device can access the payload.
    #[must_use]
    pub const fn active(&self) -> bool {
        self.active
    }
    /// Fail the next start or stop.
    pub const fn inject(&mut self, fault: Kind) {
        self.error = Some(fault);
    }
    /// Permanent removal.
    pub const fn vanish(&mut self) {
        self.gone = true;
    }
    fn check(&mut self) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        self.error.take().map_or(Ok(()), Err)
    }
    /// Advance an active transfer. Return the number of crossed periods
    /// or one at the end of a finite transfer.
    pub fn advance(&mut self, bytes: u32) -> Result<u64, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if !self.active {
            return Err(Kind::Invalid);
        }
        let next = self
            .offset
            .checked_add(u64::from(bytes))
            .ok_or(Kind::Invalid)?;
        if self.cyclic {
            let periods = next / self.period - self.offset / self.period;
            self.offset = next % self.total;
            Ok(periods)
        } else {
            self.offset = next.min(self.total);
            self.active = self.offset < self.total;
            Ok(u64::from(!self.active))
        }
    }
}
impl Channel for Model {
    type Error = Kind;
    async fn start<H: Hal + ?Sized>(&mut self, h: &H, transfer: Transfer<'_>) -> Result<(), Kind> {
        hw::wait::delay(h, self.latency).await;
        self.check()?;
        if self.active {
            return Err(Kind::Invalid);
        }
        self.total = transfer.validate().map_err(|e| e.kind())?;
        self.offset = 0;
        self.cyclic = false;
        self.memory.clear();
        let peripheral = match transfer {
            Transfer::Copy { source, .. } => {
                self.memory.push(source);
                None
            }
            Transfer::Scatter {
                peripheral,
                direction,
                segments,
            } => {
                self.memory.extend_from_slice(segments);
                Some((direction, peripheral))
            }
            Transfer::Cyclic {
                peripheral,
                direction,
                ring,
            } => {
                self.memory.push(ring.buffer);
                self.cyclic = true;
                self.period = u64::from(ring.period);
                Some((direction, peripheral))
            }
        };
        self.active = true;
        self.log.push(Action::Start {
            cyclic: self.cyclic,
            peripheral,
            bytes: self.total,
        });
        Ok(())
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<(), Kind> {
        hw::wait::delay(h, self.latency).await;
        self.check()?;
        if self.active {
            self.log.push(Action::Stop);
        }
        self.active = false;
        Ok(())
    }
    fn position(&self) -> Result<BusAddr, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if !self.active {
            return Err(Kind::Invalid);
        }
        let mut n = self.offset;
        for s in &self.memory {
            if n < u64::from(s.len) {
                return Ok(s.addr.offset(n));
            }
            n -= u64::from(s.len);
        }
        Err(Kind::Invalid)
    }
}

/// A bank of individually driven channel models. [Model::advance] on
/// one channel does not acknowledge completion on another.
pub struct Bank<const N: usize> {
    channels: [Model; N],
    claimed: [bool; N],
    notified: [bool; N],
}
impl<const N: usize> Default for Bank<N> {
    fn default() -> Self {
        Self {
            channels: core::array::from_fn(|_| Model::default()),
            claimed: [false; N],
            notified: [false; N],
        }
    }
}
impl<const N: usize> Bank<N> {
    /// Control and observe the selected endpoint.
    pub fn channel(&mut self, id: usize) -> &mut Model {
        &mut self.channels[id]
    }
}
impl<const N: usize> dma::Finite for Bank<N> {
    type Id = usize;
    type Error = Kind;
    fn idle(&self, id: usize) -> Result<bool, Kind> {
        let model = self.channels.get(id).ok_or(Kind::Invalid)?;
        if model.gone {
            return Err(Kind::Gone);
        }
        Ok(!self.claimed[id] && !model.active)
    }
    async fn queue<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        id: usize,
        direction: Direction,
        peripheral: Peripheral,
        buffer: Segment,
    ) -> Result<(), Kind> {
        if !self.idle(id)? {
            return Err(Kind::Invalid);
        }
        self.claimed[id] = true;
        self.notified[id] = false;
        h.fence(hw::Fence::DmaWrite);
        self.channels[id]
            .start(
                h,
                Transfer::Scatter {
                    direction,
                    peripheral,
                    segments: &[buffer],
                },
            )
            .await
    }
    fn poll(
        &mut self,
        h: &(impl hw::Barrier + hw::Diag + ?Sized),
        id: usize,
    ) -> Result<bool, Kind> {
        let model = self.channels.get_mut(id).ok_or(Kind::Invalid)?;
        if !self.claimed[id] || self.notified[id] {
            return Err(Kind::Invalid);
        }
        model.check()?;
        if model.active {
            return Ok(false);
        }
        self.notified[id] = true;
        h.fence(hw::Fence::DmaRead);
        Ok(true)
    }
    async fn halt<H: Hal + ?Sized>(&mut self, h: &H, id: usize) -> Result<(), Kind> {
        let channel = self.channels.get_mut(id).ok_or(Kind::Invalid)?;
        if self.claimed[id] {
            channel.stop(h).await?;
            self.claimed[id] = false;
        }
        Ok(())
    }
}
