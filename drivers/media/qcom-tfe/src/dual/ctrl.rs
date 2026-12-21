//! Paired lifecycle. Linux `cam_tfe_hw_mgr.c` starts the right split
//! before the left. The paired master is the frame clock source.
use super::{Config, Side};
use crate::arena::{Arena, Attach, Bases, Secure};
use crate::{Controller as Engine, Error, Fault, Invalid, Metrics, Outputs, Result, State, tuning};
use hw::{Diag, DmaBuffer, Mmio, Sleep};

/// No second DMA mapping is created. The secondary programs the common
/// bus base, and the primary alone handles coherency and leases.
pub(super) struct Secondary;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Identity {
    base: Bases,
    epoch: u64,
    pub(super) outputs: Outputs,
}

/// Two hardware frontends with one frame queue.
pub struct Controller<L, R, D> {
    pub(super) left: Engine<L, D>,
    pub(super) right: Engine<R, Secondary>,
    epoch: u64,
}

fn both(left: Result<()>, right: Result<()>) -> Result<()> {
    if left == Err(Error::Gone) || right == Err(Error::Gone) {
        Err(Error::Gone)
    } else {
        left.and(right)
    }
}

impl<L: Mmio, R: Mmio, D: DmaBuffer> Controller<L, R, D> {
    /// Bind independently mapped frontends and one arena, without MMIO.
    pub fn new(left: L, right: R, arena: D, cfg: &Config) -> Result<Self> {
        let layout = cfg.layout()?;
        let left = Engine::mapped(left, arena, &cfg.left, &layout.left)?;
        Ok(Self::pair(left, right, cfg, &layout))
    }
}

impl<L: Mmio, R: Mmio, T, D: DmaBuffer, W: Copy + Into<hw::Segment>>
    Controller<L, R, Secure<T, D, W>>
{
    /// Coordinate two frontends over one protected image ring. Ordinary
    /// statistics use a separate allocation owned by the same lease.
    pub fn secure(
        left: L,
        right: R,
        arena: Secure<T, D, W>,
        cfg: &Config,
    ) -> Attach<Self, Secure<T, D, W>> {
        let bind = cfg
            .secure_layout()
            .and_then(|layout| Ok((layout, arena.bind(&layout.left)?)));
        match bind {
            Ok((layout, base)) => {
                let left = Engine::from_parts(left, arena, &cfg.left, &layout.left, base);
                Ok(Self::pair(left, right, cfg, &layout))
            }
            Err(error) => Err((error, arena)),
        }
    }
}

impl<L: Mmio, R: Mmio, D: Arena> Controller<L, R, D> {
    fn pair(left: Engine<L, D>, right: R, cfg: &Config, layout: &super::Layout) -> Self {
        let right = Engine::from_parts(right, Secondary, &cfg.right, &layout.right, left.base);
        Self {
            left,
            right,
            epoch: 0,
        }
    }

    /// Observed states in left, right order. After a cancelled transition
    /// one side may be running. Stop both before another start.
    #[must_use]
    pub const fn states(&self) -> [State; 2] {
        [self.left.state(), self.right.state()]
    }
    /// Static configuration, including the counterpart's index.
    #[must_use]
    pub const fn config(&self, side: Side) -> &crate::Config {
        match side {
            Side::Left => self.left.config(),
            Side::Right => self.right.config(),
        }
    }
    /// Register fields for one side and its offsets in the shared arena.
    #[must_use]
    pub const fn layout(&self, side: Side) -> &crate::Layout {
        match side {
            Side::Left => self.left.layout(),
            Side::Right => self.right.layout(),
        }
    }
    pub(super) fn identity(&self) -> Identity {
        Identity {
            base: self.left.base,
            epoch: self.epoch,
            outputs: self.left.layout.outputs,
        }
    }
    pub(super) fn ready(&self) -> Result<()> {
        both(self.left.ready(), self.right.ready())
    }
    pub(super) fn fault(&mut self, h: &(impl Diag + ?Sized), left: Error, right: Error) -> Error {
        let a = self.left.fail(h, left);
        let b = self.right.fail(h, right);
        if b == Error::Gone || a == Error::Device(Fault::Peer) {
            b
        } else {
            a
        }
    }

    /// Start the secondary, then the primary. If a reset is interrupted,
    /// use [Self::stop] before retrying.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let states = self.states();
        if states.contains(&State::Gone) {
            return Err(Error::Gone);
        }
        if !states
            .iter()
            .all(|s| matches!(s, State::Attached | State::Stopped))
        {
            return Err(Invalid::State.into());
        }
        self.epoch = self.epoch.checked_add(1).ok_or(Invalid::Exhausted)?;
        self.right.start(h).await?;
        if let Err(e) = self.left.start(h).await {
            return both(Err(e), self.right.stop(h).await);
        }
        Ok(())
    }
    /// Validate both sets of trusted IQ parameters before any write.
    /// The next frame update commits the changes.
    pub fn tune(&mut self, [left, right]: [&[[u32; 2]]; 2]) -> Result<()> {
        self.ready()?;
        if !self.left.idle() {
            return Err(Invalid::Busy.into());
        }
        tuning::validate(left)?;
        tuning::validate(right)?;
        self.right.write_tuning(right);
        self.left.write_tuning(left);
        Ok(())
    }
    /// Read one side's diagnostic counters while powered.
    pub fn metrics(&self, side: Side) -> Result<Metrics> {
        self.ready()?;
        match side {
            Side::Left => self.left.metrics(),
            Side::Right => self.right.metrics(),
        }
    }
    /// Reset both sides, attempting the secondary even if the first
    /// reset fails. Retain the mapping through any incomplete stop.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let left = self.left.stop_hw(h).await;
        both(left, self.right.stop_hw(h).await)?;
        self.left.frames.reset();
        Ok(())
    }
    /// Invalidate old leases and interrupt handles and restart the pair.
    /// Quiesce traffic, command dispatch, IRQ and CPU consumers first.
    pub async fn recover(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.stop(h).await?;
        self.start(h).await
    }
    /// Recover the unique arena after quiescing both masters.
    pub fn into_buffers(self) -> D {
        self.left.into_buffers()
    }
}
