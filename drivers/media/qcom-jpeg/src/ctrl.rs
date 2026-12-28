//! Reset, passes and abort. Linux `cam_jpeg_enc_core.c`,
//! `cam_jpeg_dma_core.c` and `cam_jpeg_process_next_hw_update()`.
use crate::{Block, Error, Fault, Invalid, Program, Result, Timeouts, Wait, regs as r, wire::Row};
use hw::{Bound, Diag, DmaBuffer, Fence, Mmio, Reg, Sleep, lifecycle::enter, wait};

/// Lifecycle of a block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware access yet.
    Attached,
    /// Waiting for the reset acknowledgment.
    Resetting,
    /// Reset and empty. The only state that takes a program.
    Ready,
    /// A pass runs and the hardware owns its buffers.
    Running,
    /// The scaler DMA finished and drains through a reset.
    Settling,
    /// The last pass ended. A new one needs [`Controller::prepare`].
    Idle,
    /// Stopping a pass.
    Aborting,
    /// An error, buffers retained.
    Failed,
    /// Removed.
    Gone,
}
hw::staged! {
    State{Attached=>Attached,Resetting=>Reset,Ready=>Configured,Running=>Running,Settling=>Running,Idle=>Stopped,Aborting=>Reset,Failed=>Failed,Gone=>Failed,}
}

/// Source and destination of one pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Buffers<D> {
    /// Picture that the block reads.
    pub source: D,
    /// Stream or picture that it writes.
    pub target: D,
}
/// A finished pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Finished<D> {
    /// The buffers, owned by the CPU again.
    pub buffers: Buffers<D>,
    /// Encoded bytes. The scaler does not report a size.
    pub bytes: Option<u32>,
}

/// Acknowledged interrupt status.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq(pub u32);
/// Mapping for the interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    block: Block,
}
impl<M: Mmio> IrqHandle<M> {
    /// Sample and acknowledge.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, &self.block.row())
    }
}
#[inline]
fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn take(m: &impl Mmio, row: &Row) -> Result<Irq> {
    let status = read(m, row.status)?;
    if status != 0 {
        m.write(row.clear, status);
    }
    Ok(Irq(status))
}

/// One JPEG encoder or scaler DMA.
pub struct Controller<M, D> {
    regs: M,
    block: Block,
    timeouts: Timeouts,
    state: State,
    version: Option<u32>,
    active: Option<Buffers<D>>,
    finished: Option<Finished<D>>,
}
impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach a register window. Touches nothing.
    pub fn new(regs: M, block: Block, timeouts: Timeouts) -> Result<Self> {
        if !timeouts.valid() {
            return Err(Invalid::Interval.into());
        }
        Ok(Self {
            regs,
            block,
            timeouts,
            state: State::Attached,
            version: None,
            active: None,
            finished: None,
        })
    }
    /// Lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Which block this is.
    #[must_use]
    pub const fn block(&self) -> Block {
        self.block
    }
    /// Raw version word after the first [`Self::prepare`].
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Interrupt side.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            block: self.block,
        }
    }
    /// Buffers left inside after a removal or before a drop. While a pass
    /// may still run, use [`Self::abort`] or cut the block off its memory
    /// first.
    pub fn into_buffers(self) -> Option<Buffers<D>> {
        self.active.or(self.finished.map(|f| f.buffers))
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let to = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, to);
        e
    }
    fn expect(&self, states: &[State]) -> Result<()> {
        match self.state {
            State::Gone => Err(Error::Gone),
            s if states.contains(&s) => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Poll for `bit`, acknowledging everything on the way.
    async fn acknowledge<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        site: Wait,
        bit: u32,
        bound: Bound,
    ) -> Result<u32> {
        let row = self.block.row();
        let mut seen = 0;
        wait::until(h, site, bound, || match take(&self.regs, &row) {
            Ok(irq) => {
                seen |= irq.0;
                (seen & bit != 0).then_some(Ok(seen))
            }
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let row = self.block.row();
        self.version = Some(read(&self.regs, row.version)?);
        enter(h, &mut self.state, State::Resetting);
        self.regs.write(row.mask, 0);
        self.regs.write(row.clear, u32::MAX);
        self.regs.write(row.mask, u32::MAX);
        self.regs.write(row.reset, row.reset_all);
        self.acknowledge(h, Wait::Reset, row.reset_done, self.timeouts.control)
            .await
            .map(drop)
    }
    /// Reset the block before a pass. Each pass needs one, as in Linux
    /// `cam_jpeg_process_next_hw_update()`. Synchronize the interrupt
    /// line: this consumes the status itself. A dropped or failed call may
    /// be repeated.
    pub async fn prepare<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.expect(&[
            State::Attached,
            State::Resetting,
            State::Ready,
            State::Idle,
            State::Failed,
        ])?;
        if self.active.is_some() || self.finished.is_some() {
            return Err(Invalid::State.into());
        }
        self.reset(h).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Write a program from the CPU. With a command dispatcher submit
    /// [`Program::commands`] there instead and wait for its ticket.
    pub fn load(&self, program: &Program<'_>) -> Result<()> {
        self.expect(&[State::Ready])?;
        for &[offset, value] in program.writes() {
            self.regs.write(Reg::<u32>::new(offset as usize), value);
        }
        Ok(())
    }
    /// Start the loaded pass. The driver keeps the buffers, whose
    /// addresses the program contains, until the pass is over. On an
    /// error it hands them back.
    pub fn launch<H: Diag + hw::Barrier + ?Sized>(
        &mut self,
        h: &H,
        buffers: Buffers<D>,
    ) -> core::result::Result<(), (Error, Buffers<D>)> {
        if let Err(e) = self.expect(&[State::Ready]) {
            return Err((e, buffers));
        }
        if buffers.source.is_empty() || buffers.target.is_empty() {
            return Err((Invalid::Buffer.into(), buffers));
        }
        buffers.source.sync_for_device(0, buffers.source.len());
        buffers.target.sync_for_device(0, buffers.target.len());
        let row = self.block.row();
        self.regs.write(row.mask, row.running);
        h.fence(Fence::DmaWrite);
        self.active = Some(buffers);
        enter(h, &mut self.state, State::Running);
        self.regs.write(row.command, 1);
        Ok(())
    }
    /// Consume an acknowledged status. Returns whether the pass is over,
    /// then take the result with [`Self::finish`]. The scaler DMA goes
    /// through a reset before it is, so its first interrupt returns
    /// `false`.
    #[inline]
    pub fn on_irq<H: Diag + hw::Barrier + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<bool> {
        self.expect(&[State::Running, State::Settling])?;
        let row = self.block.row();
        if irq.0 & row.errors != 0 {
            return Err(self.fail(h, Fault::Pass(irq.0 & row.errors).into()));
        }
        if irq.0 & row.stop_done != 0 {
            return Err(self.fail(h, Fault::Unexpected(irq.0).into()));
        }
        match (self.state, self.block) {
            (State::Running, Block::Encoder) if irq.0 & row.done != 0 => {
                let bytes = read(&self.regs, r::ENC_SIZE).map_err(|e| self.fail(h, e))?;
                self.complete(h, Some(bytes));
                return Ok(true);
            }
            (State::Running, Block::Dma) if irq.0 & row.done != 0 => {
                // linux: cam_jpeg_dma_irq()
                enter(h, &mut self.state, State::Settling);
                self.regs.write(row.reset, row.reset_all);
            }
            (State::Settling, _) if irq.0 & row.reset_done != 0 => {
                self.complete(h, None);
                return Ok(true);
            }
            _ => {}
        }
        Ok(false)
    }
    fn complete<H: Diag + hw::Barrier + ?Sized>(&mut self, h: &H, bytes: Option<u32>) {
        h.fence(Fence::DmaRead);
        if let Some(buffers) = self.active.take() {
            buffers.target.sync_for_cpu(0, buffers.target.len());
            self.finished = Some(Finished { buffers, bytes });
        }
        enter(h, &mut self.state, State::Idle);
    }
    /// Take the buffers of a finished pass.
    pub fn finish(&mut self) -> Option<Finished<D>> {
        self.finished.take()
    }
    /// [`Self::on_irq`] without an interrupt handler.
    #[inline]
    pub fn poll<H: Diag + hw::Barrier + ?Sized>(&mut self, h: &H) -> Result<bool> {
        self.expect(&[State::Running, State::Settling])?;
        let irq = take(&self.regs, &self.block.row()).map_err(|e| self.fail(h, e))?;
        self.on_irq(h, irq)
    }
    /// Poll until the pass is over. A timeout leaves it running.
    pub async fn wait<H: Sleep + Diag + hw::Barrier + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<Finished<D>> {
        if self.finished.is_none() {
            wait::until(h, Wait::Pass, self.timeouts.pass, || match self.poll(h) {
                Ok(false) => None,
                r => Some(r),
            })
            .await??;
        }
        self.finish().ok_or_else(|| Invalid::State.into())
    }
    /// Stop a pass and return its buffers. A block that does not answer is
    /// reset. If that fails too, the buffers stay inside: the block may
    /// still write to them. Repeat the call after a dropped future.
    pub async fn abort<H: Sleep + Diag + hw::Barrier + ?Sized>(
        &mut self,
        h: &H,
    ) -> Result<Option<Buffers<D>>> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.active.is_some() {
            let row = self.block.row();
            enter(h, &mut self.state, State::Aborting);
            self.regs.write(row.command, row.stop);
            match self
                .acknowledge(h, Wait::Stop, row.stop_done, self.timeouts.control)
                .await
            {
                Ok(_) => {}
                Err(Error::Gone) => return Err(self.fail(h, Error::Gone)),
                Err(_) => self.reset(h).await.map_err(|e| self.fail(h, e))?,
            }
            self.complete(h, None);
        }
        Ok(self.finished.take().map(|f| f.buffers))
    }
}
