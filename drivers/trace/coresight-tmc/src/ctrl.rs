//! Programming, capture and quiescence for one TMC.
use crate::{
    Caps, Capture, Config, Fault, Invalid, Kind, Mode, Profile, Result, Status, Storage,
    Unsupported, Wait,
    error::access,
    regs::{
        ARCACHE, AXI_MASK, CAPT_EN, FIFO, FLUSHMAN, FULL, READY, STOP_ON_FLUSH, TMC_AXICTL,
        TMC_BUFWM, TMC_CTL, TMC_DBAHI, TMC_DBALO, TMC_FFCR, TMC_MODE, TMC_RRD, TMC_RRP, TMC_RRPHI,
        TMC_RSZ, TMC_RWP, TMC_RWPHI, TMC_STS, TMC_TRG,
    },
    storage::Layout,
    wire,
};
use coresight::{
    Component, checked, read,
    regs::{AUTHSTATUS, DEVID},
};
use hw::{
    AmbaId, Barrier, Bound, DmaBuffer, Fence, Field, Hal, Mmio, Reg, dma::HostDma,
    lifecycle::enter, wait,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapping and buffers attached.
    Attached,
    /// Claiming and configuring the TMC.
    Starting,
    /// Capture or FIFO enabled.
    Running,
    /// Waiting for trace and writes to finish.
    Flushing,
    /// Frozen with a readable snapshot.
    Frozen,
    /// Stopping capture or releasing the claim.
    Stopping,
    /// Retain buffers and retry stop.
    Failed,
    /// Safe to reuse or release memory.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Flushing => Running,
        Frozen => Configured,
        Stopping => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
// Keep the DMA obligation separate from the public lifecycle. An
// interrupted wait resumes without reissuing a manual flush.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    Idle,
    Published,
    Requested,
    Ready,
}

/// A trace memory controller with a fixed set of DMA mappings.
pub struct Controller<'a, M, D = HostDma<[u8; 0]>> {
    block: Component<M>,
    cfg: Config,
    storage: Storage<'a, D>,
    state: State,
    step: Step,
    synced: bool,
    capacity: usize,
    pointer_bits: u8,
    cursor: usize,
    left: usize,
    snapshot: Option<Capture>,
}
impl<M: Mmio> Controller<'static, M> {
    /// Bind an ETB or ETF. No MMIO.
    pub fn new(m: M, cfg: Config) -> Self {
        Self::bind(m, cfg, Storage::Internal)
    }
    /// Route ETR writes to a peer peripheral. The caller authorizes
    /// the aperture and keeps that consumer ready until stop. No CPU
    /// mapping is created or cleared. Only the peer may consume data.
    pub fn peer(m: M, cfg: Config, aperture: hw::Segment) -> Result<Self> {
        Self::external(m, cfg, Storage::Peer(aperture))
    }
}
impl<'a, M: Mmio, D: DmaBuffer> Controller<'a, M, D> {
    /// Bind a flat, peer or scatter/gather ETR. No MMIO.
    pub fn external(m: M, cfg: Config, storage: Storage<'a, D>) -> Result<Self> {
        if matches!(storage, Storage::Internal) || cfg.mode != Mode::Circular {
            return Err(Invalid::Mode.into());
        }
        if cfg.burst > 15 {
            return Err(Invalid::Burst.into());
        }
        Ok(Self::bind(m, cfg, storage))
    }
    fn bind(m: M, cfg: Config, storage: Storage<'a, D>) -> Self {
        Self {
            block: Component::new(m),
            cfg,
            storage,
            state: State::Attached,
            step: Step::Idle,
            synced: false,
            capacity: 0,
            pointer_bits: 0,
            cursor: 0,
            left: 0,
            snapshot: None,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Inspect the device before claiming or providing data.
    pub fn identify(&self) -> Result<Caps> {
        let m = self.block.regs();
        let id = match self.cfg.identity {
            Some(id) => id,
            None => AmbaId::identify(m)?,
        };
        let caps = Caps::decode(id, read(m, DEVID).map_err(access)?)?;
        if caps.kind == Kind::Etr && read(m, AUTHSTATUS).map_err(access)? & 3 != 3 {
            return Err(Unsupported::Access.into());
        }
        Ok(caps)
    }
    /// Read the current status without changing capture state.
    pub fn status(&self) -> Result<Status> {
        Ok(Status::decode(
            read(self.block.regs(), TMC_STS).map_err(access)?,
        ))
    }
    /// Consume the driver after a successful stop, or return it for recovery.
    #[allow(
        clippy::result_large_err,
        reason = "An error must retain the controller and pinned DMA mappings without allocation"
    )]
    pub fn into_buffers(self) -> core::result::Result<Storage<'a, D>, Self> {
        if matches!(self.state, State::Stopped | State::Attached) {
            Ok(self.storage)
        } else {
            Err(self)
        }
    }
    /// Claim, wait for idle, initialize the buffer and enable capture.
    /// If this future is dropped, call [`Self::stop`] before retrying.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<Caps> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        let result = self.configure(h).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    async fn configure(&mut self, h: &(impl Hal + ?Sized)) -> Result<Caps> {
        let caps = self.identify()?;
        if self.cfg.mode == Mode::Fifo && caps.kind != Kind::Etf
            || self.cfg.profile.exynos()
                && self.cfg.mode == Mode::Circular
                && caps.kind != Kind::Etr
        {
            return Err(Invalid::Mode.into());
        }
        let sram = if caps.kind == Kind::Etr {
            0
        } else {
            (read(self.block.regs(), TMC_RSZ).map_err(access)? as usize)
                .checked_mul(4)
                .ok_or(Invalid::Size)?
        };
        let layout = self.storage.layout(caps, sram)?;
        if caps.kind == Kind::Etr {
            self.cfg.axi(caps, 0, layout.table)?;
        }
        self.capacity = layout.bytes;
        self.pointer_bits = caps.address_bits;
        self.block.claim(h).map_err(access)?;
        let m = self.block.regs();
        if read(m, TMC_CTL).map_err(access)? & CAPT_EN != 0 {
            return Err(Fault::Busy.into());
        }
        ready(m, h, self.cfg.timeouts.ready).await?;
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        if read(m, TMC_CTL).map_err(access)? & CAPT_EN != 0 {
            return Err(Fault::Busy.into());
        }
        program(m, caps, layout, self.cfg)?;
        self.storage.prepare()?;
        self.synced = false;
        g.verify().map_err(access)?;
        self.step = Step::Published;
        h.fence(Fence::DmaWrite);
        checked(m, TMC_CTL, CAPT_EN, CAPT_EN).map_err(access)?;
        g.verify().map_err(access)?;
        Ok(caps)
    }
    // linux: tmc_flush_and_stop. On retry inspect the pending flush
    // completion first. A trigger may have already stopped the formatter.
    async fn quiesce(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.step == Step::Idle {
            return Ok(());
        }
        self.block.verify().map_err(access)?;
        let m = self.block.regs();
        if self.step == Step::Published {
            if read(m, TMC_STS).map_err(access)? & READY != 0 {
                self.step = Step::Ready;
            } else {
                let g = self.block.access(h).map_err(access)?;
                let m = g.regs();
                let ff = read(m, TMC_FFCR).map_err(access)? | STOP_ON_FLUSH;
                checked(m, TMC_FFCR, ff, STOP_ON_FLUSH).map_err(access)?;
                m.write(TMC_FFCR, ff | FLUSHMAN);
                self.step = Step::Requested;
            }
        }
        let m = self.block.regs();
        if self.step == Step::Requested {
            wait::bit(
                h,
                Wait::Flush,
                m,
                TMC_FFCR,
                Field::bit(6),
                false,
                self.cfg.timeouts.flush,
            )
            .await?;
            ready(m, h, self.cfg.timeouts.ready).await?;
            self.step = Step::Ready;
        }
        self.block.verify().map_err(access)?;
        if !self.synced {
            h.fence(Fence::DmaRead);
            self.storage.finish();
            self.synced = true;
        }
        Ok(())
    }
    /// Quiesce a sink and retain the data until [`Self::stop`]. The
    /// FIFO link and peer destination use `stop` directly.
    pub async fn freeze(&mut self, h: &(impl Hal + ?Sized)) -> Result<Capture> {
        if self.cfg.mode != Mode::Circular || matches!(self.storage, Storage::Peer(_)) {
            return Err(Invalid::Mode.into());
        }
        if !matches!(self.state, State::Running | State::Flushing) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Flushing);
        let result = match self.quiesce(h).await {
            Ok(()) => self.inspect(),
            Err(e) => Err(e),
        };
        if let Ok(capture) = result {
            self.snapshot = Some(capture);
            enter(h, &mut self.state, State::Frozen);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    fn inspect(&mut self) -> Result<Capture> {
        let status = self.status()?;
        let m = self.block.regs();
        if !status.ready || read(m, TMC_CTL).map_err(access)? & CAPT_EN == 0 {
            return Err(Fault::Context.into());
        }
        if status.memory_error {
            return Err(Fault::Memory.into());
        }
        let bytes = if self.pointer_bits == 0 {
            self.cursor = 0;
            self.left = self.capacity;
            None
        } else {
            let r = pointer(m, TMC_RRP, TMC_RRPHI, self.pointer_bits);
            let w = pointer(m, TMC_RWP, TMC_RWPHI, self.pointer_bits);
            self.block.verify().map_err(access)?;
            self.cursor = self.storage.offset(r)?;
            let end = self.storage.offset(w)?;
            self.left = wire::captured(self.capacity, self.cursor, end, status.full)?;
            Some(self.left)
        };
        Ok(Capture {
            capacity: self.capacity,
            bytes,
            lost: status.full,
            triggered: status.triggered,
        })
    }
    #[inline]
    fn check_live(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if matches!(self.storage, Storage::Internal | Storage::Peer(_)) {
            return Err(Invalid::Mode.into());
        }
        let status = self.status()?;
        if status.ready || read(self.block.regs(), TMC_CTL).map_err(access)? & CAPT_EN == 0 {
            return Err(Fault::Context.into());
        }
        if status.memory_error {
            return Err(Fault::Memory.into());
        }
        self.block.verify().map_err(access)
    }

    /// Sample the live ETR producer, translating a bus address to a
    /// logical offset even when the ring's pages are discontiguous.
    /// Retry on [`Fault::Moving`]. A position alone cannot count laps.
    /// linux: coresight-tmc-etr.c, tmc_sg_get_rwp_offset.
    #[inline]
    pub fn position(&self) -> Result<coresight::Position> {
        self.check_live()?;
        let m = self.block.regs();
        let high = if self.pointer_bits > 32 {
            m.read(TMC_RWPHI)
        } else {
            0
        };
        let addr = pointer(m, TMC_RWP, TMC_RWPHI, self.pointer_bits);
        self.block.verify().map_err(access)?;
        if addr >> 32 != u64::from(high) {
            return Err(Fault::Moving.into());
        }
        let offset = self.storage.offset(addr)?;
        if offset & 3 != 0 {
            return Err(Fault::Pointer.into());
        }
        Ok(coresight::Position {
            offset,
            capacity: self.capacity,
        })
    }

    /// Copy complete words of an ongoing ETR capture in logical order.
    /// The caller tracks completed ranges with a byte counter or a
    /// producer snapshot. Keep the requested bytes behind the writer
    /// and prevent it lapping this reader during the copy. On systems
    /// without coherent DMA the ranges must also own whole cache lines.
    /// The output is invalid on error. This leaves the frozen reader
    /// independent and never exposes a DMA page to a slower consumer.
    /// linux: coresight-byte-cntr.c, usb_read_work_fn.
    #[inline]
    pub fn read_live(
        &self,
        h: &(impl Barrier + ?Sized),
        start: coresight::Position,
        out: &mut [u8],
    ) -> Result<()> {
        self.check_live()?;
        if start.capacity != self.capacity
            || start.offset >= self.capacity
            || out.is_empty()
            || out.len() > self.capacity
            || (out.len() | start.offset) & 3 != 0
        {
            return Err(Invalid::Output.into());
        }
        let mut cursor = start.offset;
        h.fence(Fence::DmaRead);
        self.storage.copy(&mut cursor, self.capacity, out, true);
        self.check_live()
    }

    /// Original snapshot, independent of how much has been drained.
    pub const fn snapshot(&self) -> Option<Capture> {
        self.snapshot
    }
    /// Copy chronological trace words. Returns a byte count or zero at
    /// the end. Only on-chip RRD uses an all-ones end marker. A memory
    /// error or device removal invalidates the current output.
    pub fn drain(&mut self, h: &(impl Barrier + ?Sized), out: &mut [u8]) -> Result<usize> {
        if self.state != State::Frozen {
            return Err(Invalid::State.into());
        }
        if out.is_empty() || out.len() & 3 != 0 {
            return Err(Invalid::Output.into());
        }
        let count = out.len().min(self.left);
        if count == 0 {
            return Ok(0);
        }
        if self.pointer_bits != 0 {
            self.storage
                .copy(&mut self.cursor, self.capacity, &mut out[..count], false);
            self.left -= count;
            return Ok(count);
        }
        let g = self.block.access(h).map_err(access)?;
        let m = g.regs();
        if read(m, TMC_STS).map_err(access)? & READY == 0 {
            return Err(Fault::Context.into());
        }
        let mut copied = 0;
        for word in out[..count].as_chunks_mut::<4>().0 {
            let value = m.read(TMC_RRD);
            if value == u32::MAX {
                self.left = 0;
                break;
            }
            word.copy_from_slice(&value.to_le_bytes());
            self.left -= 4;
            copied += 4;
        }
        g.verify().map_err(access)?;
        Ok(copied)
    }
    /// Flush and release the TMC. Safe to retry after interruption.
    /// Unread data is discarded. Failed shutdown retains the DMA obligation.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        enter(h, &mut self.state, State::Stopping);
        let result = self.close(h).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
    async fn close(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.quiesce(h).await?;
        if self.step == Step::Ready {
            let g = self.block.access(h).map_err(access)?;
            let m = g.regs();
            if read(m, TMC_STS).map_err(access)? & READY == 0 {
                return Err(Fault::Context.into());
            }
            checked(m, TMC_CTL, 0, CAPT_EN).map_err(access)?;
            g.verify().map_err(access)?;
            self.step = Step::Idle;
        }
        self.block.release(h).map_err(access)?;
        self.snapshot = None;
        self.left = 0;
        Ok(())
    }
}

async fn ready(m: &impl Mmio, h: &(impl Hal + ?Sized), bound: Bound) -> Result<()> {
    wait::bit(h, Wait::Ready, m, TMC_STS, Field::bit(2), true, bound).await?;
    Ok(())
}
fn pointer(m: &impl Mmio, lo: Reg<u32>, hi: Reg<u32>, bits: u8) -> u64 {
    let low = u64::from(m.read(lo));
    if bits <= 32 {
        low
    } else {
        low | (u64::from(m.read(hi)) << 32)
    }
}
fn set_ptr(m: &impl Mmio, lo: Reg<u32>, hi: Reg<u32>, addr: u64, bits: u8) -> Result<()> {
    checked(m, lo, addr as u32, u32::MAX).map_err(access)?;
    if bits > 32 {
        checked(m, hi, (addr >> 32) as u32, u32::MAX).map_err(access)?;
    }
    Ok(())
}
fn program(m: &impl Mmio, caps: Caps, layout: Layout, cfg: Config) -> Result<()> {
    if caps.kind == Kind::Etr {
        checked(m, TMC_RSZ, (layout.bytes / 4) as u32, u32::MAX).map_err(access)?;
    }
    let mode = if cfg.mode == Mode::Fifo { FIFO } else { 0 };
    checked(m, TMC_MODE, mode, 3).map_err(access)?;
    if caps.kind == Kind::Etr {
        let old = read(m, TMC_AXICTL).map_err(access)?;
        let axi = cfg.axi(caps, old, layout.table)?;
        let mask = if caps.arcache {
            AXI_MASK | ARCACHE
        } else {
            AXI_MASK
        };
        checked(m, TMC_AXICTL, axi, mask).map_err(access)?;
        set_ptr(m, TMC_DBALO, TMC_DBAHI, layout.base, caps.address_bits)?;
        if caps.restore {
            set_ptr(m, TMC_RRP, TMC_RRPHI, layout.base, caps.address_bits)?;
            set_ptr(m, TMC_RWP, TMC_RWPHI, layout.base, caps.address_bits)?;
            let status = read(m, TMC_STS).map_err(access)?;
            checked(m, TMC_STS, status & !FULL, FULL).map_err(access)?;
        } else if cfg.profile.exynos() {
            // linux: exynos_etm_etr_enable, begin a new flat capture.
            m.write(TMC_RWP, 0);
            if caps.address_bits > 32 {
                m.write(TMC_RWPHI, 0);
            }
        }
    }
    checked(m, TMC_FFCR, cfg.formatter(), 0x3173).map_err(access)?;
    if cfg.mode == Mode::Fifo {
        // linux: bdu_etf_enable uses a dedicated 256-word watermark.
        let watermark = if cfg.profile == Profile::Bdu {
            0x100
        } else {
            0
        };
        checked(m, TMC_BUFWM, watermark, u32::MAX).map_err(access)?;
        if cfg.profile == Profile::Zuma {
            m.write(TMC_TRG, 0);
        }
    } else {
        // All 32 bits can be set. Verify the component after this write.
        m.write(TMC_TRG, cfg.trigger_words);
    }
    Ok(())
}
