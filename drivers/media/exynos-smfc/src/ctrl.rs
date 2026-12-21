//! Probe, synchronous software reset and bounded job waits.
//! linux: exynos/smfc/smfc-dev.c device data and smfc_m2m_device_run.

use crate::{
    Completion, Decode, Encode, Error, Fault, Invalid, Irq, Job, Layout, Result, Tables, Wait,
    regs as r,
};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Mmio, Reg, Segment, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Hardware capability rows. Selection belongs to the platform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Variant {
    /// Single encoder and 32-byte bursts.
    Exynos3475,
    /// Encoder and decoder with 32-byte bursts.
    Exynos7420,
    /// Dual compression, decode and 16-byte bursts.
    Exynos7870,
    /// Dual compression, decode, hardware flow control and 16-byte bursts.
    Exynos8890,
}
impl Variant {
    /// Back-to-back compression support.
    #[inline]
    pub const fn dual(self) -> bool {
        matches!(self, Self::Exynos7870 | Self::Exynos8890)
    }
    /// Decoder support.
    #[inline]
    pub const fn decode(self) -> bool {
        !matches!(self, Self::Exynos3475)
    }
    /// Hardware flow control support.
    #[inline]
    pub const fn camera(self) -> bool {
        matches!(self, Self::Exynos8890)
    }
    /// Bytes per decoder input burst.
    #[inline]
    pub const fn burst(self) -> u32 {
        if self.dual() { 16 } else { 32 }
    }
}

/// Completion watchdogs.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Memory-to-memory operation.
    pub frame: Bound,
    /// Camera handshake.
    pub camera: Bound,
}
impl Timeouts {
    /// Linux gives the camera one second. Use the same upper bound
    /// for polling a memory job.
    pub const LINUX: Self = Self {
        frame: Bound::new(ms(1000), us(100)),
        camera: Bound::new(ms(1000), us(100)),
    };
}

/// Fixed capabilities and caller timing policy.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Register interface variant.
    pub variant: Variant,
    /// Per-job limits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Select a capabilities row with default watchdogs.
    pub const fn new(variant: Variant) -> Self {
        Self {
            variant,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Serialized engine state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Mappings validated.
    Attached,
    /// Holding or releasing software reset.
    Reset,
    /// Ready or processing one leased job.
    Running,
    /// Held in reset.
    Stopped,
    /// Reset required before reuse.
    Failed,
    /// Device disconnected. Revoke DMA externally.
    Gone,
}
hw::staged! {State{Attached=>Attached,Reset=>Reset,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,}}

/// One physical codec with exclusive DMA arenas.
pub struct Controller<M, D, O = D> {
    pub(crate) regs: M,
    pub(crate) input: D,
    pub(crate) output: O,
    pub(crate) layout: Layout,
    pub(crate) cfg: Config,
    state: State,
    version: Option<u32>,
    pub(crate) serial: u64,
    pub(crate) job: Option<Job>,
    pub(crate) result: Option<Completion>,
    pub(crate) camera: bool,
    pub(crate) dirty: bool,
    pub(crate) last: Option<Irq>,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn segment(d: &impl DmaBuffer) -> Result<Segment> {
    Ok(Segment::new(
        d.bus_addr(),
        u32::try_from(d.len()).map_err(|_| Invalid::Buffer)?,
    ))
}

impl<M: Mmio, D: DmaBuffer, O: DmaBuffer> Controller<M, D, O> {
    /// Check DMA bounds and polling policy. No hardware access.
    pub fn new(regs: M, input: D, output: O, cfg: Config) -> Result<Self> {
        for b in [cfg.timeouts.frame, cfg.timeouts.camera] {
            if b.poll.is_zero() && !b.limit.is_zero() {
                return Err(Invalid::Interval.into());
            }
        }
        let layout = Layout::new(segment(&input)?, segment(&output)?)?;
        Ok(Self {
            regs,
            input,
            output,
            layout,
            cfg,
            state: State::Attached,
            version: None,
            serial: 0,
            job: None,
            result: None,
            camera: false,
            dirty: true,
            last: None,
        })
    }

    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Selected capability row and wait policy.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Raw IP version read during the most recent reset.
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Device-visible address bounds.
    pub const fn layout(&self) -> Layout {
        self.layout
    }
    /// Last fault status, retained across recovery.
    pub const fn last_fault(&self) -> Option<Irq> {
        self.last
    }
    /// Reclaim the mappings after a successful stop or external quiescence.
    pub fn into_buffers(self) -> (D, O) {
        (self.input, self.output)
    }

    #[inline]
    pub(crate) fn ready(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        enter(
            h,
            &mut self.state,
            if e == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        e
    }

    // MAIN_CNTL is both a doorbell and a reset register. Flush any
    // pending CPU writes before the first access that could publish them.
    #[inline]
    pub(crate) fn flush<B: Barrier + ?Sized>(&mut self, h: &B) {
        if self.dirty {
            self.input.sync_for_device(0, self.input.len());
            self.output.sync_for_device(0, self.output.len());
            h.fence(Fence::DmaWrite);
            self.dirty = false;
        }
    }

    // linux: smfc_hwconfigure_reset. Replace the previous mode and
    // restart count on every job. Read back both posted writes.
    pub(crate) fn reset<H: Barrier + Diag + ?Sized>(&mut self, h: &H, run: bool) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        self.version = Some(read(&self.regs, r::IP_VERSION_NUMBER)?);
        let old = read(&self.regs, r::MAIN_CNTL)?;
        let mask = r::RELEASE
            | r::INTERRUPT
            | r::CODECON_MASK
            | r::HWFC
            | r::BTB
            | r::RST_EN
            | r::RST_MASK
            | r::HUFFMAN;
        let base = old & !mask;
        self.flush(h);
        self.regs.write(r::MAIN_CNTL, base);
        let v = read(&self.regs, r::MAIN_CNTL)?;
        if v & (r::RELEASE | r::CODECON_MASK | r::INTERRUPT) != 0 {
            return Err(Fault::Reset(v).into());
        }
        if self.job.take().is_some() {
            h.fence(Fence::DmaRead);
            self.input.sync_for_cpu(0, self.input.len());
            self.output.sync_for_cpu(0, self.output.len());
            self.result = None;
        }
        if run {
            self.regs.write(r::MAIN_CNTL, base | r::RELEASE);
            let v = read(&self.regs, r::MAIN_CNTL)?;
            if v & mask != r::RELEASE {
                return Err(Fault::Reset(v).into());
            }
            enter(h, &mut self.state, State::Running);
        } else {
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }

    /// Probe and establish an idle codec with interrupts gated.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => (),
            _ => return Err(Invalid::State.into()),
        }
        self.reset(h, true).map_err(|e| self.fail(h, e))
    }

    fn quiesce<H: Barrier + Diag + ?Sized>(&mut self, h: &H, run: bool) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.reset(h, run).map_err(|e| self.fail(h, e))?;
        if self.camera {
            h.fence(Fence::DmaRead);
            self.input.sync_for_cpu(0, self.input.len());
            self.camera = false;
        }
        Ok(())
    }

    /// Abort outstanding work, expire previous leases and reinitialize.
    /// Synchronize upstream producers and interrupt handlers first.
    pub fn recover<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.quiesce(h, true)
    }

    /// Abort outstanding work and hold the engine in reset. Synchronize
    /// upstream producers and interrupt handlers before calling.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.quiesce(h, false)
    }

    /// Poll to completion. Timeout and cancellation both retain the
    /// current lease until completion or a successful reset.
    pub async fn wait<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        job: Job,
    ) -> Result<Completion> {
        if let Some(v) = self.completion(job)? {
            return Ok(v);
        }
        let (what, limit) = if job.camera() {
            (Wait::Camera, self.cfg.timeouts.camera)
        } else {
            (Wait::Frame, self.cfg.timeouts.frame)
        };
        wait::until(h, what, limit, || match self.poll(h) {
            Ok(None) => None,
            Ok(Some(v)) => Some(Ok(v)),
            Err(e) => Some(Err(e)),
        })
        .await?
    }

    /// Submit an encoder job and wait. Retrieve an outstanding lease
    /// with [`Self::job`] even if the future is cancelled.
    pub async fn encode<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Encode<'_>,
    ) -> Result<(Job, Completion)> {
        let job = self.submit_encode(h, request)?;
        Ok((job, self.wait(h, job).await?))
    }

    /// Validate the stream, dispatch decompression and wait.
    pub async fn decode<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Decode,
        tables: &mut Tables,
    ) -> Result<(Job, Completion)> {
        let job = self.submit_decode(h, request, tables)?;
        Ok((job, self.wait(h, job).await?))
    }
}
