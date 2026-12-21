//! Submission and per-job memory ownership.
use crate::{
    Controller, Decode, Encode, Error, Fault, Image, Invalid, Irq, Layout, Result, State, Tables,
    Unsupported, ctrl::read, regs as r,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Segment};

/// Returned payload ranges. Encoded lengths exclude any trailing DMA
/// padding. For decoded images, plane offsets are in the output arena.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Completion {
    /// Main and optional secondary JPEG streams.
    Encoded {
        /// Primary stream.
        main: Segment,
        /// Secondary stream if requested.
        thumbnail: Option<Segment>,
    },
    /// Complete decoded image.
    Decoded(Image),
}

/// An exclusive view of the input arena of a launched camera request.
/// Pass this opaque mapping to the camera writeback driver. It borrows
/// the codec, so completion, stop and release cannot recycle the input
/// concurrently. The producer must finish or quiesce before returning
/// the view. Do not read or modify the live image from the CPU.
pub type CameraInput<'a, D> = hw::dma::View<'a, D>;

/// A single request leasing the controller's input and output arenas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job {
    serial: u64,
    layout: Layout,
    camera: bool,
    expected: Completion,
}

impl Job {
    /// Monotonic within a controller, including across resets.
    #[inline]
    pub const fn serial(self) -> u64 {
        self.serial
    }
    /// Whether hardware flow control was enabled.
    #[inline]
    pub const fn camera(self) -> bool {
        self.camera
    }
    /// Whether a secondary completion is required.
    #[inline]
    pub const fn dual(self) -> bool {
        matches!(
            self.expected,
            Completion::Encoded {
                thumbnail: Some(_),
                ..
            }
        )
    }

    pub(crate) fn finish(self, irq: Irq) -> Result<Completion> {
        fn payload(s: Segment, n: u32) -> Result<Segment> {
            if n < 4 || n > s.len {
                return Err(Fault::Size(n).into());
            }
            Ok(Segment::new(s.addr, n))
        }
        if irq.main != r::DONE {
            return Err(Fault::Main(irq.main).into());
        }
        if irq.secondary != if self.dual() { r::DONE } else { 0 } {
            return Err(Fault::Secondary(irq.secondary).into());
        }
        match self.expected {
            Completion::Encoded { main, thumbnail } => Ok(Completion::Encoded {
                main: payload(main, irq.bytes)?,
                thumbnail: thumbnail
                    .map(|s| payload(s, irq.secondary_bytes))
                    .transpose()?,
            }),
            Completion::Decoded(image) => Ok(Completion::Decoded(image)),
        }
    }
}

impl<M: Mmio, D: DmaBuffer, O: DmaBuffer> Controller<M, D, O> {
    /// Active lease, including completed output pending release.
    pub const fn job(&self) -> Option<Job> {
        self.job
    }

    fn free(&self, camera: bool) -> Result<()> {
        self.ready()?;
        if self.job.is_some() {
            return Err(Invalid::Busy.into());
        }
        if self.camera != camera {
            return Err(Invalid::Camera.into());
        }
        Ok(())
    }

    fn matches(&self, job: Job) -> Result<()> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        if self.job != Some(job) {
            return Err(Invalid::Job.into());
        }
        self.ready()
    }

    /// Stage bytes in the idle, CPU-owned input arena.
    #[inline]
    pub fn write_input(&mut self, offset: usize, src: &[u8]) -> Result<()> {
        self.free(false)?;
        if offset
            .checked_add(src.len())
            .is_none_or(|end| end > self.input.len())
        {
            return Err(Invalid::Buffer.into());
        }
        self.input.write_bytes(offset, src);
        self.dirty = true;
        Ok(())
    }

    /// Transfer the input arena to an external camera producer. Use
    /// this before arming the producer, and submit a camera request
    /// before it starts. Keep the producer synchronized through release.
    /// Recovery or stop cancels a prepared but undispatched transfer.
    pub fn prepare_camera<B: Barrier + ?Sized>(&mut self, h: &B) -> Result<Segment> {
        self.free(false)?;
        if !self.cfg.variant.camera() {
            return Err(Unsupported::Camera.into());
        }
        self.flush(h);
        self.input.sync_for_device(0, self.input.len());
        h.fence(Fence::DmaWrite);
        self.camera = true;
        Ok(self.layout.input())
    }

    /// Borrow the input arena for hardware writeback after camera dispatch.
    /// Requires a shared device address space and hardware flow control.
    /// An independent IRQ handle may still capture events for later delivery.
    #[inline]
    pub fn camera_input(&mut self, job: Job) -> Result<CameraInput<'_, D>> {
        self.matches(job)?;
        if !job.camera() || self.result.is_some() {
            return Err(Invalid::Camera.into());
        }
        let len = self.input.len();
        CameraInput::new(&mut self.input, 0, len).ok_or_else(|| Invalid::Buffer.into())
    }

    // linux: smfc_hwconfigure_start. Program interrupt mode before
    // publishing the input to the ordered MAIN_CNTL launch write.
    fn launch<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        expected: Completion,
        restart: u8,
    ) -> Result<Job> {
        let serial = self.serial.checked_add(1).ok_or(Invalid::Exhausted)?;
        let job = Job {
            serial,
            layout: self.layout,
            camera: self.camera,
            expected,
        };
        if self.cfg.variant.dual() {
            self.regs.write(r::SEC_CNTL, u32::from(job.dual()));
        }
        let mut mask = read(&self.regs, r::INT_EN)? | r::MAX_COMPRESSED_SIZE;
        if job.camera {
            mask = (mask & !(1 << 5)) | r::TIMER;
        }
        self.regs.write(r::INT_EN, mask);

        let mut ctrl = read(&self.regs, r::MAIN_CNTL)? | r::HUFFMAN | r::INTERRUPT | r::RELEASE;
        ctrl |= match expected {
            Completion::Encoded { .. } => r::COMPRESS,
            Completion::Decoded(_) => r::DECOMPRESS,
        };
        if job.dual() {
            ctrl |= r::BTB;
        }
        if job.camera {
            ctrl |= r::HWFC;
        }
        if restart != 0 {
            ctrl |= u32::from(restart) << 3 | r::RST_EN;
        }
        if !job.camera {
            self.input.sync_for_device(0, self.input.len());
        }
        self.output.sync_for_device(0, self.output.len());
        h.fence(Fence::DmaWrite);
        self.job = Some(job);
        self.serial = serial;
        self.regs.write(r::MAIN_CNTL, ctrl);
        Ok(job)
    }

    /// Validate every image, table and stream before resetting and
    /// launching one or two encodes. Use [`Self::prepare_camera`] first
    /// when selecting hardware flow control.
    #[inline]
    pub fn submit_encode<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Encode<'_>,
    ) -> Result<Job> {
        self.free(request.camera)?;
        let plan = request.plan(self.layout, self.cfg)?;
        let expected = Completion::Encoded {
            main: plan.main.stream,
            thumbnail: plan.secondary.as_ref().map(|s| s.stream),
        };
        self.reset(h, true).map_err(|e| self.fail(h, e))?;
        plan.program(&self.regs);
        self.launch(h, expected, request.restart)
            .map_err(|e| self.fail(h, e))
    }

    /// Parse the CPU-owned input and submit one decode. The scratch
    /// table store can be reused immediately after this method returns.
    #[inline]
    pub fn submit_decode<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        request: Decode,
        tables: &mut Tables,
    ) -> Result<Job> {
        self.free(false)?;
        self.flush(h);
        h.fence(Fence::DmaRead);
        self.input.sync_for_cpu(0, self.input.len());
        let plan = request.plan(self.layout, self.cfg.variant, &self.input, tables)?;
        self.reset(h, true).map_err(|e| self.fail(h, e))?;
        plan.program(&self.regs, tables);
        self.launch(h, Completion::Decoded(request.image), plan.restart)
            .map_err(|e| self.fail(h, e))
    }

    /// Completion status for this lease after any owner-side IRQ work.
    #[inline]
    pub fn completion(&self, job: Job) -> Result<Option<Completion>> {
        self.matches(job)?;
        Ok(self.result)
    }

    /// Read completed output without releasing the lease. Encoded
    /// ranges are checked against the device-reported payload lengths.
    /// Decoded image padding is unspecified.
    #[inline]
    pub fn read_output(&self, job: Job, offset: usize, dst: &mut [u8]) -> Result<()> {
        let output = self.completion(job)?.ok_or(Invalid::Busy)?;
        let end = offset.checked_add(dst.len()).ok_or(Invalid::Buffer)?;
        if end > self.output.len() {
            return Err(Invalid::Buffer.into());
        }
        if let Completion::Encoded { main, thumbnail } = output {
            let base = self.layout.output().addr.0;
            let in_range =
                |s: Segment| base + offset as u64 >= s.addr.0 && base + end as u64 <= s.end();
            if !in_range(main) && !thumbnail.is_some_and(in_range) {
                return Err(Invalid::Buffer.into());
            }
        }
        self.output.read_bytes(offset, dst);
        Ok(())
    }

    /// Recycle both DMA arenas after completion. Drain all IRQ work
    /// and stop any use of these mappings by external producers first.
    #[inline]
    pub fn release(&mut self, job: Job) -> Result<()> {
        self.completion(job)?.ok_or(Invalid::Busy)?;
        self.job = None;
        self.result = None;
        self.camera = false;
        Ok(())
    }
}
