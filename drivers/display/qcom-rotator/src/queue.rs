//! Queue admission, independent 12-bit sequence spaces and IRQ
//! retirement. linux: sde_hw_rotator_regdmairq_handler and
//! sde_hw_rotator_wait_for_completion_regdma.
use crate::{
    Capabilities, Controller, Error, Fault, Invalid, Job, Mode, Queue, Reservation, Resources,
    Result, SLOTS, Wait,
    program::{MASK, Program, Request, Stamp},
    regs as r,
    vbif::read,
};
use blit::{Access, Ticket};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Sleep, dma::memory::Memory, wait};

/// Acknowledged jobs from a single top-half observation or poll.
/// Both priorities may have retired multiple entries before dispatch.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Batch {
    jobs: [Option<Ticket>; SLOTS],
    mask: u16,
}
impl Batch {
    /// Completion bit per command slot.
    pub const fn mask(&self) -> u16 {
        self.mask
    }
    /// Ordered by priority and then FIFO order within each queue.
    pub fn tickets(&self) -> impl Iterator<Item = Ticket> + '_ {
        self.jobs.iter().flatten().copied()
    }
    /// True if the exact submission completed.
    pub fn contains(&self, ticket: Ticket) -> bool {
        self.tickets().any(|t| t == ticket)
    }
    fn push(&mut self, ticket: Ticket) {
        self.jobs[self.mask.count_ones() as usize] = Some(ticket);
        self.mask |= ticket.bit() as u16;
    }
}
/// Shared IRQ notice. The owner re-samples live state before clearing
/// the interrupt, making delayed notices harmless.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    mode: Mode,
    status: u32,
}
impl Irq {
    /// Raw status bits belonging to the selected transport.
    pub const fn raw(self) -> u32 {
        self.status
    }
    /// Register DMA sources, empty for direct mode.
    pub const fn sources(self) -> r::Interrupts {
        r::Interrupts(match self.mode {
            Mode::Direct => 0,
            Mode::RegisterDma => self.status,
        })
    }
}
fn sources<M: Mmio>(m: &M, mode: Mode) -> Result<u32> {
    Ok(match mode {
        Mode::Direct => read(m, r::ROTTOP_INTR_STATUS)? & 1,
        Mode::RegisterDma => read(m, r::REGDMA_INT_STATUS)? & r::INTERRUPTS,
    })
}
/// Read-only hard-interrupt half. Mask delivery until owner dispatch
/// and synchronize its lifetime with the device's power grant.
#[derive(Clone)]
pub struct IrqHandle<M> {
    mdss: M,
    mode: Mode,
}
impl<M: Mmio> IrqHandle<M> {
    /// One shared-line status read. No DMA or mutable driver state.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let status = sources(&self.mdss, self.mode)?;
        Ok((status != 0).then_some(Irq {
            mode: self.mode,
            status,
        }))
    }
}
pub(crate) const fn elapsed(retired: u16, sample: u16, depth: u16) -> Option<u16> {
    let n = sample.wrapping_sub(retired) & MASK;
    if n > depth { None } else { Some(n) }
}
impl<M: Mmio, V: Mmio, D: DmaBuffer, const N: usize, I: Memory, S: DmaBuffer>
    Controller<M, V, D, N, I, S>
{
    /// Clone the MMIO capability for the interrupt handler.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            mdss: self.mdss.clone(),
            mode: self.cfg.mode,
        }
    }

    /// Publish a command to the selected queue. Admission requires
    /// [Self::reserve] to have provided sufficient clock, bandwidth and
    /// XIN limits. The direct and display-triggered modes are exclusive.
    #[inline]
    pub fn submit<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        queue: Queue,
        job: &Job,
    ) -> Result<Ticket> {
        let caps = self.running()?;
        self.check_route()?;
        let direct = self.cfg.mode == Mode::Direct;
        let inline = job.inline.is_some();
        let lane = self.lanes[queue.index()];
        if queue == Queue::Low && (direct || inline) {
            return Err(Invalid::Config.into());
        }
        if lane.count() >= 8 || self.inline || (direct || inline) && self.pending() != 0 {
            return Err(Invalid::Busy.into());
        }
        let geometry = job.geometry(caps, &self.cfg)?;
        if !self
            .reservation
            .covers(Reservation::one(caps, &self.cfg, job, job.fps)?)
        {
            return Err(Invalid::Rate.into());
        }
        let seq = lane.next();
        let slot = queue.slot(seq);
        let scratch = self
            .scratch
            .as_ref()
            .map_or(0, |d| d.bus_addr().0 as u32 + (slot as u32) * 4);
        let completion = Stamp {
            queue,
            sequence: seq,
            scratch,
        };
        let status = self.status(caps).map_err(|e| self.fail(h, e))?;
        if (direct || inline) && status & 1 != 0 {
            return Err(Invalid::Busy.into());
        }
        if !direct && read(&self.mdss, r::REGDMA_OP_MODE).map_err(|e| self.fail(h, e))? & 1 == 0 {
            return Err(self.fail(h, Fault::Reset.into()));
        }
        let route = self.camera_phase();
        let mut plan = self.pool.plan(slot).map_err(Invalid::Buffer)?;
        let (source, read_secure) = plan
            .layer(job.source.storage, geometry.source, Access::Read)
            .map_err(Invalid::Buffer)?;
        let (destination, write_secure) = plan
            .layer(job.destination.storage, geometry.destination, Access::Write)
            .map_err(Invalid::Buffer)?;
        let protected = crate::security::domain(route, read_secure, write_secure)?;
        let op = Request {
            protected,
            job,
            source,
            destination,
            scale: geometry.scale,
            completion,
        };
        let program = Program::compile(caps, &self.cfg, &op)?;
        let ticket = plan.publish(h);
        self.lanes[queue.index()].issued = seq;
        self.inline = inline;
        if direct {
            program.direct(&self.mdss, h).map_err(|e| self.fail(h, e))?;
        } else {
            program.dispatch(&self.mdss, h, completion, inline);
        }
        Ok(ticket)
    }

    fn progress(&self, caps: Capabilities, irq: u32) -> Result<[u16; 2]> {
        let m = &self.mdss;
        if self.cfg.mode == Mode::Direct {
            let complete = u16::from(irq & 1 != 0 && self.depth(Queue::High) == 1);
            return Ok([complete, 0]);
        }
        let mut counts = [0; 2];
        for q in Queue::BOTH {
            let i = q.index();
            let lane = self.lanes[i];
            if lane.count() == 0 {
                continue;
            }
            let raw = if caps.counters() {
                read(m, r::ROT_CNTR.at(i, 4))?
            } else if self.inline {
                // SBUF omits the dummy timestamp command. With one
                // active entry, the alternating IRQ identifies it exactly.
                let wanted = 1 << (i * 8 + usize::from(lane.issued & 1));
                if irq & wanted == 0 {
                    continue;
                }
                let prev = read(m, r::SSPP_TPG_PATTERN_GEN_INIT_VAL)?;
                let keep = !(0xfff << (i * 12));
                m.write(
                    r::SSPP_TPG_PATTERN_GEN_INIT_VAL,
                    (prev & keep) | (u32::from(lane.issued) << (i * 12)),
                );
                u32::from(lane.issued)
            } else {
                // The software counter is updated before the one-pixel
                // fill starts. Prefer its interrupt while the sequencer
                // is live and tolerate a lost edge once the banks drain.
                if irq & (7 << (i * 8)) == 0 && read(m, r::REGDMA_BLOCK_STATUS)? & 1 != 0 {
                    continue;
                }
                read(m, r::SSPP_TPG_PATTERN_GEN_INIT_VAL)? >> (i * 12)
            };
            let sample = raw as u16 & MASK;
            counts[i] = elapsed(lane.retired, sample, lane.count()).ok_or(Fault::Sequence(raw))?;
        }
        Ok(counts)
    }
    fn collect<B: Barrier + ?Sized>(&mut self, b: &B, caps: Capabilities) -> Result<Batch> {
        let m = &self.mdss;
        let irq = sources(m, self.cfg.mode)?;
        if irq != 0 {
            let ack = match self.cfg.mode {
                Mode::Direct => r::ROTTOP_INTR_CLEAR,
                Mode::RegisterDma => r::REGDMA_INT_CLEAR,
            };
            m.write(ack, irq);
            b.fence(Fence::Full);
        }
        if irq & r::ERRORS != 0 {
            return Err(Fault::RegisterDma(irq).into());
        }
        let counts = self.progress(caps, irq)?;
        let status = self.status(caps)?;
        if self.cfg.mode == Mode::Direct && counts[0] != 0 && status & 1 != 0 {
            return Err(Fault::Status(status).into());
        }
        if self.cfg.mode == Mode::RegisterDma && read(m, r::REGDMA_OP_MODE)? & 1 == 0 {
            return Err(Fault::Reset.into());
        }
        self.bus.errors()?;
        let mut batch = Batch::default();
        if counts == [0, 0] {
            return Ok(batch);
        }
        for q in Queue::BOTH {
            let i = q.index();
            let lane = &mut self.lanes[i];
            for _ in 0..counts[i] {
                let seq = (lane.retired + 1) & MASK;
                let slot = q.slot(seq);
                let ticket = self
                    .pool
                    .ticket(slot)
                    .ok_or(Fault::Sequence(u32::from(seq)))?;
                self.pool.complete(b, ticket).map_err(Invalid::Buffer)?;
                lane.retired = seq;
                self.inline = false;
                batch.push(ticket);
            }
        }
        Ok(batch)
    }
    /// Acknowledge all currently latched sources and consume every
    /// completed command, recovering coalesced and missing delivery edges.
    #[inline]
    pub fn poll<H: Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Batch> {
        let caps = self.running()?;
        self.collect(h, caps).map_err(|e| self.fail(h, e))
    }
    /// Owner-side interrupt processing. A stale notice can yield an empty batch.
    #[inline]
    pub fn on_irq<H: Diag + Barrier + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<Batch> {
        if irq.mode != self.cfg.mode {
            return Err(Invalid::Event.into());
        }
        self.poll(h)
    }
    /// Wait for one or more completions. Cancellation leaves outstanding
    /// ownership intact. Timeout requires a reset before reuse.
    pub async fn wait<H: Sleep + Diag + Barrier + ?Sized>(&mut self, h: &H) -> Result<Batch> {
        self.running()?;
        if self.pending() == 0 {
            return Err(Invalid::State.into());
        }
        let limit = if self.inline {
            self.cfg.timeouts.inline
        } else {
            self.cfg.timeouts.frame
        };
        wait::until(h, Wait::Frame, limit, || match self.poll(h) {
            Err(e) => Some(Err(e)),
            Ok(batch) if batch.mask() != 0 => Some(Ok(batch)),
            Ok(_) => None,
        })
        .await
        .map_err(|e| self.fail(h, Error::from(e)))?
    }
    /// Execute an isolated offline job, including its resource vote.
    /// Inline jobs use explicit submission so the display driver can flush.
    pub async fn run<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Resources,
        job: &Job,
    ) -> Result<Ticket> {
        if job.inline.is_some() {
            return Err(Invalid::Inline.into());
        }
        self.reserve(h, p, core::slice::from_ref(job)).await?;
        let ticket = self.submit(h, Queue::High, job)?;
        let batch = self.wait(h).await?;
        if !batch.contains(ticket) {
            return Err(self.fail(h, Fault::Sequence(u32::from(batch.mask())).into()));
        }
        Ok(ticket)
    }
}
