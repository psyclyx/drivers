//! Program preflight, timed and synchronous execution. Linux
//! `lwis_ioreg_io_entry_rw_locked`, `lwis_io_entry_poll`,
//! `lwis_io_entry_read_assert` and `process_transaction`.
use crate::{
    Buffer, Check, Controller, Entry, Fault, Invalid, Need, Progress, Read, Register, Response,
    Result, State, buffer::Targets, regs::block,
};
use hw::{
    Barrier, Bound, Clock, Diag, DmaBuffer, Fence, Hal, Mmio,
    lifecycle::enter,
    wait::{self, Paced},
};

impl Need {
    /// Calculate storage requirements without touching registers.
    pub fn for_entries(entries: &[Entry<'_>]) -> Result<Self> {
        let mut need = Self::default();
        for e in entries {
            match *e {
                Entry::Read(reg) => need.add(reg.width.bytes())?,
                Entry::ReadBatch { bytes, .. } => need.add(bytes)?,
                _ => {}
            }
        }
        Ok(need)
    }
}

impl<M: Mmio, const N: usize> Controller<'_, M, N> {
    // Return the number of native transfers for a scalar or batch.
    fn validate_field(
        &self,
        start: Register,
        batch: Option<(usize, bool)>,
        writing: bool,
    ) -> Result<usize> {
        let b = block(&self.blocks, start.block)?;
        let f = b.field(start, writing)?;
        let native = b.width().bytes();
        let (count, len) = if let Some((bytes, fixed)) = batch {
            if bytes == 0 || start.width != b.width() || !bytes.is_multiple_of(native) {
                return Err(Invalid::Batch.into());
            }
            (bytes / native, if fixed { native } else { bytes })
        } else {
            (1, native)
        };
        let end = f
            .offset
            .checked_add(len)
            .filter(|end| *end <= b.bytes())
            .ok_or(Invalid::Batch)?;
        if writing && b.probe_offset().is_some_and(|p| p >= f.offset && p < end) {
            return Err(Invalid::Reserved(start.offset).into());
        }
        for bank in self.cfg.banks {
            if let Some(r) = bank.registers
                && r.source.block == start.block
                && r.protected(native, f.offset, end, writing)
            {
                return Err(Invalid::Reserved(start.offset).into());
            }
        }
        Ok(count)
    }

    pub(crate) fn preflight<B: Targets + ?Sized>(
        &self,
        entries: &[Entry<'_>],
        out: &Response<'_>,
        buffers: &B,
        immediate: bool,
    ) -> Result<()> {
        if immediate && (self.cfg.event_budget == 0 || entries.len() > self.cfg.event_budget) {
            return Err(Invalid::Context.into());
        }
        let mut budget = self.cfg.event_budget.saturating_sub(entries.len());
        for &entry in entries {
            if let Entry::Modify(check) | Entry::Assert(check) | Entry::Poll { check, .. } = entry
                && check.mask & !check.reg.mask() != 0
            {
                return Err(Invalid::Width.into());
            }
            let count = match entry {
                Entry::Read(reg) => self.validate_field(reg, None, false)?,
                Entry::Write(reg, value) => {
                    if value & !reg.mask() != 0 {
                        return Err(Invalid::Width.into());
                    }
                    self.validate_field(reg, None, true)?;
                    if reg.width == block(&self.blocks, reg.block)?.width() {
                        1
                    } else {
                        2
                    }
                }
                Entry::Modify(check) => {
                    self.validate_field(check.reg, None, true)?;
                    2
                }
                Entry::Assert(check) => self.validate_field(check.reg, None, false)?,
                Entry::Poll { check, .. } => {
                    if immediate {
                        return Err(Invalid::Context.into());
                    }
                    self.validate_field(check.reg, None, false)?
                }
                Entry::Wait(delay) => {
                    if immediate {
                        return Err(Invalid::Context.into());
                    }
                    if delay > self.cfg.timeouts.max_wait {
                        return Err(Invalid::Interval.into());
                    }
                    0
                }
                Entry::ReadBatch { start, bytes } => {
                    self.validate_field(start, Some((bytes, false)), false)?
                }
                Entry::WriteBatch { start, data, fixed } => {
                    self.validate_field(start, Some((data.len(), fixed)), true)?
                }
                Entry::WriteBuffer {
                    index,
                    offset,
                    data,
                } => {
                    if immediate {
                        return Err(Invalid::Context.into());
                    }
                    buffers.check(index, offset, data.len())?;
                    0
                }
                Entry::Ignore => 0,
            };
            if immediate {
                budget = budget.checked_sub(count).ok_or(Invalid::Context)?;
            }
        }
        out.check(Need::for_entries(entries)?)
    }

    fn begin<H: Diag + Barrier + ?Sized, B: Targets + ?Sized>(
        &mut self,
        h: &H,
        entries: &[Entry<'_>],
        out: &Response<'_>,
        buffers: &B,
        immediate: bool,
    ) -> Result<()> {
        self.live()?;
        self.progress = Progress::default();
        self.preflight(entries, out, buffers, immediate)?;
        self.probe().map_err(|e| self.fault(h, e))?;
        enter(h, &mut self.state, State::Executing);
        h.fence(Fence::DmaWrite);
        Ok(())
    }

    fn finish<H: Diag + Barrier + ?Sized>(
        &mut self,
        h: &H,
        result: Result<()>,
    ) -> Result<Progress> {
        h.fence(Fence::DmaRead);
        let status = result
            .and_then(|()| self.probe())
            .map_err(|e| self.fault(h, e));
        if self.state == State::Executing {
            enter(h, &mut self.state, State::Running);
        }
        status.map(|()| self.progress)
    }

    fn receive<H: Clock + ?Sized>(
        &mut self,
        h: &H,
        start: Register,
        bytes: usize,
        out: &mut Response<'_>,
    ) -> Result<()> {
        let width = start.width.bytes();
        let b = block(&self.blocks, start.block)?;
        let used = &mut self.progress.used;
        let descriptor = Read {
            reg: start,
            at: h.now(),
            start: used.bytes,
            bytes,
        };
        let dst = &mut out.bytes[used.bytes..used.bytes + bytes];
        for (i, chunk) in dst.chunks_exact_mut(width).enumerate() {
            let reg = Register {
                offset: start.offset + i * width,
                ..start
            };
            let value = b.read(reg)?;
            chunk.copy_from_slice(&value.to_le_bytes()[..width]);
        }
        out.records[used.reads] = descriptor;
        used.add(bytes)
    }
    fn send(&self, start: Register, data: &[u8], fixed: bool) -> Result<()> {
        let b = block(&self.blocks, start.block)?;
        let width = start.width.bytes();
        for (i, chunk) in data.chunks_exact(width).enumerate() {
            let offset = if fixed {
                start.offset
            } else {
                start.offset + i * width
            };
            let reg = Register { offset, ..start };
            let mut raw = [0u8; 8];
            raw[..width].copy_from_slice(chunk);
            b.write(reg, reg.mask(), u64::from_le_bytes(raw))?;
        }
        Ok(())
    }

    #[inline]
    fn step<H: Clock + Barrier + ?Sized, B: Targets + ?Sized>(
        &mut self,
        h: &H,
        entry: Entry<'_>,
        out: &mut Response<'_>,
        buffers: &mut B,
    ) -> Result<()> {
        match entry {
            Entry::Read(reg) => self.receive(h, reg, reg.width.bytes(), out),
            Entry::Write(reg, value) => {
                block(&self.blocks, reg.block)?.write(reg, reg.mask(), value)
            }
            Entry::Modify(c) => block(&self.blocks, c.reg.block)?.write(c.reg, c.mask, c.value),
            Entry::Assert(c) => {
                let value = block(&self.blocks, c.reg.block)?.read(c.reg)?;
                if !c.accepts(value) {
                    return Err(Fault::Assertion {
                        entry: self.progress.completed,
                        value,
                    }
                    .into());
                }
                Ok(())
            }
            Entry::ReadBatch { start, bytes } => self.receive(h, start, bytes, out),
            Entry::WriteBatch { start, data, fixed } => self.send(start, data, fixed),
            Entry::WriteBuffer {
                index,
                offset,
                data,
            } => buffers.put(h, index, offset, data),
            Entry::Ignore => Ok(()),
            Entry::Wait(_) | Entry::Poll { .. } => Err(Invalid::Context.into()),
        }
    }

    /// Synchronous transaction with checked work budget. No polls,
    /// waits or buffer operations are accepted.
    #[inline]
    pub fn execute_now<H: Clock + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
    ) -> Result<Progress> {
        self.begin(h, entries, out, &(), true)?;
        let result = entries.iter().try_for_each(|entry| {
            self.step(h, *entry, out, &mut ())?;
            self.progress.completed += 1;
            Ok(())
        });
        self.finish(h, result)
    }

    async fn poll_entry<H: Hal + ?Sized>(&self, h: &H, check: Check, bound: Bound) -> Result<()> {
        let b = block(&self.blocks, check.reg.block)?;
        let mut wait = Paced::start(h, crate::Wait::Poll(self.progress.completed), bound);
        loop {
            let value = b.read(check.reg)?;
            if check.accepts(value) {
                return wait.ready(Ok(()));
            }
            wait.not_yet(value).await?;
        }
    }
    async fn worker<H: Hal + ?Sized, B: Targets + ?Sized>(
        &mut self,
        h: &H,
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
        buffers: &mut B,
    ) -> Result<Progress> {
        self.begin(h, entries, out, buffers, false)?;
        for &entry in entries {
            let status = match entry {
                Entry::Wait(delay) => {
                    wait::delay(h, delay).await;
                    Ok(())
                }
                Entry::Poll {
                    check,
                    timeout,
                    short,
                } => {
                    let t = self.cfg.timeouts;
                    let bound = Bound::new(timeout, if short { t.short } else { t.normal });
                    self.poll_entry(h, check, bound).await
                }
                _ => self.step(h, entry, out, buffers),
            };
            if let Err(e) = status {
                return self.finish(h, Err(e));
            }
            self.progress.completed += 1;
        }
        self.finish(h, Ok(()))
    }
    /// Execute a register-only program with full preflight. A failed
    /// assertion or timeout leaves the committed prefix in [`Self::progress`].
    /// After cancellation call [`Self::abort`].
    pub async fn execute<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
    ) -> Result<Progress> {
        self.worker(h, entries, out, &mut ()).await
    }
    /// Execute a program that can also write enrolled command buffers.
    /// Buffer references and ranges are checked before any command.
    pub async fn execute_with<H: Hal + ?Sized, D: DmaBuffer>(
        &mut self,
        h: &H,
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
        buffers: &mut [Buffer<D>],
    ) -> Result<Progress> {
        self.worker(h, entries, out, buffers).await
    }
}
