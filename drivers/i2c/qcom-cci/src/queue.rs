//! Hardware submission and completion. Linux `cam_cci_data_queue`,
//! `cam_cci_load_report_cmd`, `cam_cci_read`, `cam_cci_burst_read`
//! and `cam_cci_irq`.

use crate::ctrl::read;
use crate::regs as r;
use crate::wire::{Plan, command as cmd, read_words};
use crate::{
    Controller, Error, Fault, Invalid, Master, Operation, Queue, Result, State, Unsupported, Wait,
};
use hw::{Diag, Mmio, Sleep, ignore, wait};
use i2c::Addr;

/// Per-master transfer status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// No transfer owns this master.
    Idle,
    /// A queue has been started.
    Running,
    /// Requires a local reset before reuse.
    Failed,
}

/// Transfer progress after one service pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// More FIFO data or a completion interrupt is needed.
    Pending,
    /// The requested transaction has completed.
    Complete,
}

/// Shared interrupt snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// IRQ_STATUS_0.
    pub status: u32,
    /// IRQ_STATUS_1.
    pub fifo: u32,
}
impl Irq {
    /// No active source in either bank.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.status == 0 && self.fifo == 0
    }
    /// A transfer-related source on this master.
    #[must_use]
    pub const fn pending(self, m: Master) -> bool {
        self.status & m.events() != 0 || self.fifo & m.threshold() != 0
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Transfer {
    pub(crate) status: Status,
    queue: Queue,
    receive: u16,
    drained: u32,
    report_id: u8,
    sync: Option<crate::SyncPoint>,
    irq: Irq,
}
impl Transfer {
    pub(crate) const IDLE: Self = Self {
        status: Status::Idle,
        queue: Queue::Priority,
        receive: 0,
        drained: 0,
        report_id: 0,
        sync: None,
        irq: Irq { status: 0, fifo: 0 },
    };
}

/// A register handle for the shared interrupt handler.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(M);

impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge both banks. Mask a read watermark until the
    /// owner has drained the FIFO. Serialize with that rearm operation.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

#[inline]
fn take<M: Mmio>(regs: &M) -> Result<Irq> {
    let irq = Irq {
        status: read(regs, r::IRQ_STATUS_0)?,
        fifo: read(regs, r::IRQ_STATUS_1)?,
    };
    if !irq.is_empty() {
        regs.write(r::IRQ_CLEAR_0, irq.status);
        regs.write(r::IRQ_CLEAR_1, irq.fifo);
        let mut pause = 0;
        for m in Master::ALL {
            if irq.status & m.read_done() == 0 {
                pause |= irq.fifo & m.threshold();
            }
        }
        if pause != 0 {
            let mask = read(regs, r::IRQ_MASK_1)?;
            regs.write(r::IRQ_MASK_1, mask & !pause);
        }
        regs.write(r::IRQ_GLOBAL_CLEAR_CMD, 1);
    }
    Ok(irq)
}

impl<M: Mmio> Controller<M> {
    /// A clone of the mapping, independent of the controller borrow.
    #[inline]
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }

    /// Distribute one acknowledged snapshot to both active masters. The
    /// returned mask identifies which should be serviced.
    #[inline]
    pub fn on_irq(&mut self, snapshot: Result<Irq>) -> Result<u8> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let irq = match snapshot {
            Err(Error::Gone) => {
                self.state = State::Gone;
                return Err(Error::Gone);
            }
            r => r?,
        };
        let mut pending = 0;
        for m in Master::ALL {
            let t = &mut self.transfers[m as usize];
            if t.status == Status::Running && irq.pending(m) {
                t.irq.status |= irq.status & m.events();
                t.irq.fifo |= irq.fifo & m.threshold();
                pending |= 1 << m as u8;
            }
        }
        Ok(pending)
    }

    pub(crate) fn rearm(&self, m: Master) -> Result<()> {
        if self.revision.is_some_and(crate::Revision::burst) {
            let mask = read(&self.regs, r::IRQ_MASK_1)?;
            if mask & m.threshold() == 0 {
                self.regs.write(r::IRQ_MASK_1, mask | m.threshold());
            }
        }
        Ok(())
    }

    pub(crate) fn validate(&self, m: Master, addr: Addr, op: Operation<'_>) -> Result<(u8, Plan)> {
        let version = self.running(m)?;
        if self.status(m) != Status::Idle {
            return Err(Invalid::Busy(m as u8).into());
        }
        let sid = addr.seven_bit().ok_or(Unsupported::Address(addr.raw()))?;
        let plan = op.plan(version, self.cfg.source_hz)?;
        if let Some(next) = plan.sync {
            // The CID selector for a CSID is shared by both masters.
            for master in Master::ALL {
                let t = &self.transfers[master as usize];
                if t.status != Status::Idle
                    && let Some(active) = t.sync
                    && active.csid == next.csid
                    && active.cid != next.cid
                {
                    return Err(Invalid::Busy(master as u8).into());
                }
            }
        }
        Ok((sid, plan))
    }

    /// Load and start one transfer after checking all counts, flags and
    /// address bits. The input bytes may be reused as soon as this returns.
    #[inline]
    pub fn submit(&mut self, m: Master, addr: Addr, op: Operation<'_>) -> Result<()> {
        let (sid, plan) = self.validate(m, addr, op)?;
        let result = self.load(m, sid, op, plan);
        self.finish(m, result)
    }

    #[inline]
    fn load(&mut self, m: Master, sid: u8, op: Operation<'_>, p: Plan) -> Result<()> {
        let q = p.queue;
        let count = r::queue(r::I2C_M0_Q0_CUR_WORD_CNT, m, q);
        let actual = read(&self.regs, count)?;
        if actual != 0 {
            return Err(Fault::Queue {
                expected: 0,
                actual,
            }
            .into());
        }
        let level = read(&self.regs, r::master(r::I2C_M0_READ_BUF_LEVEL, m))?;
        if level != 0 {
            return Err(Fault::Fifo {
                remaining: 0,
                level,
            }
            .into());
        }
        self.ack(m.events(), m.threshold());
        self.rearm(m)?;
        let t = &mut self.transfers[m as usize];
        let load = r::queue(r::I2C_M0_Q0_LOAD_DATA, m, q);
        let mut push = |v| self.regs.write(load, v);
        if let Some(sync) = p.sync {
            self.regs.write(
                r::SET_CID_SYNC_TIMER.at(usize::from(sync.csid), 4),
                u32::from(sync.cid),
            );
        }
        push(cmd::SET_PARAM | u32::from(sid) << 4 | u32::from(self.cfg.retries.nack) << 16);
        if let Some(sync) = p.sync {
            push(cmd::WAIT_SYNC | u32::from(sync.line) << 4);
        } else {
            push(cmd::LOCK);
        }
        op.emit(self.cfg.source_hz, &mut push)?;
        if p.sync.is_none() {
            push(cmd::UNLOCK);
        }
        if p.receive == 0 {
            push(cmd::REPORT | u32::from(t.report_id) << 4);
            t.report_id = (t.report_id + 1) & 15;
        }
        let actual = read(&self.regs, count)?;
        if actual != p.words {
            return Err(Fault::Queue {
                expected: p.words,
                actual,
            }
            .into());
        }
        self.regs
            .write(r::queue(r::I2C_M0_Q0_EXEC_WORD_CNT, m, q), p.words);
        *t = Transfer {
            status: Status::Running,
            queue: q,
            receive: p.receive,
            sync: p.sync,
            report_id: t.report_id,
            ..Transfer::IDLE
        };
        self.regs.write(r::QUEUE_START, m.start(q));
        Ok(())
    }

    /// Service pending status on this master. Pass an empty slice for
    /// writes. For reads, pass the full destination on each invocation.
    #[inline]
    pub fn service(&mut self, m: Master, output: &mut [u8]) -> Result<Progress> {
        self.running(m)?;
        let t = self.transfers[m as usize];
        if t.status != Status::Running {
            return Err(Invalid::State.into());
        }
        if output.len() != usize::from(t.receive) {
            return Err(Invalid::Buffer {
                need: usize::from(t.receive),
                have: output.len(),
            }
            .into());
        }
        let result = self.process(m, t, output);
        self.finish(m, result)
    }

    fn process(&mut self, m: Master, t: Transfer, output: &mut [u8]) -> Result<Progress> {
        if t.irq.is_empty() {
            return Ok(Progress::Pending);
        }
        self.transfers[m as usize].irq = Transfer::IDLE.irq;
        if t.irq.status & m.nack(t.queue) != 0 {
            return Err(Fault::Nack {
                master: m as u8,
                queue: t.queue as u8,
            }
            .into());
        }
        let error = t.irq.status & m.errors();
        if error != 0 {
            return Err(Fault::Bus(error).into());
        }
        let done = if t.receive != 0 {
            let complete = t.irq.status & m.read_done() != 0;
            if complete || t.irq.fifo & m.threshold() != 0 {
                self.drain(m, t, output, complete)?;
                self.rearm(m)?;
            }
            complete
        } else {
            t.irq.status & m.report(t.queue) != 0
        };
        if done {
            self.transfers[m as usize].status = Status::Idle;
            Ok(Progress::Complete)
        } else {
            Ok(Progress::Pending)
        }
    }

    fn drain(&mut self, m: Master, t: Transfer, output: &mut [u8], done: bool) -> Result<()> {
        let level = read(&self.regs, r::master(r::I2C_M0_READ_BUF_LEVEL, m))?;
        let remaining = read_words(t.receive) - t.drained;
        let limit = self.running(m)?.max_level();
        if level > limit || level > remaining || (done && level != remaining) {
            return Err(Fault::Fifo { remaining, level }.into());
        }
        let fifo = r::master(r::I2C_M0_READ_DATA, m);
        let mut check = false;
        for n in t.drained..t.drained + level {
            let data = self.regs.read(fifo);
            check |= data == u32::MAX;
            for (i, b) in data.to_le_bytes().into_iter().enumerate() {
                // The first byte carries the controller's target tag.
                let index = n as usize * 4 + i;
                if index != 0 && index <= output.len() {
                    output[index - 1] = b;
                }
            }
        }
        // Data may legitimately be all ones. Disambiguate from loss of
        // the host by reading a register with reserved bits.
        if check {
            read(&self.regs, r::master(r::I2C_M0_MISC_CTL, m))?;
        }
        self.transfers[m as usize].drained += level;
        Ok(())
    }

    /// Poll the shared status and advance one master. The other master's
    /// status stays latched until its own service pass.
    #[inline]
    pub fn poll(&mut self, m: Master, output: &mut [u8]) -> Result<Progress> {
        self.running(m)?;
        self.on_irq(take(&self.regs))?;
        self.service(m, output)
    }

    /// Wait for an issued transfer. On error, halt and reset this master.
    /// A continuing read gets a new watchdog only after forward progress.
    pub async fn wait<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        m: Master,
        output: &mut [u8],
    ) -> Result<()> {
        self.running(m)?;
        if self.status(m) != Status::Running {
            return Err(Invalid::State.into());
        }
        let idx = m as usize;
        let need = usize::from(self.transfers[idx].receive);
        if output.len() != need {
            return Err(Invalid::Buffer {
                need,
                have: output.len(),
            }
            .into());
        }
        let label = Wait::Transfer {
            master: m as u8,
            queue: self.transfers[idx].queue as u8,
        };
        loop {
            let drained = self.transfers[idx].drained;
            let polled = wait::until(h, label, self.cfg.timeouts.transfer, || {
                match self.poll(m, output) {
                    Ok(Progress::Pending) if self.transfers[idx].drained == drained => None,
                    other => Some(other),
                }
            })
            .await;
            let result = polled
                .map_err(Error::from)
                .and_then(core::convert::identity);
            match result {
                Ok(Progress::Complete) => return Ok(()),
                Ok(Progress::Pending) => (),
                Err(Error::Gone) => return Err(Error::Gone),
                Err(e) => {
                    let cleanup = self.recover(h, m).await;
                    if cleanup == Err(Error::Gone) {
                        return cleanup;
                    }
                    ignore(h, Wait::Recovery(m as u8), cleanup);
                    return Err(e);
                }
            }
        }
    }
}
