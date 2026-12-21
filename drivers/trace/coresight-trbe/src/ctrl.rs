//! Control and local PPI service. linux: coresight-trbe.c.
use crate::{
    Action, Caps, Capture, Errata, Fault, Invalid, Layout, Page, Result, Status, Unsupported,
    Window,
    error::bus,
    regs::{
        ABORT, ENABLE, IRQ, STOP, TRBBASER_EL1, TRBIDR_EL1, TRBLIMITR_EL1, TRBPTR_EL1, TRBSR_EL1,
        TRIGGER, WRAP,
    },
    wire::PAD,
};
use arm_sysreg::{
    Access, ID_AA64DFR0_EL1, Register, TraceSync,
    midr::MIDR_EL1,
    trace::{self, ENABLES, TRFCR_EL1},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// CPU port and mapping supplied.
    Attached,
    /// Installing the fill interval.
    Starting,
    /// Sink armed.
    Running,
    /// Synchronizing and disabling the trace sink.
    Draining,
    /// No more writes and capture available.
    Frozen,
    /// Call stop to quiesce before reuse.
    Failed,
    /// No buffer owned by hardware.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Draining => Handoff,
        Frozen => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}

/// Outcome of servicing the CPU-local interrupt.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Irq {
    /// Pending bit clear. No state changed.
    None,
    /// Unrelated interrupt cleared. Existing interval resumed.
    Continued,
    /// Capture ready. Keep the source paused until rearm or teardown.
    Full(Capture),
}

/// Read-only interrupt probe. Use only on this CPU while the mapping
/// remains valid. The owner rechecks the pending bit before service.
pub struct IrqHandle<S> {
    cpu: S,
}
impl<S: Access> IrqHandle<S> {
    /// Read the pending bit without touching local trace state.
    pub fn pending(&self) -> Result<bool> {
        Ok(Status(self.cpu.read(TRBSR_EL1).map_err(bus)?).pending())
    }
}

#[derive(Clone, Copy)]
struct Lease {
    caps: Caps,
    layout: Layout,
    control: u64,
}

/// One CPU-local trace buffer. All access is serialized with the source.
pub struct Controller<S, D> {
    cpu: S,
    buffer: D,
    va: u64,
    page: Page,
    extra: Errata,
    state: State,
    lease: Option<Lease>,
    armed: bool,
    paused: Option<u64>,
    capture: Option<Capture>,
}

impl<S: TraceSync, D: DmaBuffer> Controller<S, D> {
    /// Bind dedicated storage and its CPU virtual address. The mapping
    /// must stay stable through CPU-local shutdown and any retry.
    pub const fn new(cpu: S, buffer: D, va: u64, page: Page) -> Self {
        Self {
            cpu,
            buffer,
            va,
            page,
            extra: Errata::NONE,
            state: State::Attached,
            lease: None,
            armed: false,
            paused: None,
            capture: None,
        }
    }
    /// Add host-reported CPU workarounds without overriding detection.
    pub fn workarounds(&mut self, extra: Errata) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.extra = extra;
        Ok(())
    }
    /// Current lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Frozen capture, including any ETE padding.
    pub const fn snapshot(&self) -> Option<Capture> {
        self.capture
    }
    /// Take back the port and buffer only after release.
    #[allow(
        clippy::result_large_err,
        reason = "The pinned mapping stays with the caller for allocation-free recovery"
    )]
    pub fn into_parts(self) -> core::result::Result<(S, D), Self> {
        if matches!(self.state, State::Attached | State::Stopped) {
            Ok((self.cpu, self.buffer))
        } else {
            Err(self)
        }
    }
    fn reg(&self, r: Register) -> Result<u64> {
        self.cpu.read(r).map_err(bus)
    }
    fn write(&self, r: Register, v: u64) -> Result<()> {
        self.cpu.write(r, v).map_err(bus)
    }
    fn isb(&self) -> Result<()> {
        self.cpu.isb().map_err(bus)
    }
    fn check(&self, r: Register, v: u64) -> Result<()> {
        if self.reg(r)? != v {
            return Err(Fault::Write(r.encoding()).into());
        }
        Ok(())
    }
    /// Read capabilities on the CPU that will own this buffer.
    pub fn identify(&self) -> Result<Caps> {
        let dfr = self.reg(ID_AA64DFR0_EL1)?;
        if !matches!(dfr >> 44 & 15, 1..=14) {
            return Err(Unsupported::Extension.into());
        }
        Caps::decode(
            self.reg(MIDR_EL1)? as u32,
            dfr,
            self.reg(TRBIDR_EL1)?,
            self.extra,
        )
    }
    /// Read status for diagnostics without acknowledging it.
    pub fn status(&self) -> Result<Status> {
        self.reg(TRBSR_EL1).map(Status)
    }
    /// Read-only hard IRQ path. Mask and synchronize the PPI before stop.
    pub fn irq_handle(&self) -> Result<IrqHandle<S>>
    where
        S: Clone,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(IrqHandle {
            cpu: self.cpu.clone(),
        })
    }
    /// Program a contiguous fill-mode window before enabling the source.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized), window: Window) -> Result<Layout> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.install(h, window)
    }
    /// Reuse or replace the free window of this allocation, consuming the
    /// previous capture. Verify that the source is still paused.
    pub fn rearm(&mut self, h: &(impl Barrier + Diag + ?Sized), window: Window) -> Result<Layout> {
        if self.state != State::Frozen {
            return Err(Invalid::State.into());
        }
        self.install(h, window)
    }
    fn install(&mut self, h: &(impl Barrier + Diag + ?Sized), window: Window) -> Result<Layout> {
        let caps = self.identify()?;
        let layout = window.layout(caps, self.va, self.buffer.len(), self.page)?;
        let prior = self.reg(TRBLIMITR_EL1)?;
        let filter = self.reg(TRFCR_EL1)?;
        if prior & ENABLE != 0 || self.status()?.pending() || filter & ENABLES != 0 {
            return Err(Fault::Busy.into());
        }
        if let Some(old) = self.lease
            && (old.caps != caps
                || prior != old.control
                || self.reg(TRBBASER_EL1)? != old.layout.base
                || self.paused.map(trace::paused) != Some(filter))
        {
            return Err(Fault::Changed.into());
        }
        enter(h, &mut self.state, State::Starting);
        let lease = Lease {
            caps,
            layout,
            control: layout.control(prior),
        };
        self.capture = None;
        self.lease = Some(lease);
        let r = self.program(h, lease);
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r.map(|()| layout)
    }
    fn clear(&self) -> Result<()> {
        self.write(TRBSR_EL1, 0)?;
        self.isb()?;
        let status = self.status()?;
        if status.0 & (IRQ | STOP | TRIGGER | WRAP | ABORT) != 0 {
            return Err(Fault::Write(TRBSR_EL1.encoding()).into());
        }
        Ok(())
    }
    fn program(&mut self, h: &(impl Barrier + ?Sized), lease: Lease) -> Result<()> {
        let l = lease.layout;
        self.clear()?;
        self.write(TRBBASER_EL1, l.base)?;
        self.write(TRBPTR_EL1, l.write)?;
        self.write(TRBLIMITR_EL1, lease.control)?;
        self.isb()?;
        self.check(TRBBASER_EL1, l.base)?;
        self.check(TRBPTR_EL1, l.write)?;
        self.check(TRBLIMITR_EL1, lease.control)?;
        self.enable(h, lease)
    }
    fn filter(&self, v: u64) -> Result<()> {
        trace::write(&self.cpu, v).map_err(bus)?;
        self.check(TRFCR_EL1, v)
    }
    fn enable(&mut self, h: &(impl Barrier + ?Sized), lease: Lease) -> Result<()> {
        let l = lease.layout;
        self.buffer.sync_for_device(l.offset, l.reserved);
        h.fence(Fence::DmaWrite);
        self.armed = true;
        self.write(TRBLIMITR_EL1, lease.control | ENABLE)?;
        self.isb()?;
        if lease.caps.errata.contains(Errata::SYNC) {
            self.isb()?;
        }
        self.check(TRBLIMITR_EL1, lease.control | ENABLE)?;
        if let Some(old) = self.paused {
            self.filter(old)?;
            self.paused = None;
        }
        Ok(())
    }
    fn drain(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        self.cpu.tsb_csync().map_err(bus)?;
        h.fence(Fence::Full);
        Ok(())
    }
    fn disable(&mut self, h: &(impl Barrier + ?Sized), lease: Lease) -> Result<()> {
        if !self.armed {
            return Ok(());
        }
        if self.reg(MIDR_EL1)? as u32 != lease.caps.midr
            || self.reg(TRBLIMITR_EL1)? & !ENABLE != lease.control
            || self.reg(TRBBASER_EL1)? != lease.layout.base
        {
            return Err(Fault::Changed.into());
        }
        let current = self.reg(TRFCR_EL1)?;
        let old = *self.paused.get_or_insert(current);
        if current != old && current != trace::paused(old) {
            return Err(Fault::Changed.into());
        }
        self.filter(trace::paused(old))?;
        self.drain(h)?;
        self.write(TRBLIMITR_EL1, lease.control)?;
        if lease.caps.errata.contains(Errata::DRAIN) {
            self.drain(h)?;
        }
        self.isb()?;
        self.check(TRBLIMITR_EL1, lease.control)?;
        self.armed = false;
        h.fence(Fence::DmaRead);
        self.buffer
            .sync_for_cpu(lease.layout.offset, lease.layout.reserved);
        Ok(())
    }
    /// Handle the PPI in the owner's serialized CPU-local context.
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Irq> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !self.status()?.pending() {
            return Ok(Irq::None);
        }
        Ok(match self.finish(h, true)? {
            Some(c) => Irq::Full(c),
            None => Irq::Continued,
        })
    }
    /// Freeze a partial or full capture, acknowledging a racing wrap.
    pub fn freeze(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Capture> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.finish(h, false)?.ok_or_else(|| Fault::Changed.into())
    }
    fn finish(&mut self, h: &(impl Barrier + Diag + ?Sized), irq: bool) -> Result<Option<Capture>> {
        enter(h, &mut self.state, State::Draining);
        let result = self.collect(h, irq);
        let next = match result {
            Ok(Some(c)) => {
                self.capture = Some(c);
                State::Frozen
            }
            Ok(None) => State::Running,
            Err(_) => State::Failed,
        };
        enter(h, &mut self.state, next);
        result
    }
    fn collect(&mut self, h: &(impl Barrier + ?Sized), irq: bool) -> Result<Option<Capture>> {
        let lease = self.lease.ok_or(Invalid::State)?;
        self.disable(h, lease)?;
        let status = self.status()?;
        let ptr = self.reg(TRBPTR_EL1)?;
        if status.pending() {
            self.write(TRBSR_EL1, status.0 & !IRQ)?;
            self.isb()?;
            if self.status()?.pending() {
                return Err(Fault::Write(TRBSR_EL1.encoding()).into());
            }
        }
        let action = status.action(ptr, lease.layout.base, lease.caps.errata);
        if action == Action::Fatal {
            return Err(Fault::Abort(status.0).into());
        }
        let capture = lease.layout.capture(status, ptr, action == Action::Full)?;
        if irq && action != Action::Full {
            if ptr >= lease.layout.limit {
                return Err(Fault::Pointer.into());
            }
            self.clear()?;
            self.enable(h, lease)?;
            return Ok(None);
        }
        Ok(Some(capture))
    }
    /// Copy the logical stream, replacing unsafe leading bytes with ETE
    /// ignore packets. Returns the number of bytes copied. Pass the
    /// capture's padding as the starting position to copy only the trace.
    pub fn read(&self, position: usize, out: &mut [u8]) -> Result<usize> {
        if self.state != State::Frozen {
            return Err(Invalid::State.into());
        }
        let c = self.capture.ok_or(Invalid::State)?;
        let remaining = (c.padding + c.bytes)
            .checked_sub(position)
            .ok_or(Invalid::Read)?;
        let n = remaining.min(out.len());
        let pad = c.padding.saturating_sub(position).min(n);
        out[..pad].fill(PAD);
        if n > pad {
            self.buffer
                .read_bytes(c.offset + position + pad, &mut out[pad..n]);
        }
        Ok(n)
    }
    /// Release a disabled sink, or quiesce it first. Keep tracing
    /// prohibited if the source was still running. Stop the source before
    /// teardown to release its own claim and restore its idle filter.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Draining);
        self.capture = None;
        let result = self.release(h);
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
    fn release(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if let Some(lease) = self.lease {
            self.disable(h, lease)?;
            if self.reg(MIDR_EL1)? as u32 != lease.caps.midr
                || self.reg(TRBLIMITR_EL1)? & ENABLE != 0
            {
                return Err(Fault::Changed.into());
            }
            self.clear()?;
            for r in [TRBLIMITR_EL1, TRBPTR_EL1, TRBBASER_EL1] {
                self.write(r, 0)?;
                self.isb()?;
                self.check(r, 0)?;
            }
            self.lease = None;
            self.paused = None;
        }
        Ok(())
    }
}
