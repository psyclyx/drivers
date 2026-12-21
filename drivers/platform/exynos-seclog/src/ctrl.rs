//! Coherent memory handoff and bounded worker operations.
//! linux: exynos_seclog_probe, exynos_seclog_irq_handler and exynos_seclog_worker.
use crate::{
    Error, Fault, Invalid, Result,
    wire::{self, CPUS, Entry, HEADER, INFO, INITIAL, READ, RETURN, Report, SLOT, START, WRITE},
};
use hw::{
    Barrier, Diag, DmaBuffer, Fence,
    error::{BusError, Kind},
    lifecycle::enter,
};
use smccc::Monitor;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Region private to the host.
    Attached,
    /// A registration may be live.
    Pending,
    /// Monitor owns the producer side.
    Registered,
}
hw::staged! {
    State {
        Attached => Attached,
        Pending => Handoff,
        Registered => Running,
    }
}
/// Platform interrupt routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Hardware interrupt ID passed to EL3.
    pub hwirq: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Snapshot {
    write: u32,
    read: u32,
    wrap: u32,
    start: u64,
    initial: u64,
}
#[derive(Clone, Copy)]
struct Cursor {
    read: u32,
    next: u32,
}

/// One registered physical window with independent per-CPU cursors.
/// Keep the backing reservation pinned even if the controller is dropped.
pub struct Controller<D> {
    buf: D,
    cfg: Config,
    state: State,
    enabled: bool,
    cursors: [Option<Cursor>; CPUS],
}
impl<D: DmaBuffer> Controller<D> {
    /// Validate a dedicated mapping without performing I/O. On failure
    /// return the original mapping to its owner.
    pub fn new(buf: D, cfg: Config) -> core::result::Result<Self, (Error, D)> {
        if let Err(e) = wire::frame(buf.bus_addr(), buf.len(), cfg.hwirq) {
            return Err((e, buf));
        }
        Ok(Self {
            buf,
            cfg,
            state: State::Attached,
            enabled: true,
            cursors: [None; CPUS],
        })
    }
    /// Current ownership of the reserved area.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Release only when the host has exclusive ownership.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.state == State::Attached {
            Ok(self.buf)
        } else {
            Err(self)
        }
    }
    /// Confirm a platform reset has retired all monitor accesses.
    /// Disable and synchronize the interrupt first.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag)) {
        h.fence(Fence::Full);
        self.cursors.fill(None);
        enter(h, &mut self.state, State::Attached);
    }
    /// Register the reserved area. Install the edge handler first.
    /// A lost or ambiguous reply pins the mapping until reset.
    pub fn register(
        &mut self,
        h: &(impl Barrier + Diag),
        monitor: &mut impl Monitor,
    ) -> Result<Report> {
        if self.state != State::Attached {
            return Err(Invalid::State.into());
        }
        let frame = wire::frame(self.buf.bus_addr(), self.buf.len(), self.cfg.hwirq)?;
        self.buf.sync_for_device(0, wire::BYTES);
        h.fence(Fence::DmaWrite);
        enter(h, &mut self.state, State::Pending);
        let answer = monitor.invoke(frame).map_err(|e| match e.bus_kind() {
            Kind::Gone => Error::Gone,
            kind => Fault::Transport(kind).into(),
        })?;
        h.fence(Fence::Full);
        let report = Report::parse(answer[0]);
        match report {
            Ok(_) => enter(h, &mut self.state, State::Registered),
            Err(Error::Device(Fault::Duplicate | Fault::Status(_))) => {}
            Err(_) => enter(h, &mut self.state, State::Attached),
        }
        report
    }
    /// Enable log delivery or discard pending messages at the next IRQ.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }
    /// Whether the consumer is configured to deliver records.
    pub const fn enabled(&self) -> bool {
        self.enabled
    }

    fn check(&self) -> Result<()> {
        if self.state != State::Registered {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn snapshot(&self, h: &impl Barrier, base: usize) -> Snapshot {
        self.buf.sync_for_cpu(base + WRITE, 4);
        let write = self.buf.read_u32_le(base + WRITE);
        h.fence(Fence::DmaRead);
        self.buf.sync_for_cpu(base + READ, INFO - READ);
        Snapshot {
            write,
            read: self.buf.read_u32_le(base + READ),
            wrap: self.buf.read_u32_le(base + RETURN),
            start: self.buf.read_u64_le(base + START),
            initial: self.buf.read_u64_le(base + INITIAL),
        }
    }
    fn verify(&self, h: &impl Barrier, base: usize, s: Snapshot) -> Result<()> {
        h.fence(Fence::DmaRead);
        if self.snapshot(h, base) != s {
            return Err(Fault::Changed.into());
        }
        Ok(())
    }
    fn commit(&mut self, h: &impl Barrier, base: usize, count: u32, clear: bool) {
        // Keep payload reads before the first store that releases space.
        h.fence(Fence::Full);
        if clear {
            self.buf.write_u32_le(base + RETURN, 0);
            self.buf.sync_for_device(base + RETURN, 4);
            h.fence(Fence::DmaWrite);
        }
        self.buf.write_u32_le(base + READ, count);
        self.buf.sync_for_device(base + READ, 4);
        h.fence(Fence::DmaWrite);
    }
    /// Bottom half for a rising interrupt. Return one bit per ready
    /// CPU. In discard mode, retire all observed messages instead.
    /// The top half only needs to schedule work.
    pub fn on_irq(&mut self, h: &impl Barrier) -> Result<u8> {
        self.check()?;
        let mut mask = 0;
        for cpu in 0..CPUS {
            let base = cpu * SLOT;
            let s = self.snapshot(h, base);
            if !self.enabled {
                self.drop_batch(h, cpu, s)?;
            } else if s.write != s.read {
                mask |= 1 << cpu;
            }
        }
        Ok(mask)
    }
    fn drop_batch(&mut self, h: &impl Barrier, cpu: usize, s: Snapshot) -> Result<()> {
        let base = cpu * SLOT;
        self.verify(h, base, s)?;
        self.commit(h, base, s.write, s.wrap != 0);
        self.cursors[cpu] = None;
        Ok(())
    }
    /// Drop a corrupt batch without following any firmware pointers.
    pub fn discard(&mut self, h: &impl Barrier, cpu: u8) -> Result<()> {
        self.check()?;
        let slot = slot(cpu)?;
        self.drop_batch(h, slot, self.snapshot(h, slot * SLOT))
    }
    /// Consume at most one record. A short output buffer or changed
    /// snapshot leaves the record pending. Ignore all output on error.
    pub fn pop(&mut self, h: &impl Barrier, cpu: u8, out: &mut [u8]) -> Result<Option<Entry>> {
        self.check()?;
        if !self.enabled {
            return Err(Invalid::State.into());
        }
        let slot = slot(cpu)?;
        let base = slot * SLOT;
        let s = self.snapshot(h, base);
        if s.write == s.read {
            return Ok(None);
        }
        wire::pending(s.read, s.write, s.wrap)?;
        let returning = s.wrap != 0 && s.wrap == s.read;
        let physical = self.buf.bus_addr_at(base).0;
        let address = if returning {
            s.initial
        } else if let Some(cursor) = self.cursors[slot] {
            if cursor.read != s.read {
                return Err(Fault::Changed.into());
            }
            physical + u64::from(cursor.next)
        } else {
            s.start
        };
        let relative = wire::offset(physical, address)?;
        let off = base + relative;
        self.buf.sync_for_cpu(off, HEADER);
        let n = self.buf.read_u32_le(off);
        let next = wire::advance(relative, n)?;
        let len = n as usize;
        let dst = out.get_mut(..len).ok_or(Invalid::Output(len))?;
        let entry = Entry {
            len,
            seconds: self.buf.read_u32_le(off + 4),
            micros: self.buf.read_u32_le(off + 8),
        };
        if len != 0 {
            self.buf.sync_for_cpu(off + HEADER, len);
            self.buf.read_bytes(off + HEADER, dst);
        }
        self.verify(h, base, s)?;
        let read = s.read.wrapping_add(1);
        self.commit(h, base, read, returning);
        // An append between verification and acknowledgement belongs to
        // this same batch. A producer that saw an empty queue can instead
        // publish a new START. Read its publication back after the store.
        let more = if read == s.write {
            h.fence(Fence::Full);
            let after = self.snapshot(h, base);
            after.write != read && after.start == s.start
        } else {
            true
        };
        self.cursors[slot] = more.then_some(Cursor {
            read,
            next: next as u32,
        });
        Ok(Some(entry))
    }
}
fn slot(cpu: u8) -> Result<usize> {
    if usize::from(cpu) >= CPUS {
        return Err(Invalid::Cpu(cpu).into());
    }
    Ok(usize::from(cpu))
}
