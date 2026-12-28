//! Start, violation handling and stop of the write masters.

use crate::frame::Frames;
use crate::irq::{read, take};
use crate::regs as r;
use crate::wire::{Config, Kind, Layout, Port};
use crate::{Error, Invalid, Irq, IrqHandle, Result, Unsupported, Violation};
use hw::{Diag, DmaBuffer, Mmio, lifecycle::enter};

/// Lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Untouched mapping.
    Attached,
    /// Write masters configured, frames accepted.
    Running,
    /// Write masters off, no lease valid.
    Stopped,
    /// The hardware is gone.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Running=>Running,Stopped=>Stopped,Gone=>Failed,
    }
}

/// The write side of one front end.
pub struct Controller<M, D> {
    pub(crate) regs: M,
    pub(crate) buf: D,
    pub(crate) base: u64,
    pub(crate) cfg: Config,
    pub(crate) layout: Layout,
    pub(crate) frames: Frames,
    pub(crate) state: State,
    version: Option<u32>,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Validate the outputs and the buffer without touching the device.
    pub fn new(regs: M, buf: D, cfg: Config) -> Result<Self> {
        let layout = cfg.layout()?;
        let base = buf.bus_addr().0;
        let end = base.checked_add(layout.bytes as u64);
        if !base.is_multiple_of(256)
            || buf.len() < layout.bytes
            || end.is_none_or(|end| end > 1 << 40)
        {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            regs,
            buf,
            base,
            cfg,
            layout,
            frames: Frames::default(),
            state: State::Attached,
            version: None,
        })
    }
    /// Lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Revision seen by the last start.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Planes and the done bits the decoder must enable.
    #[must_use]
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }
    /// Give the buffer back. Stop first: a running write master still
    /// writes to it.
    pub fn into_buffers(self) -> (M, D) {
        (self.regs, self.buf)
    }
    /// The mapping for the interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            variant: self.cfg.variant,
        }
    }

    fn gone<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e == Error::Gone {
            enter(h, &mut self.state, State::Gone);
        }
        e
    }

    /// Set every write master up and enable the violation interrupts. The
    /// decoder's reset must be finished and its paths halted. Nothing is
    /// written to memory before the first [`Self::submit`].
    // linux: cam_vfe_resource_start(), cam_vfe_bus_ver3_start_wm()
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running => return Err(Invalid::State.into()),
            _ => {}
        }
        let v = self.cfg.variant;
        let top = v.top();
        let version = read(&self.regs, top.version).map_err(|e| self.gone(h, e))?;
        if self.cfg.expected.is_some_and(|want| want != version) {
            return Err(Unsupported::Version(version).into());
        }
        self.version = Some(version);
        self.frames.reset();
        self.regs.write(top.debug, 3);
        let banked = self.layout.planes().any(|p| p.row.contexts);
        if banked {
            self.regs
                .write(v.at(r::CONTEXT), u32::from(self.cfg.context));
        }
        for p in self.layout.planes() {
            let at = |rel| v.wm(p.row.wm, rel);
            self.regs.write(at(r::WM_PACKER), p.words.packer);
            self.regs.write(at(r::WM_PREFETCH), 1);
            self.regs.write(at(r::WM_PREFETCH_MAX), u32::MAX);
            if p.row.contexts {
                self.regs.write(at(r::WM_CONTEXT), 1 << self.cfg.context);
            }
            // The kernel enables the write master here, before it has an
            // address. The enable of the first frame does the same later.
            self.regs.write(at(r::WM_DEBUG_CFG), r::REPORT_CONSTRAINTS);
        }
        let [_, mask, clear, cmd] = top.irq;
        self.regs.write(v.at(r::BUS_CLEAR), u32::MAX);
        self.regs.write(v.at(r::BUS_IRQ_CMD), 1);
        self.regs.write(clear, u32::MAX);
        self.regs.write(cmd, 1);
        self.regs.write(v.at(r::BUS_MASK), r::BUS_ERRORS);
        let pixel = self
            .layout
            .planes()
            .any(|p| matches!(p.row.kind, Kind::Pixel | Kind::Blob(_)));
        let errors = if pixel { top.errors } else { 0 };
        self.regs.write(mask, r::TOP_BUS | errors);
        read(&self.regs, top.version).map_err(|e| self.gone(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Sort one acknowledged interrupt onto the outputs.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Result<Irq>) -> Result<Violation> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let irq = irq.map_err(|e| self.gone(h, e))?;
        Ok(Violation::decode(&irq, self.cfg.variant, &self.layout))
    }
    /// Acknowledge and sort what is pending, without an interrupt.
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Violation> {
        let irq = take(&self.regs, self.cfg.variant);
        self.on_irq(h, irq)
    }
    /// Why an output's write master refuses its setup, one bit per rule of
    /// `constraint_error_list`.
    // linux: cam_vfe_bus_ver3_get_constraint_errors()
    pub fn constraints(&self, port: Port) -> Result<u32> {
        let p = self.layout.plane(port);
        let p = p.ok_or(Invalid::Ports(port.flag().0))?;
        read(
            &self.regs,
            self.cfg.variant.wm(p.row.wm, r::WM_DEBUG_STATUS),
        )
    }

    /// Turn every write master off and drop all leases. Stop the decoder
    /// first, so that no line is on its way.
    // linux: cam_vfe_bus_ver3_stop_wm()
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let v = self.cfg.variant;
        self.regs.write(v.top().irq[1], 0);
        self.regs.write(v.at(r::BUS_MASK), 0);
        for p in self.layout.planes() {
            if p.row.contexts {
                self.regs
                    .write(v.at(r::CONTEXT), u32::from(self.cfg.context));
            }
            self.regs.write(v.wm(p.row.wm, r::WM_CFG), 0);
        }
        read(&self.regs, v.top().version).map_err(|e| self.gone(h, e))?;
        self.frames.reset();
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
