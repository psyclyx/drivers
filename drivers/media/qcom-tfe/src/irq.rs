//! Two-tier IRQ acknowledge, address capture and frame retirement.
//! Linux `cam_tfe_irq`, `cam_tfe_bus_bufdone_bottom_half` and
//! `cam_tfe_bus_get_last_consumed_addr`.
use crate::{
    Controller, Error, Fault, Invalid, Outputs, Path, Paths, Port, Result, State, ctrl::read,
    regs as r,
};
use hw::{Diag, Mmio};

/// Top error bits for the four inputs.
pub const TOP_ERRORS: u32 = 0x000f_0f00;
/// Top protocol violation bits.
pub const VIOLATIONS: u32 = 0x3f;
/// Write bus constraint, bus violation and image size errors.
pub const BUS_ERRORS: u32 = 0xd000_0000;

/// Top and bus interrupt snapshot plus client addresses.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Top status in register order.
    pub top: [u32; 3],
    /// Write bus interrupt status.
    pub bus: [u32; 2],
    /// CCIF violation, overflow and image size status.
    pub violations: [u32; 3],
    consumed: [u32; 10],
}
impl Irq {
    /// No event.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.top == [0; 3] && self.bus == [0; 2]
    }
    /// Completed composite groups.
    #[must_use]
    #[inline]
    pub const fn groups(&self) -> u8 {
        (self.bus[0] >> 8) as u8
    }
    /// Last consumed address for a signaled group. Only inspect configured
    /// ports in that group.
    #[must_use]
    #[inline]
    pub fn consumed(&self, port: Port) -> Option<u32> {
        (self.groups() & (1 << port.group()) != 0).then_some(self.consumed[port.wm()])
    }
    /// Unexpected reset, input error or write bus violation.
    #[must_use]
    #[inline]
    pub fn fatal(&self) -> bool {
        self.top[0] & (TOP_ERRORS | 1) != 0
            || self.top[2] & VIOLATIONS != 0
            || self.bus[0] & BUS_ERRORS != 0
            || self.violations != [0; 3]
    }
    pub(crate) fn check(&self) -> Result<()> {
        if self.fatal() {
            return Err(Fault::Interrupt {
                top: self.top[0],
                detail: self.top[2],
                bus: self.bus[0],
            }
            .into());
        }
        Ok(())
    }
}

/// Decoded input events and newly available frame tags.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    /// Start-of-frame paths.
    pub sof: Paths,
    /// End-of-frame paths.
    pub eof: Paths,
    /// Two programmable line markers per path.
    pub epoch: [Paths; 2],
    /// Write bus register-update groups.
    pub updates: u8,
    /// Ports with completed buffers.
    pub outputs: Outputs,
    /// One bit per newly completed software lease.
    pub ready: u8,
}
impl Events {
    /// Decode active inputs without mutating the controller.
    #[must_use]
    #[inline]
    pub fn decode(status: u32, bus: u32, active: Paths) -> Self {
        let mut paths = [Paths::NONE; 4];
        for p in Path::ALL {
            if active.contains(p.flag()) {
                for (i, mask) in paths.iter_mut().enumerate() {
                    if p.events(status) & (1 << i) != 0 {
                        *mask |= p.flag();
                    }
                }
            }
        }
        Self {
            sof: paths[0],
            eof: paths[1],
            epoch: [paths[2], paths[3]],
            updates: (bus & 15) as u8,
            ..Self::default()
        }
    }
}

/// Independent MMIO handle for interrupt acknowledgment.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    outputs: Outputs,
}
impl<M: Mmio> IrqHandle<M> {
    /// Acknowledge top and bus latches and snapshot last-consumed addresses.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.outputs)
    }
}
#[inline]
pub(crate) fn addresses(m: &impl Mmio, active: Outputs, irq: &mut Irq) -> Result<()> {
    for p in Port::ALL {
        if active.contains(p.flag()) && irq.groups() & (1 << p.group()) != 0 {
            irq.consumed[p.wm()] = read(m, p.reg(r::WM_ADDR_STATUS_0))?;
        }
    }
    Ok(())
}
#[inline]
pub(crate) fn take(m: &impl Mmio, active: Outputs) -> Result<Irq> {
    let mut irq = Irq::default();
    for (i, v) in irq.top.iter_mut().enumerate() {
        *v = read(m, r::TOP_IRQ_STATUS.at(i, 4))?;
    }
    if irq.is_empty() {
        return Ok(irq);
    }
    for (i, &v) in irq.top.iter().enumerate() {
        m.write(r::TOP_IRQ_CLEAR.at(i, 4), v);
    }
    m.write(r::TOP_IRQ_CMD, 1);
    if irq.top[0] & 2 != 0 {
        for (i, v) in irq.bus.iter_mut().enumerate() {
            *v = read(m, r::BUS_IRQ_STATUS.at(i, 4))?;
            m.write(r::BUS_IRQ_CLEAR.at(i, 4), *v);
        }
        irq.violations = [
            read(m, r::CCIF_VIOLATION_STATUS)?,
            read(m, r::OVERFLOW_STATUS)?,
            read(m, r::IMAGE_SIZE_VIOLATION_STATUS)?,
        ];
        addresses(m, active, &mut irq)?;
        m.write(r::BUS_IRQ_CMD, 1);
        if irq.violations[1] != 0 {
            m.write(r::OVERFLOW_STATUS_CLEAR, irq.violations[1]);
        }
    }
    Ok(irq)
}

/// Sensor, pipeline and bus diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Metrics {
    /// Horizontal and vertical timing status.
    pub sensor: [u32; 2],
    /// Sensor frame count register.
    pub frames: u32,
    /// Pixel, line, stall and always-on counters.
    pub counts: [u32; 4],
    /// Input and IQ block status in increasing bank order.
    pub modules: [u32; 14],
    /// Top configuration violation latch.
    pub violation: u32,
}
impl Metrics {
    /// Measured horizontal blanking clocks.
    #[must_use]
    pub const fn horizontal(self) -> u16 {
        (self.sensor[0] & 0x3fff) as u16
    }
    /// Minimum or unequal horizontal blanking violation.
    #[must_use]
    pub const fn bad_blanking(self) -> bool {
        self.sensor[0] & 0xc000 != 0
    }
}

impl<M: Mmio, D> Controller<M, D> {
    /// Clone the aperture and fixed output selection for a hard IRQ handler.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            outputs: self.layout.outputs,
        }
    }
    /// Retire completed buffers. A fatal error disables capture on all
    /// inputs. No frame is available to clients until successful recovery.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, irq: Irq) -> Result<Events> {
        self.ready()?;
        irq.check().map_err(|e| self.fail(h, e))?;
        let mut events = Events::decode(irq.top[1], irq.bus[0], self.layout.paths);
        if irq.groups() != 0 {
            for i in 0..10 {
                if let Some(p) = self.layout.planes[i]
                    && let Some(addr) = irq.consumed(p.port)
                {
                    events.ready |= self.retire(p, addr).map_err(|e| self.fail(h, e))?;
                    events.outputs |= p.port.flag();
                }
            }
        }
        Ok(events)
    }
    /// A dual slave observes completion through the master's IRQ, then
    /// reads its own consumed addresses. Both sides must use the same
    /// group selection and matching frame cadence.
    #[inline]
    pub fn on_master_irq<H: Diag + ?Sized>(&mut self, h: &H, master: &Irq) -> Result<Events> {
        self.ready()?;
        if !self.cfg.sync().slave() {
            return Err(Invalid::State.into());
        }
        let mut local = *master;
        addresses(&self.regs, self.layout.outputs, &mut local).map_err(|e| self.fail(h, e))?;
        self.on_irq(h, local)
    }
    /// Take and handle one interrupt on the owner.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Events> {
        self.ready()?;
        let irq = take(&self.regs, self.layout.outputs).map_err(|e| self.fail(h, e))?;
        self.on_irq(h, irq)
    }
    /// Read diagnostics on a powered device. Counters can legitimately
    /// reach all ones. Use a trailing revision read as a presence check.
    pub fn metrics(&self) -> Result<Metrics> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        let m = &self.regs;
        let report = Metrics {
            sensor: core::array::from_fn(|i| m.read(r::DIAG_SENSOR_STATUS.at(i, 4))),
            frames: m.read(r::DIAG_SENSOR_FRAME_CNT_STATUS),
            counts: [
                m.read(r::PERF_PIXEL_COUNT),
                m.read(r::PERF_LINE_COUNT),
                m.read(r::PERF_STALL_COUNT),
                m.read(r::PERF_ALWAYS_COUNT),
            ],
            modules: core::array::from_fn(|i| {
                if i < 4 {
                    m.read(r::INPUT_HW_STATUS.at(i, 0x200))
                } else {
                    m.read(r::CLC_STATUS.at(i - 4, 0x200))
                }
            }),
            violation: m.read(r::VIOLATION_STATUS),
        };
        read(m, r::HW_VERSION)?;
        Ok(report)
    }
}
