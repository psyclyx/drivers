//! AHB FIFO transactions. linux: swr-mstr-ctrl.c swrm_cmd_fifo_rd_cmd,
//! swrm_cmd_fifo_wr_cmd and swrm_wait_for_fifo_avail.
use crate::{
    Controller, Cpu, Error, Fault, Invalid, Result, Wait,
    regs::{self, Command, Fifo, Response},
    wire::{command, next_tag},
};
use hw::{
    Diag, Mmio, Reg, Sleep,
    wait::{self, delay},
};
use soundwire::{
    Bus, Number, Status,
    wire::{BROADCAST, CLOCK_STOP, CONTROL},
};

#[derive(Clone, Copy)]
pub(crate) struct Layout {
    write: Reg<Command>,
    read: Reg<Command>,
    status: Reg<Fifo>,
    response: Reg<Response>,
    pub(crate) irq: Reg<u32>,
    pub(crate) clear: Reg<u32>,
    pub(crate) enable: Reg<u32>,
}
impl Cpu {
    pub(crate) const fn layout(self) -> Layout {
        match self {
            Self::Primary => Layout {
                write: regs::CMD_FIFO_WR_CMD,
                read: regs::CMD_FIFO_RD_CMD,
                status: regs::CMD_FIFO_STATUS,
                response: regs::CMD_FIFO_RD_FIFO,
                irq: regs::INTERRUPT_STATUS,
                clear: regs::INTERRUPT_CLEAR,
                enable: regs::CPU1_INTERRUPT_EN,
            },
            Self::Secondary => Layout {
                write: regs::CPU1_CMD_FIFO_WR_CMD,
                read: regs::CPU1_CMD_FIFO_RD_CMD,
                status: regs::CPU1_CMD_FIFO_STATUS,
                response: regs::CPU1_CMD_FIFO_RD_FIFO,
                irq: regs::INTERRUPT_STATUS,
                clear: regs::INTERRUPT_CLEAR,
                enable: regs::CPU1_INTERRUPT_EN,
            },
            Self::Environment => Layout {
                write: regs::EE1_CMD_FIFO_WR_CMD,
                read: regs::EE1_CMD_FIFO_RD_CMD,
                status: regs::EE1_CMD_FIFO_STATUS,
                response: regs::EE1_CMD_FIFO_RD_FIFO,
                irq: regs::EE1_INTERRUPT_STATUS,
                clear: regs::EE1_INTERRUPT_CLEAR,
                enable: regs::EE1_INTERRUPT_EN,
            },
        }
    }
    /// Completion bit for a special command.
    pub const fn done(self) -> u32 {
        match self {
            Self::Primary | Self::Environment => regs::SPECIAL,
            Self::Secondary => regs::CPU1_SPECIAL,
        }
    }
    /// Fatal command errors in the selected interface.
    pub const fn errors(self) -> u32 {
        let read = match self {
            Self::Primary => regs::RD_OVERFLOW | regs::RD_UNDERFLOW,
            Self::Secondary => regs::CPU1_RD_OVERFLOW | regs::CPU1_RD_UNDERFLOW,
            Self::Environment => regs::RD_OVERFLOW | regs::RD_UNDERFLOW | regs::IGNORED,
        };
        read | regs::WR_OVERFLOW | regs::CMD_ERROR
    }
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    pub(crate) fn attached(&mut self, device: Number) -> Result<()> {
        if device.get() > self.caps()?.devices {
            return Err(Error::Invalid(Invalid::Peripheral));
        }
        if !Status::decode(self.get(regs::MCP_SLV_STATUS)?, device).online() {
            self.assignments.retire(1 << device.get())?;
            return Err(Error::Device(Fault::Detached(device.get())));
        }
        self.assignments.observe(device)
    }
    fn flags(&self) -> Result<u32> {
        let irq = self.get(self.cfg.cpu.layout().irq)?;
        let mut errors = irq & self.cfg.cpu.errors();
        // Nobody has to answer a broadcast.
        if self.broadcast && self.cfg.cpu == Cpu::Environment {
            errors &= !regs::IGNORED;
        }
        if errors != 0 {
            self.clear_irqs(errors);
            return Err(Error::Device(Fault::Fifo(errors)));
        }
        Ok(irq)
    }
    fn level(&self) -> Result<Fifo> {
        self.flags()?;
        let f = self.get(self.cfg.cpu.layout().status)?;
        let caps = self.caps()?;
        if f.get(Fifo::RD) > u32::from(caps.read_depth)
            || f.get(Fifo::WR) > u32::from(caps.write_depth)
        {
            return Err(Error::Device(Fault::Fifo(f.0)));
        }
        Ok(f)
    }
    async fn wait_fifo<H: Sleep + Diag + ?Sized>(&self, h: &H, what: Wait) -> Result<()> {
        let depth = u32::from(self.caps()?.write_depth);
        wait::until(h, what, self.cfg.timeouts.fifo, || {
            let f = match self.level() {
                Ok(v) => v,
                Err(e) => return Some(Err(e)),
            };
            let ready = match what {
                Wait::Drain => f.get(Fifo::WR) == 0,
                Wait::Response => f.get(Fifo::RD) != 0,
                _ => f.get(Fifo::WR) < depth,
            };
            ready.then_some(Ok(()))
        })
        .await?
    }
    /// Drop the unanswered mark of a completed broadcast. Its interrupt is
    /// enabled, so it must not stay set.
    fn forget_broadcast(&mut self) {
        if self.broadcast && self.cfg.cpu == Cpu::Environment {
            self.clear_irqs(regs::IGNORED);
        }
        self.broadcast = false;
    }
    /// Stop the clock without waiting for the completion interrupt. linux:
    /// swrm_master_init, where interrupts are still masked.
    pub(crate) async fn stop_clock<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.broadcast = true;
        let cmd = command(BROADCAST, CONTROL, 15, Some(CLOCK_STOP))?;
        self.submit(h, cmd, false).await?;
        delay(h, self.cfg.timeouts.reset).await;
        Ok(())
    }
    async fn submit<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        cmd: Command,
        read: bool,
    ) -> Result<()> {
        let q = self.cfg.cpu.layout();
        let t = self.cfg.timeouts;
        if !read {
            delay(h, t.write_setup).await;
        }
        self.wait_fifo(h, Wait::Transfer).await?;
        if read {
            delay(h, t.read_setup).await;
            self.io.write(q.read, cmd);
            delay(h, t.read_hold).await;
        } else {
            self.io.write(q.write, cmd);
            delay(h, t.write_hold).await;
        }
        Ok(())
    }
    pub(crate) async fn write_byte<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: u8,
        reg: u16,
        value: u8,
    ) -> Result<()> {
        self.broadcast = device == BROADCAST;
        self.wtag = next_tag(self.wtag);
        let cmd = command(device, reg, self.wtag, Some(value))?;
        self.submit(h, cmd, false).await?;
        self.wait_fifo(h, Wait::Drain).await?;
        self.forget_broadcast();
        Ok(())
    }
    pub(crate) async fn read_byte<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
    ) -> Result<u8> {
        self.broadcast = false;
        self.rtag = next_tag(self.rtag);
        let cmd = command(device.get(), reg, self.rtag, None)?;
        self.submit(h, cmd, true).await?;
        let mut retries = self.cfg.retries.tags;
        loop {
            self.wait_fifo(h, Wait::Response).await?;
            let value = self.get(self.cfg.cpu.layout().response)?;
            self.flags()?;
            let id = value.get(Response::ID) as u8;
            if id == self.rtag {
                return Ok(value.get(Response::VALUE) as u8);
            }
            if retries == 0 {
                return Err(Error::Device(Fault::Tag(id)));
            }
            retries -= 1;
            delay(h, self.cfg.timeouts.retry).await;
            // Discard stale replies before reissuing. Never pop an empty FIFO.
            if self.level()?.get(Fifo::RD) == 0 {
                self.io.write(regs::CMD_FIFO_CMD, 1);
                self.submit(h, cmd, true).await?;
            }
        }
    }
    pub(crate) async fn special<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: u16,
        value: u8,
    ) -> Result<()> {
        let done = self.cfg.cpu.done();
        self.clear_irqs(done);
        self.broadcast = true;
        self.submit(h, command(BROADCAST, reg, 15, Some(value))?, false)
            .await?;
        if self.caps()?.version.special_delay() {
            delay(h, self.cfg.timeouts.legacy).await;
            self.wait_fifo(h, Wait::Drain).await?;
        } else {
            wait::until(
                h,
                Wait::Special,
                self.cfg.timeouts.broadcast,
                || match self.flags() {
                    Ok(v) => (v & done != 0).then_some(Ok(())),
                    Err(e) => Some(Err(e)),
                },
            )
            .await??;
        }
        self.clear_irqs(done);
        self.forget_broadcast();
        Ok(())
    }
    fn finish_io<T>(&mut self, r: Result<T>) -> Result<T> {
        if r.is_err() && !matches!(r, Err(Error::Gone)) {
            self.io.write(regs::CMD_FIFO_CMD, 1);
        }
        self.pending = false;
        r
    }
}
impl<M: Mmio, const N: usize> Bus for Controller<M, N> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        Some(self.generation())
    }
    fn assignment(&self, number: Number) -> Option<u64> {
        Some(self.assignments.get(number))
    }
    async fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
    ) -> Result<u8> {
        self.running()?;
        self.attached(device)?;
        self.pending = true;
        let result = self.read_byte(h, device, reg).await;
        self.finish_io(result)
    }
    async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
        value: u8,
    ) -> Result<()> {
        self.running()?;
        self.attached(device)?;
        self.pending = true;
        let result = self.write_byte(h, device.get(), reg, value).await;
        self.finish_io(result)
    }
}
