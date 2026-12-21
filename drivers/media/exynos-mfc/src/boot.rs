//! MFC core activation and power transitions. Linux mfc_core_run.c,
//! mfc_core_hw_reg_api.c and mfc_core_hw_reg_api.h.
use crate::{
    Command, Controller, Error, Fault, Firmware, Invalid, Reason, Result, State, Unsupported, Wait,
    ctrl::read, irq, regs as r, wire,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Field, Mmio, Sleep, lifecycle::enter, wait};
use video::Memory;

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    fn reset_core<B: Barrier + ?Sized>(&self, b: &B, wake: bool) -> Result<()> {
        let m = &self.regs;
        let bus = read(m, r::MFC_BUS_RESET_CTRL)?;
        if bus & 1 != 0 {
            m.write(r::MFC_BUS_RESET_CTRL, bus & !1);
        }
        if wake || self.secure.is_some() {
            // The entire 4 KiB shared context bank includes undocumented
            // words. The documented clear range begins at FW_VERSION.
            for i in 0..r::CLEAR_COUNT {
                let reg = r::FW_VERSION.at(i, 4);
                if reg == r::NAL_QUEUE_INPUT_COUNT {
                    b.fence(Fence::DmaWrite);
                }
                m.write(reg, 0);
            }
        }
        if self.secure.is_some() {
            // security_ctrl delegates reset and the protected base to EL3.
            // linux: mfc_core_reset_mfc, mfc_core_set_risc_base_addr.
            m.write(r::HOST2RISC_CMD, 0);
            return irq::acknowledge(m);
        }
        m.write(r::MFC_RESET, 0x1fff);
        m.write(r::MFC_RESET, 0);
        let reset = read(m, r::MFC_RESET)?;
        if reset & 0x1fff != 0 {
            return Err(Fault::Reset(reset).into());
        }
        m.write(r::HOST2RISC_CMD, 0);
        irq::acknowledge(m)?;
        let base = if self.config.nonsecure_base {
            r::RISC_NONSECURE_BASE_ADDR
        } else {
            r::RISC_BASE_ADDRESS
        };
        m.write(base, self.code.iova().0 as u32);
        Ok(())
    }

    async fn boot<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        wake: bool,
    ) -> Result<Firmware> {
        self.prepare_boot(h, wake)?;
        self.transfer(h, wake).await
    }

    pub(crate) fn prepare_boot<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        wake: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        if !wake {
            self.features = self.config.features;
            self.firmware = None;
            if let Some(system) = self.system.mapping_mut() {
                system.zero(0, wire::SYSTEM_BYTES as usize);
            }
            self.system.clean(0, wire::SYSTEM_BYTES as usize);
            self.code.clean(0, wire::FIRMWARE_BYTES as usize);
        }
        self.reset_core(h, wake)
    }

    pub(crate) async fn transfer<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        wake: bool,
    ) -> Result<Firmware> {
        enter(h, &mut self.state, State::Booting);
        self.regs.write(r::MFC_OFF, 0);
        h.fence(Fence::DmaWrite);
        self.regs.write(r::RISC_ON, 1);

        let answer = wait::until(h, Wait::Boot, self.config.timeouts.command, || {
            irq::take(&self.regs).transpose()
        })
        .await??;
        if answer.status.error() != 0 {
            return Err(Fault::Firmware(answer.status.0).into());
        }
        if answer.reason != Reason::Firmware {
            return Err(Fault::Reply(answer.reason as u32).into());
        }
        irq::acknowledge(&self.regs)?;
        if wake {
            self.core_command(h, Command::Wakeup).await?;
        } else {
            self.regs
                .write(r::CONTEXT_MEM_ADDR, self.system.iova().0 as u32);
            self.regs.write(r::CONTEXT_MEM_SIZE, wire::SYSTEM_BYTES);
            self.core_command(h, Command::SysInit).await?;
            let firmware = Firmware {
                ip: read(&self.regs, r::MFC_VERSION)?,
                build: read(&self.regs, r::FW_VERSION)?,
            };
            if firmware.ip != self.config.ip {
                return Err(Unsupported::Version(firmware.ip).into());
            }
            self.features = self.features.supported(firmware, self.config.floors);
            if self.secure.is_some() && !self.features.contains(crate::Features::MEM_CLEAR) {
                return Err(Unsupported::Features(crate::Features::MEM_CLEAR.0).into());
            }
            self.firmware = Some(firmware);
        }
        let firmware = self.firmware.ok_or(Invalid::Image)?;
        self.last = None;
        enter(h, &mut self.state, State::Running);
        Ok(firmware)
    }

    /// Boot the supplied normal-world firmware and validate its reported
    /// hardware interface. Power, clocks and IOMMU mappings must be live.
    /// The embedding is responsible for authenticating the image first.
    pub async fn start<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        image: &[u8],
    ) -> Result<Firmware>
    where
        D: DmaBuffer,
    {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => {}
            _ => return Err(Invalid::State.into()),
        }
        let capacity = wire::FIRMWARE_BYTES as usize;
        if image.is_empty() || image.len() > capacity {
            return Err(Invalid::Image.into());
        }
        self.code.write_bytes(0, image);
        self.code.zero(image.len(), capacity - image.len());
        self.loaded = true;
        self.boot(h, false).await.map_err(|e| self.fail(h, e))
    }

    pub(crate) async fn drain<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Reset);
        let m = &self.regs;
        let limit = self.config.timeouts.bus;
        m.write(r::MFC_BUS_RESET_CTRL, 1);
        wait::bit(
            h,
            Wait::BusReset,
            m,
            r::MFC_BUS_RESET_CTRL,
            Field::bit(1),
            true,
            limit,
        )
        .await?;
        for reg in [r::MFC_BUS_STATUS, r::MFC_RPEND, r::MFC_WPEND] {
            wait::field(h, Wait::BusIdle, m, reg, Field::new(0, 32), 0, limit).await?;
        }
        h.fence(Fence::DmaWrite);
        m.write(r::RISC_ON, 0);
        m.write(r::MFC_OFF, 1);
        irq::acknowledge(m)?;
        if let Some(route) = &self.route {
            route.disable();
        }
        h.fence(Fence::DmaRead);
        Ok(())
    }

    pub(crate) fn reclaim<H: Barrier + Diag + ?Sized>(&mut self, h: &H) {
        self.code.invalidate(0, wire::FIRMWARE_BYTES as usize);
        self.system.invalidate(0, wire::SYSTEM_BYTES as usize);
        if let Some(engine) = &mut self.engine {
            engine.reclaim();
            engine.reset();
        }
        for inst in self.instances.iter_mut().flatten() {
            inst.reset(h);
        }
        self.direct = None;
        self.result = None;
        self.cancelled = 0;
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
    }

    /// Force DMA quiescence and revoke every frame ticket. Context
    /// registrations remain valid for the next start. Only unmap after
    /// success or after the platform has independently isolated DMA.
    pub async fn stop<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        D: DmaBuffer,
    {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => {
                // Pre-staging input is legal without a running core. Invalidate
                // those CPU-only tickets too, without touching the registers.
                for inst in self.instances.iter_mut().flatten() {
                    if inst.input.state().occupied() != 0 || inst.output.state().occupied() != 0 {
                        inst.reset(h);
                    }
                }
                if self.state != State::Stopped {
                    enter(h, &mut self.state, State::Stopped);
                }
                return Ok(());
            }
            _ => {}
        }
        self.drain(h).await.map_err(|e| self.fail(h, e))?;
        self.reclaim(h);
        Ok(())
    }

    /// Reclaim mappings and reboot the retained image. Reopen each
    /// attached instance and submit the sequence again.
    pub async fn recover<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Firmware>
    where
        D: DmaBuffer,
    {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if !self.loaded {
            return Err(Invalid::Image.into());
        }
        self.stop(h).await?;
        self.boot(h, false).await.map_err(|e| self.fail(h, e))
    }

    /// Save firmware state before external clock or power gating.
    /// Leave context, queue and picture mappings intact.
    pub async fn suspend<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        D: DmaBuffer,
    {
        self.idle()?;
        self.core_command(h, Command::Sleep)
            .await
            .map_err(|e| self.fail(h, e))?;
        Ok(())
    }

    /// Restart the RISC and restore contexts after power is available.
    pub async fn resume<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()>
    where
        D: DmaBuffer,
    {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        self.boot(h, true).await.map_err(|e| self.fail(h, e))?;
        Ok(())
    }
}
