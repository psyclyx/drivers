//! Firmware start, power collapse and shutdown.
//!
//! linux: `venus_hfi_core_init`, `__suspend`, `__resume` in `venus_hfi.c`,
//! `__boot_firmware_iris4` and `__prepare_pc_iris4` in `msm_vidc_iris4.c`.
use crate::{
    Controller, Error, Fault, Firmware, Invalid, Phase, Resources, Result, Sources, State, Step,
    Unsupported, Wait,
    ctrl::read,
    irq,
    power::apply,
    regs as r,
    transport::{SFR, SHARED, WINDOWS},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Reg, Sleep, lifecycle::enter, wait};
use vidc_hfi::gen2::{
    Buffer, Kind, Payload, Port, Request, host,
    id::{command, property as p},
};

// Any reply of the firmware must keep its order, so system commands ask for
// one and survive an earlier error.
const SYSTEM: u32 = host::RESPONSE | host::INTERRUPT | host::KEEP;

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    async fn boot<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let base = self.transport.arena.base();
        let m = &self.regs;
        // linux: __program_bootup_registers_iris4
        m.write(r::UC_REGION_ADDR, base);
        m.write(r::UC_REGION_SIZE, SHARED as u32);
        m.write(r::QTBL_ADDR, base);
        m.write(r::QTBL_INFO, 1);
        m.write(r::MMAP_ADDR, base + WINDOWS as u32);
        // Bit 0 tells the firmware which instruction set the host runs.
        m.write(r::SFR_ADDR, base + SFR as u32 + 1);
        m.write(r::SPARE_0, self.cfg.spare);
        h.fence(Fence::DmaWrite);
        m.write(r::CTRL_INIT, 1);
        wait::until(h, Wait::Boot, self.cfg.timeouts.boot, || {
            match read(m, r::CTRL_STATUS) {
                Err(e) => Some(Err(e)),
                Ok(v) if v & r::BOOT_ERROR != 0 => Some(Err(Fault::Boot(v).into())),
                Ok(v) => (v & r::READY != 0).then_some(Ok(())),
            }
        })
        .await??;
        m.write(r::SOFT_EN, 1);
        m.write(r::X2RPMH, 0);
        Ok(())
    }
    /// linux: `hfi_packet_sys_init`, `__sys_set_debug`,
    /// `venus_hfi_set_intra_frame_power_collapse`.
    fn system_commands<B: Barrier + ?Sized>(&mut self, b: &B, resume: bool) -> Result<()> {
        let set = |code, value| Request::set(code, Port::None, Payload::Word(value));
        let mut batch = self.transport.batch(b)?;
        if !resume {
            let u = self.cfg.ubwc;
            let [one, two, three] = u.swizzle.map(u32::from);
            batch.message(
                0,
                &[
                    Request::command(command::INIT, SYSTEM, Port::None, Payload::Word(1)),
                    set(p::UBWC_MAX_CHANNELS, u.channels),
                    set(p::UBWC_MAL_LENGTH, u.access),
                    set(p::UBWC_HBB, u.bank_bit),
                    set(p::UBWC_BANK_SWZL_LEVEL1, one),
                    set(p::UBWC_BANK_SWZL_LEVEL2, two),
                    set(p::UBWC_BANK_SWZL_LEVEL3, three),
                    set(p::UBWC_BANK_SPREADING, u32::from(u.spreading)),
                ],
            )?;
            batch.send(
                0,
                Request::command(
                    p::IMAGE_VERSION,
                    host::RESPONSE | host::INTERRUPT | host::GET,
                    Port::None,
                    Payload::None,
                ),
            )?;
        }
        if self.cfg.log != 0 {
            batch.send(0, set(p::DEBUG_LOG_LEVEL, self.cfg.log))?;
        }
        for slice in self.cfg.slices {
            let mut buffer = Buffer::new(Kind::Subcache, slice.id, 0, slice.bytes);
            buffer.subtype = slice.kind as u32;
            batch.send(
                0,
                Request::command(command::BUFFER, 0, Port::None, Payload::Buffer(buffer)),
            )?;
        }
        if self.cfg.collapse {
            batch.send(0, set(p::INTRA_FRAME_POWER_COLLAPSE, 1))?;
        }
        batch.commit(&self.regs);
        Ok(())
    }
    async fn activate<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
        resume: bool,
    ) -> Result<()> {
        self.held
            .on(h, &self.regs, res, self.cfg.policy, self.cfg.pipes)
            .await?;
        let product = read(&self.regs, r::VERSION)?;
        if self.cfg.product.is_some_and(|expected| expected != product) {
            return Err(Unsupported::Product(product).into());
        }
        self.product = Some(product);
        for (offset, value) in self.cfg.presets {
            self.regs.write(Reg::<u32>::new(*offset as usize), *value);
        }
        // linux: __interrupt_init_iris4
        let quiet = read(&self.regs, r::INTR_MASK)?;
        self.regs.write(
            r::INTR_MASK,
            quiet & !(Sources::MESSAGE | Sources::WATCHDOG).0,
        );
        self.accessible = true;
        self.held.firmware = true;
        if resume {
            apply(res, Step::Processor(Firmware::Resume)).await?;
        } else {
            self.version = None;
            self.transport.initialize(h, self.cfg.windows);
            apply(res, Step::Processor(Firmware::Boot)).await?;
        }
        self.boot(h).await?;
        if self.cfg.collapse {
            // linux: __hand_off_regulators, only after the firmware runs.
            self.held.shared = true;
            apply(res, Step::FirmwareControl(true)).await?;
        }
        if !self.cfg.slices.is_empty() {
            self.held.cache = true;
            apply(res, Step::Cache(true)).await?;
        }
        if !resume {
            enter(h, &mut self.state, State::Initializing);
        }
        self.system_commands(h, resume)?;
        if !resume {
            wait::until(h, Wait::Init, self.cfg.timeouts.response, || {
                self.initialized(h).transpose()
            })
            .await??;
        }
        self.last = None;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Power up, start the firmware and wait until it accepts sessions. A
    /// failure returns every resource. After a cancelled call use
    /// [`Self::stop`].
    pub async fn start<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        if self.removed {
            return Err(Error::Gone);
        }
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Starting);
        match self.activate(h, res, false).await {
            Ok(()) => Ok(()),
            Err(e) => {
                self.fail(h, e);
                self.halt(h, res).await.map_err(|err| self.fail(h, err))?;
                Err(e)
            }
        }
    }
    /// Remove power while the firmware keeps its state and the sessions stay
    /// open. Returns busy while work is outstanding or the firmware has not
    /// come to rest. Shared and session memory must stay mapped.
    pub async fn suspend<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        self.running()?;
        if self.cursor.is_some() || self.instances.iter().flatten().any(|i| i.pending.is_some()) {
            return Err(Invalid::Busy.into());
        }
        let look = |reg| read(&self.regs, reg);
        let state =
            look(r::INTR_STATUS).and_then(|i| Ok((i, look(r::CTRL_STATUS)?, look(r::CPU_STATUS)?)));
        let (sources, status, cpu) = state.map_err(|e| self.fail(h, e))?;
        if Sources(sources).contains(Sources::WATCHDOG) {
            return Err(self.fail(h, Fault::Watchdog.into()));
        }
        let ready = status & r::PC_READY != 0;
        if !ready && (status & r::IDLE == 0 || cpu & r::WFI == 0) {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Suspending);
        self.collapse(h, res, ready)
            .await
            .map_err(|e| self.fail(h, e))
    }
    async fn collapse<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
        ready: bool,
    ) -> Result<()> {
        if !ready {
            let mut batch = self.transport.batch(h)?;
            batch.send(
                0,
                Request::command(command::POWER_COLLAPSE, 0, Port::None, Payload::None),
            )?;
            batch.commit(&self.regs);
            // linux: __prepare_pc_iris4
            for (reg, bit) in [(r::CTRL_STATUS, r::PC_READY), (r::CPU_STATUS, r::WFI)] {
                wait::until(
                    h,
                    Wait::Collapse,
                    self.cfg.timeouts.collapse,
                    || match read(&self.regs, reg) {
                        Err(e) => Some(Err(e)),
                        Ok(v) => (v & bit != 0).then_some(Ok(())),
                    },
                )
                .await??;
            }
        }
        if self.held.cache {
            apply(res, Step::Cache(false)).await?;
            self.held.cache = false;
        }
        apply(res, Step::Processor(Firmware::Suspend)).await?;
        self.power_off(h, res).await?;
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }
    /// Restore power after [`Self::suspend`]. Queues and buffers continue
    /// where they were.
    pub async fn resume<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Resuming);
        self.activate(h, res, true)
            .await
            .map_err(|e| self.fail(h, e))
    }
    async fn power_off<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        let regs = (!self.removed).then_some(&self.regs);
        self.accessible = false;
        self.held
            .off(
                h,
                regs,
                res,
                self.cfg.policy,
                &self.cfg.timeouts,
                self.cfg.pipes,
            )
            .await
    }
    async fn halt<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        if self.held.firmware {
            // DMA ends here, so nothing below may run before it succeeds.
            apply(res, Step::Processor(Firmware::Shutdown)).await?;
            self.held.firmware = false;
        }
        if self.held.cache {
            apply(res, Step::Cache(false)).await?;
            self.held.cache = false;
        }
        let off = self.power_off(h, res).await;
        self.removed |= off == Err(Error::Gone);
        self.cursor = None;
        for i in self.instances.iter_mut().flatten() {
            i.reset(h, Phase::Attached);
        }
        off
    }
    /// Halt the firmware, take back all buffers and return every resource.
    /// Also ends a failed, cancelled or half-finished operation. When a
    /// provider fails, call it again before reusing any memory.
    pub async fn stop<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        self.halt(h, res).await.map_err(|e| self.fail(h, e))?;
        if self.removed {
            return Err(self.fail(h, Error::Gone));
        }
        debug_assert!(self.held.idle());
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    // One look for the reply to the system initialization.
    fn initialized<B: Barrier + Diag + ?Sized>(&mut self, b: &B) -> Result<Option<()>> {
        if let Some(irq) = irq::take(&self.regs)?
            && irq.sources.contains(Sources::WATCHDOG)
        {
            return Err(Fault::Watchdog.into());
        }
        if !self.transport.receive(b, &self.regs)? {
            return Ok(None);
        }
        self.system()
    }
}
