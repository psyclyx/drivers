//! Firmware start, power collapse and shutdown.
//!
//! linux: `iris_hfi_core_init`, `__boot_firmware`, `__power_collapse` and
//! `__resume` in `cvp_hfi.c`.
use crate::{
    Controller, Error, Fault, Firmware, Invalid, Phase, Resources, Result, Sources, State, Step,
    Unsupported, Wait,
    ctrl::read,
    irq,
    packet::{Message, id},
    power::{apply, prepare},
    regs as r,
    transport::{SFR, SHARED},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Sleep, ignore, lifecycle::enter, wait};

// linux: HFI_DEBUG_MODE_QUEUE
const LOG_TO_QUEUE: u32 = 1;
const SYSTEM_CACHE: u32 = 2;
// Linux hashes a pointer. Only a release would need the number again.
const CACHE_HANDLE: u32 = 1;
/// Most cache slices in one packet.
pub(crate) const MAX_SLICES: usize = 8;

/// linux: `cvp_create_pkt_cmd_sys_debug_config`.
pub(crate) const fn debug_config(mask: u32) -> [u32; 6] {
    [
        24,
        id::SYS_SET_PROPERTY,
        1,
        id::DEBUG_CONFIG,
        mask,
        LOG_TO_QUEUE,
    ]
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    // linux: __setup_ucregion_memory_map, setup_dsp_uc_memmap_vpu5
    fn memory_map(&self) {
        let base = self.transport.arena.base();
        let m = &self.regs;
        m.write(r::UC_REGION_ADDR, base);
        m.write(r::UC_REGION_SIZE, SHARED as u32);
        m.write(r::QTBL_ADDR, base);
        m.write(r::QTBL_INFO, 1);
        m.write(r::SFR_ADDR, base + SFR as u32);
        for reg in [r::DSP_QTBL_ADDR, r::DSP_UC_ADDR, r::DSP_UC_SIZE] {
            m.write(reg, 0);
        }
        m.write(r::MMAP_ADDR, self.cfg.fences);
    }
    async fn boot<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        if self.cfg.collapse {
            self.held.shared = true;
            apply(res, Step::FirmwareControl(true)).await?;
            let m = &self.regs;
            // The firmware does not vote yet, so the domain turns off.
            let off = wait::until(h, Wait::Handoff, self.cfg.timeouts.handoff, || {
                match read(m, r::CORE_GDSCR) {
                    Err(e) => Some(Err(e)),
                    Ok(v) => (v & r::SWITCH_ON == 0).then_some(Ok(())),
                }
            })
            .await;
            if let Ok(result) = off {
                result?;
            }
            // linux: __boot_firmware logs a failed handoff and goes on.
            ignore(h, Wait::Handoff, off);
        }
        let m = &self.regs;
        h.fence(Fence::DmaWrite);
        m.write(r::CTRL_INIT, 1);
        wait::until(h, Wait::Boot, self.cfg.timeouts.boot, || {
            match read(m, r::CTRL_STATUS) {
                Err(e) => Some(Err(e)),
                Ok(v) if v & r::ERROR_MASK == r::BOOT_ERROR => Some(Err(Fault::Boot(v).into())),
                Ok(v) => (v & r::READY != 0).then_some(Ok(())),
            }
        })
        .await??;
        m.write(r::SOFT_EN, 1);
        m.write(r::X2RPMH, 0);
        Ok(())
    }
    fn system_commands<B: Barrier + ?Sized>(&mut self, b: &B, resume: bool) -> Result<()> {
        let mut batch = self.transport.batch(b)?;
        if !resume {
            batch.send(&[12, id::SYS_INIT, 0])?;
            batch.send(&[16, id::SYS_GET_PROPERTY, 1, id::FIRMWARE_VERSION])?;
        }
        batch.send(&debug_config(self.cfg.log))?;
        if !self.cfg.slices.is_empty() {
            let mut words = [0; 5 + 2 * MAX_SLICES];
            let len = 5 + 2 * self.cfg.slices.len();
            words[..5].copy_from_slice(&[
                4 * len as u32,
                id::SYS_SET_RESOURCE,
                CACHE_HANDLE,
                SYSTEM_CACHE,
                self.cfg.slices.len() as u32,
            ]);
            for (entry, slice) in words[5..]
                .as_chunks_mut::<2>()
                .0
                .iter_mut()
                .zip(self.cfg.slices)
            {
                *entry = [slice.user as u32, slice.id];
            }
            batch.send(&words[..len])?;
        }
        if !resume {
            let u = self.cfg.ubwc;
            // Channels, access length and bank bit override the defaults.
            batch.send(&[
                56,
                id::SYS_SET_PROPERTY,
                1,
                id::UBWC_CONFIG,
                40,
                0,
                0b111,
                u.channels,
                u.access,
                u.bank_bit,
                0,
                0,
                0,
                0,
            ])?;
            batch.send(&[20, id::SYS_SET_PROPERTY, 1, id::IDLE_INDICATOR, 1])?;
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
        self.held.on(h, res, self.cfg.policy).await?;
        prepare(h, &self.regs, &self.cfg).await?;
        // linux: interrupt_init_iris2_kaanapali
        let quiet = read(&self.regs, r::INTR_MASK)?;
        let wanted = Sources::MESSAGE | Sources::CORE_NOC | Sources::CPU_NOC;
        self.regs.write(r::INTR_MASK, quiet & !wanted.0);
        self.regs.write(r::BRIDGE_LPI, 7);
        self.held.firmware = true;
        if resume {
            self.memory_map();
            apply(res, Step::Processor(Firmware::Resume)).await?;
        } else {
            self.version = None;
            self.transport.initialize(h);
            self.memory_map();
            apply(res, Step::Processor(Firmware::Boot)).await?;
        }
        self.boot(h, res).await?;
        if !resume {
            let interface = read(&self.regs, r::VERSION)?;
            if self.cfg.interface.is_some_and(|want| want != interface) {
                return Err(Unsupported::Version(interface).into());
            }
            self.interface = Some(interface);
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
    /// open. Returns busy while an operation is outstanding or the firmware
    /// has not come to rest. When the firmware does not agree in time, the
    /// call reports the timeout and the core keeps running, as in Linux.
    /// Shared and session memory must stay mapped.
    pub async fn suspend<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        self.running()?;
        if self.instances.iter().flatten().any(|i| i.pending.is_some()) {
            return Err(Invalid::Busy.into());
        }
        let look = |reg| read(&self.regs, reg);
        let state = look(r::CTRL_STATUS).and_then(|s| Ok((s, look(r::CPU_STATUS)?)));
        let (status, cpu) = state.map_err(|e| self.fail(h, e))?;
        let ready = status & r::PC_READY != 0;
        if cpu & r::WFI == 0 || (!ready && status & r::IDLE == 0) {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Suspending);
        if !ready {
            match self.agree(h).await {
                Err(e @ (Error::Timeout { .. } | Error::Invalid(_))) => {
                    enter(h, &mut self.state, State::Running);
                    return Err(e);
                }
                other => other.map_err(|e| self.fail(h, e))?,
            }
        }
        self.collapse(h, res).await.map_err(|e| self.fail(h, e))
    }
    // linux: __prepare_pc and the wait in __power_collapse
    async fn agree<H: Sleep + Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let mut batch = self.transport.batch(h)?;
        batch.send(&[8, id::SYS_PC_PREP])?;
        batch.commit(&self.regs);
        let look = |reg| read(&self.regs, reg);
        wait::until(
            h,
            Wait::Collapse,
            self.cfg.timeouts.collapse,
            || match look(r::CPU_STATUS).and_then(|c| Ok((c, look(r::CTRL_STATUS)?))) {
                Err(e) => Some(Err(e)),
                Ok((c, s)) => (c & r::WFI != 0 && s & r::PC_READY != 0).then_some(Ok(())),
            },
        )
        .await?
    }
    async fn collapse<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        res: &mut impl Resources,
    ) -> Result<()> {
        apply(res, Step::Processor(Firmware::Suspend)).await?;
        if self.held.cache {
            apply(res, Step::Cache(false)).await?;
            self.held.cache = false;
        }
        self.power_off(h, res).await?;
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }
    /// Restore power after [`Self::suspend`]. Queues, sessions and buffers
    /// continue where they were.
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
        self.held.off(h, regs, res, &self.cfg.timeouts).await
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
        for i in self.instances.iter_mut().flatten() {
            i.reset(Phase::Attached);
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
        if let Some(irq) = irq::take(&self.regs)? {
            irq.check()?;
        }
        match self.transport.receive(b, &self.regs)? {
            Some(Message::Init { error: 0 }) => Ok(Some(())),
            Some(Message::Init { error } | Message::SystemError(error)) => {
                Err(Fault::System(error).into())
            }
            Some(Message::Version(text)) => {
                self.version = Some(version(text));
                Ok(None)
            }
            _ => Ok(None),
        }
    }
}
pub(crate) fn version(words: &[u32]) -> [u8; 128] {
    let mut text = [0; 128];
    for (byte, value) in text
        .iter_mut()
        .zip(words.iter().flat_map(|w| w.to_le_bytes()))
    {
        *byte = value;
    }
    text
}
