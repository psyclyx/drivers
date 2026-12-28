//! Enumeration and interrupt service. linux: swr-mstr-ctrl.c
//! swrm_get_logical_dev_num, swrm_enable_slave_irq and swrm_interrupt.
use crate::{Controller, Cpu, Error, Fault, Invalid, Result, State, Wait, regs};
use hw::{Diag, Field, Mmio, Sleep, lifecycle::enter, wait};
use soundwire::{Alert, Client, Id, Number, Status, wire};

/// An enumerator entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Peripheral {
    /// Assigned logical number.
    pub number: Number,
    /// Forty-eight-bit device identity.
    pub id: Id,
    /// Current PING state.
    pub status: Status,
}

/// Acknowledged asynchronous interrupt snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Controller interrupt bits.
    pub causes: u32,
    /// Peripheral PING responses.
    pub ping: u32,
    generation: u64,
}
impl Irq {
    /// Enumeration that provided the interrupt handle.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
}

/// Peripheral bit masks indexed by logical number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Changes {
    /// Newly active device numbers.
    pub attached: u16,
    /// Previously active device numbers removed.
    pub detached: u16,
    /// Devices awaiting SCP or data port service.
    pub alerts: u16,
    /// Devices reporting the reserved state.
    pub reserved: u16,
    /// External clock-stop wake event.
    pub wake: bool,
    /// Enumeration or link errors.
    pub errors: u32,
}

impl Changes {
    /// Distinguish enumeration faults from link faults.
    pub const fn check(self) -> Result<()> {
        if self.errors & (regs::ENUM_FAILED | regs::TABLE_FULL) != 0 {
            return Err(Error::Device(Fault::Enumeration(self.errors)));
        }
        if self.errors != 0 {
            return Err(Error::Device(Fault::Collision(self.errors)));
        }
        Ok(())
    }
}
impl Cpu {
    /// Linux interrupt enables. A worker owns special commands and FIFO
    /// errors, so an asynchronous IRQ snapshot never clears those bits.
    pub const fn irq_mask(self) -> u32 {
        match self {
            Self::Primary => 0x0001_fdfd,
            Self::Secondary => 0x001f_fdfd,
            Self::Environment => 0x001d_fdfd,
        }
    }
    const fn asynchronous(self) -> u32 {
        self.irq_mask() & !(self.done() | self.errors())
    }
}
/// Detached register handle for use on the interrupt stack.
#[derive(Clone)]
pub struct IrqHandle<M> {
    io: M,
    cpu: Cpu,
    generation: u64,
}
fn clear<M: Mmio>(io: &M, cpu: Cpu, causes: u32) {
    let reg = cpu.layout().clear;
    io.write(reg, causes);
    io.write(reg, 0);
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge an asynchronous snapshot. Return None for
    /// an unrelated or currently polled source.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let status = self.io.read(self.cpu.layout().irq);
        if status == u32::MAX {
            return Err(Error::Gone);
        }
        let mut causes = status & self.cpu.asynchronous();
        // NEW is not enabled as a standalone interrupt. Preserve its
        // raw attachment indication when handling a status change.
        if causes & regs::CHANGED != 0 {
            causes |= status & regs::NEW;
        }
        if causes == 0 {
            return Ok(None);
        }
        let ping = self.io.read(regs::MCP_SLV_STATUS);
        if ping == u32::MAX {
            return Err(Error::Gone);
        }
        clear(&self.io, self.cpu, causes);
        Ok(Some(Irq {
            causes,
            ping,
            generation: self.generation,
        }))
    }
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    pub(crate) fn clear_irqs(&self, mask: u32) {
        clear(&self.io, self.cfg.cpu, mask);
    }
    pub(crate) fn enable_irqs(&self, mask: u32) {
        if self.cfg.cpu == Cpu::Primary {
            self.io.write(regs::INTERRUPT_EN, mask);
        }
        self.io.write(self.cfg.cpu.layout().enable, mask);
    }
    /// Make an independent interrupt handle. Synchronize its lifetime
    /// with stop, reset and external power removal.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.running()?;
        Ok(IrqHandle {
            io: self.io.clone(),
            cpu: self.cfg.cpu,
            generation: self.generation(),
        })
    }
    /// Compare with the previous snapshot and report all changed devices,
    /// including simultaneous alerts. Handle each returned bit on a worker.
    /// A clock-stopped bus has no valid PING response. Service the
    /// snapshot before [`Self::wake`] so the stopped-bus PING is ignored.
    /// Snapshots taken before a reset or offline transition are stale.
    pub fn on_irq(&mut self, irq: Irq) -> Result<Changes> {
        if irq.generation != self.generation() || self.state == State::Offline {
            return Err(Error::Gone);
        }
        if !matches!(self.state, State::Running | State::Sleeping) {
            return Err(Error::Invalid(Invalid::State));
        }
        let caps = self.caps()?;
        let mut result = Changes {
            attached: 0,
            detached: 0,
            alerts: 0,
            reserved: 0,
            wake: irq.causes & regs::WAKEUP != 0,
            errors: irq.causes
                & (regs::CLASH
                    | regs::COLLISION
                    | regs::MISMATCH
                    | regs::ENUM_FAILED
                    | regs::TABLE_FULL
                    | regs::TEST_ERROR
                    | regs::RATE_MISMATCH),
        };
        if self.state == State::Sleeping {
            return Ok(result);
        }
        let mut online = 0u16;
        for n in 1..=caps.devices {
            let device = Number::new(n).ok_or(Error::Invalid(Invalid::Peripheral))?;
            let before = Status::decode(self.status, device);
            let after = Status::decode(irq.ping, device);
            if after.online() && !before.online() {
                result.attached |= 1 << n;
            }
            if after.online() {
                online |= 1 << n;
            }
            if (before.online() || self.assignments.online(device)) && !after.online() {
                result.detached |= 1 << n;
            }
            match after {
                Status::Alert => result.alerts |= 1 << n,
                Status::Reserved => result.reserved |= 1 << n,
                _ => {}
            }
        }
        // NEW without a newly online number can mean a detach and
        // reattach folded into one interrupt. Retire the ambiguous
        // assignments even when the PING bits did not change.
        if irq.causes & regs::NEW != 0 && result.attached == 0 {
            result.attached = online;
            result.detached |= online;
        }
        self.assignments.retire(result.detached)?;
        for n in 1..=caps.devices {
            if online & (1 << n) != 0 {
                let number = Number::new(n).ok_or(Error::Invalid(Invalid::Peripheral))?;
                self.assignments.observe(number)?;
            }
        }
        self.status = irq.ping;
        Ok(result)
    }
    /// Current device status independent of IRQ delivery.
    pub fn ping(&self) -> Result<u32> {
        self.running()?;
        self.get(regs::MCP_SLV_STATUS)
    }
    /// Read a peripheral identity, checking that the device is still online.
    pub fn device(&self, number: Number) -> Result<Option<Peripheral>> {
        self.running()?;
        if number.get() > self.caps()?.devices {
            return Err(Error::Invalid(Invalid::Peripheral));
        }
        let status = Status::decode(self.ping()?, number);
        if !status.online() {
            return Ok(None);
        }
        let upper = regs::identity(regs::ENUMERATOR_SLAVE_DEV_ID_2, number);
        let high = self.get(upper)?;
        // The low dword can legitimately contain all ones. Check the
        // adjacent high dword and PING state before accepting it.
        let lower = regs::identity(regs::ENUMERATOR_SLAVE_DEV_ID_1, number);
        let low = self.io.read(lower);
        let raw = u64::from(high & 0xffff) << 32 | u64::from(low);
        let check = self.io.read(lower);
        if self.get(upper)? != high || check != low || raw == 0 || raw == 0xffff_ffff_ffff {
            return Err(Error::Device(Fault::Identity(number.get())));
        }
        let status = Status::decode(self.ping()?, number);
        if !status.online() {
            return Ok(None);
        }
        let id = Id::from_raw(raw).ok_or(Error::Device(Fault::Identity(number.get())))?;
        Ok(Some(Peripheral { number, id, status }))
    }
    /// Search the current enumeration table, rejecting duplicate IDs.
    pub fn find(&self, id: Id) -> Result<Option<Peripheral>> {
        self.running()?;
        if id.raw().is_none() {
            return Err(Error::Invalid(Invalid::Peripheral));
        }
        let causes = self.get(self.cfg.cpu.layout().irq)? & (regs::ENUM_FAILED | regs::TABLE_FULL);
        if causes != 0 {
            return Err(Error::Device(Fault::Enumeration(causes)));
        }
        let mut found = None;
        for n in 1..=self.caps()?.devices {
            let number = Number::new(n).ok_or(Error::Invalid(Invalid::Peripheral))?;
            if let Some(d) = self.device(number)?
                && d.id == id
                && found.replace(d).is_some()
            {
                return Err(Error::Device(Fault::Duplicate));
            }
        }
        Ok(found)
    }
    /// Wait for a specific peripheral. The caller supplies the identity.
    pub async fn discover<H: Sleep + Diag + ?Sized>(&self, h: &H, id: Id) -> Result<Peripheral> {
        wait::until(h, Wait::Enumerate, self.cfg.timeouts.enumerate, || {
            self.find(id).transpose()
        })
        .await?
    }
    /// Recover the automatic enumerator while the link is idle.
    /// Retire the old IRQ handle and rebind every client after this operation.
    pub async fn reenumerate<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if self.active() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let generation = self.assignments.successor()?;
        enter(h, &mut self.state, State::Changing);
        let result = async {
            self.io.write(regs::ENUMERATOR_CFG, 0);
            wait::field(
                h,
                Wait::Idle,
                &self.io,
                regs::ENUMERATOR_STATUS,
                Field::range(0, 32),
                0,
                self.cfg.timeouts.enumerate,
            )
            .await?;
            self.clear_irqs(regs::ENUM_FAILED | regs::TABLE_FULL);
            self.status = 0;
            self.io.write(regs::ENUMERATOR_CFG, 1);
            self.get(regs::COMP_HW_VERSION)?;
            Ok(())
        }
        .await;
        self.finish(h, result, State::Running)?;
        self.assignments.reset(generation);
        Ok(())
    }
    /// Resume a stopped clock after an in-band or external wake event.
    /// First restore the external clocks and process any manager snapshot
    /// with [`Self::on_irq`]. Supply the former peripheral identities and
    /// desired SCP masks. The worker checks each identity before restoring
    /// its mask, without clearing the event that woke the bus. Handle
    /// pending alerts in the returned PING snapshot as usual.
    ///
    /// For a voluntary clock restart on a fully retaining bus use
    /// [`Self::resume`]. After a failed or interrupted restore, recover,
    /// re-enumerate and reconfigure all devices.
    ///
    /// linux: swrm_runtime_resume, swrm_interrupt clock-stop wakeup
    /// and swrm_enable_slave_irq.
    pub async fn wake<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        sources: &[(Peripheral, u8)],
    ) -> Result<Changes> {
        let caps = self.caps()?;
        for (i, (p, mask)) in sources.iter().enumerate() {
            if mask & !7 != 0 {
                return Err(Error::Invalid(Invalid::Interrupt));
            }
            if p.number.get() > caps.devices
                || matches!(p.id.raw(), None | Some(0 | 0xffff_ffff_ffff))
                || sources[..i]
                    .iter()
                    .any(|(prev, _)| prev.number == p.number || prev.id == p.id)
            {
                return Err(Error::Invalid(Invalid::Peripheral));
            }
        }
        self.resume(h).await?;
        let result = async {
            for &(expected, mask) in sources {
                let n = expected.number;
                let actual = self
                    .device(n)?
                    .ok_or(Error::Device(Fault::Detached(n.get())))?;
                if actual.id != expected.id {
                    return Err(Error::Device(Fault::Identity(n.get())));
                }
                self.enable_alerts(h, n, mask).await?;
            }
            let ping = self.ping()?;
            self.on_irq(Irq {
                causes: regs::WAKEUP,
                generation: self.generation(),
                ping,
            })
        }
        .await;
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Configure SCP interrupts. Set bit two for implementation-defined
    /// interrupts. No status bits are cleared on enable.
    pub async fn enable_alerts<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        number: Number,
        mask: u8,
    ) -> Result<()> {
        if mask & !7 != 0 {
            return Err(Error::Invalid(Invalid::Interrupt));
        }
        Client(number).write(self, h, wire::MASK1, mask).await
    }
    /// Clear handled SCP causes and complete the pulse required by
    /// peripherals on the WCD link. Data port causes must be handled
    /// through their individual status registers first.
    pub async fn acknowledge<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        number: Number,
        alert: Alert,
    ) -> Result<()> {
        let client = Client(number);
        client.acknowledge(self, h, alert).await?;
        if alert.causes & wire::IMPLEMENTATION != 0 {
            client.write(self, h, wire::INT1, 0).await?;
        }
        Ok(())
    }
}
