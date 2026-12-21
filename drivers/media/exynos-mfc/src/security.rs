//! Exclusive protected operation on security_ctrl cores.
//!
//! linux: mfc_core_ops.c __mfc_core_prot_firmware,
//! mfc_core_pm.c mfc_core_protection_on/off,
//! mfc_core_run.c mfc_core_run_init_hw, mfc_core_run_sleep and
//! mfc_core_run_wakeup, mfc_core_hw_reg_api.c mfc_core_reset_mfc,
//! mfc_core_nal_q.c mfc_core_nal_q_check_enable.
//!
//! Hold one core in a single protection domain for the entire session.
//! Before construction the platform must isolate all mappings, arrange
//! clean contexts and provide the authorized secure firmware allocation.
//! Monitor operations protect the image and engine separately. They never
//! make frames accessible to the normal world. The caller must quiesce
//! other users of the same monitor resources and DMA domain.
use crate::{
    Buffers, Command, Config, Controller, Error, Fault, Features, Firmware, Invalid, Released,
    Result, State, Unsupported,
};
use hw::{Barrier, Diag, Fence, Kind, Mmio, Sleep};
use smccc::{
    Monitor,
    exynos::media::{self, Protection, Resource},
};
use video::{Memory, Protected};

/// Supported monitor engine selectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Core {
    /// PROT_MFC.
    First,
    /// PROT_MFC1.
    Second,
}

impl Core {
    /// linux: exynos-smc.h, mfc_core_pm.c core->id * PROT_MFC1.
    #[must_use]
    pub const fn id(self) -> u32 {
        match self {
            Self::First => 0,
            Self::Second => 23,
        }
    }
}

/// Platform contract for protected firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Security {
    /// Exclusive hardware core.
    pub core: Core,
    /// Address required by the platform's secure allocator and monitor.
    /// linux: mfc_buf.c checks the DRM mapping against MFC_SECURE_FW_BASE.
    pub firmware_iova: u32,
}

impl Security {
    pub(crate) fn check(self, address: u64, split_base: bool, features: Features) -> Result<()> {
        if !split_base || address != u64::from(self.firmware_iova) {
            return Err(Invalid::Security.into());
        }
        if !features.contains(Features::MEM_CLEAR) {
            return Err(Unsupported::Features(Features::MEM_CLEAR.0).into());
        }
        Ok(())
    }
}

/// Independent ownership of the firmware mapping and codec engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Firmware may remain protected through sleep.
    pub firmware: media::State,
    /// Engine protection is relinquished for power gating.
    pub engine: media::State,
    /// The core may be accessing storage. A failed drain leaves this set.
    pub active: bool,
}

impl Status {
    /// All monitor ownership and hardware accesses have ended.
    #[must_use]
    pub const fn released(self) -> bool {
        !self.active
            && matches!(self.engine, media::State::Free)
            && matches!(self.firmware, media::State::Free)
    }
}

pub(crate) struct Secure {
    firmware: Protection,
    engine: Protection,
    active: bool,
}

impl Secure {
    fn status(&self) -> Status {
        Status {
            firmware: self.firmware.state(),
            engine: self.engine.state(),
            active: self.active,
        }
    }

    fn set<B: Barrier + ?Sized, T: Monitor + ?Sized>(
        owner: &mut Protection,
        b: &B,
        t: &mut T,
        enable: bool,
    ) -> Result<()> {
        b.fence(Fence::DmaWrite);
        owner.set(t, enable).map_err(|err| match err {
            media::Error::Transport(Kind::Gone) => Error::Gone,
            other => Fault::Protection(other).into(),
        })
    }

    fn release<B: Barrier + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        b: &B,
        t: &mut T,
    ) -> Result<()> {
        Self::set(&mut self.engine, b, t, false)?;
        Self::set(&mut self.firmware, b, t, false)?;
        b.fence(Fence::DmaRead);
        Ok(())
    }
}

impl<'a, M: Mmio, L, const S: usize, const N: usize> Controller<'a, M, Protected<L>, S, N> {
    /// Take ownership of device-only buffers. Only a security_ctrl core
    /// with firmware context clearing can enter this mode. No hardware
    /// or secure service access occurs during construction.
    pub fn new_protected(
        regs: M,
        buffers: Buffers<Protected<L>>,
        config: Config<'a>,
        security: Security,
    ) -> Result<Self> {
        security.check(
            buffers.firmware.iova().0,
            config.nonsecure_base,
            config.features,
        )?;
        let guard = Secure {
            firmware: Protection::new(Resource::MfcFirmware(security.firmware_iova)),
            engine: Protection::new(Resource::Engine(security.core.id())),
            active: false,
        };
        Self::attach(regs, buffers, config, Some(guard))
    }

    fn guard(&mut self) -> Result<&mut Secure> {
        self.secure.as_mut().ok_or_else(|| Invalid::Security.into())
    }

    /// Last acknowledgements and DMA ownership, including on failure.
    #[must_use]
    pub fn protection(&self) -> Option<Status> {
        self.secure.as_ref().map(Secure::status)
    }

    async fn boot_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
        wake: bool,
    ) -> Result<Firmware> {
        if !wake {
            Secure::set(&mut self.guard()?.firmware, h, t, true)?;
        }
        self.prepare_boot(h, wake)?;
        let guard = self.guard()?;
        Secure::set(&mut guard.engine, h, t, true)?;
        guard.active = true;
        self.transfer(h, wake).await
    }

    /// Authorize the secure image, enter protected mode and wait for
    /// firmware transfer and SYS_INIT. On cancellation call [`Self::stop_protected`].
    pub async fn start_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<Firmware> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => {}
            _ => return Err(Invalid::State.into()),
        }
        self.boot_protected(h, t, false)
            .await
            .map_err(|err| self.fail(h, err))
    }

    /// Save instance state, then release only the IP before power gating.
    pub async fn suspend_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        self.idle()?;
        self.core_command(h, Command::Sleep)
            .await
            .map_err(|err| self.fail(h, err))?;
        let guard = self.guard()?;
        guard.active = false;
        Secure::set(&mut guard.engine, h, t, false).map_err(|err| self.fail(h, err))?;
        hw::lifecycle::enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }

    /// Reacquire IP protection before the RISC wakeup handshake. The
    /// protected image, system context and frame leases must remain live.
    pub async fn resume_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        self.boot_protected(h, t, true)
            .await
            .map_err(|err| self.fail(h, err))?;
        Ok(())
    }

    /// Flush an idle instance, quiesce DMA, then release the IP and
    /// firmware in reverse order. Retry on failure. Completed releases
    /// are not repeated. A failed bus drain retains both protections.
    pub async fn stop_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Running && self.direct.is_none() {
            self.flush_cache(h).await?;
        }
        if self.guard()?.active {
            self.drain(h).await.map_err(|err| self.fail(h, err))?;
            self.guard()?.active = false;
        }
        self.guard()?
            .release(h, t)
            .map_err(|err| self.fail(h, err))?;
        self.reclaim(h);
        Ok(())
    }

    /// Return every allocation only after all ownership has been
    /// relinquished. The error returns the intact controller for retry.
    #[allow(
        clippy::result_large_err,
        reason = "the heapless owner must retain every lease"
    )]
    pub fn into_protected_buffers(
        self,
    ) -> core::result::Result<Released<Protected<L>, S, N>, Self> {
        if matches!(self.state, State::Attached | State::Stopped | State::Gone)
            && self.protection().is_some_and(Status::released)
        {
            Ok(self.release())
        } else {
            Err(self)
        }
    }

    /// Finish monitor cleanup after permanent removal. The platform
    /// must have reset and isolated this core and fenced all in-flight
    /// accesses, including upstream bus traffic. No core registers are
    /// accessed. On failure retain the controller and all mappings.
    pub fn release_isolated<H: Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        let guard = self.guard()?;
        guard.active = false;
        guard.release(h, t)?;
        self.reclaim(h);
        Ok(())
    }
}
