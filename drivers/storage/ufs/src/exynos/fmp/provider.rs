//! Secure monitor and key distribution sequencing.
//!
//! linux: `ufs-exynos-crypto.c` `pixel_ufs_crypto_configure_hw` /
//! `pixel_ufs_crypto_resume` and `include/linux/soc/samsung/exynos-smc.h`.
use crate::{
    Controller, Fault, Result,
    error::key_service,
    exynos::{Action, Exynos, Iocc, Resources, regs},
};
use gsa::kdn::{Operation, Service};
use hw::Hal;
use smccc::{Function, Monitor};
use syscon::Syscon;

/// SMC_CMD_FMP_SECURITY, embedded host.
pub const SECURITY: Function = Function::parse(0xc200_1810).unwrap();
/// SMC_CMD_SMU with SMU_INIT.
pub const INITIALIZE: Function = Function::parse(0xc200_1850).unwrap();
/// SMC_CMD_FMP_SMU_RESUME.
pub const RESUME: Function = Function::parse(0xc200_1860).unwrap();

/// Visible controls are MKE and DT. KE is per-slot and never read
/// through this register. The Linux check does not require RDY.
#[must_use]
pub const fn configured(monitor: u32) -> bool {
    monitor & 3 == 1
}

fn secure(m: &mut impl Monitor, op: Function, mode: u64) -> Result<()> {
    let frame = op.frame([0, 0, mode, 0, 0, 0, 0]);
    let status = m.invoke(frame).map_err(key_service)?[0];
    if status != 0 {
        return Err(Fault::Fmp {
            function: op.raw(),
            status,
        }
        .into());
    }
    Ok(())
}

/// Compose the ordinary power and coherence provider with a GSA service,
/// SMCCC conduit and HSI2 register provider. The HCI reset following
/// `Action::ConfigureKdn` applies the selected mode. Slot restoration
/// runs after each controller enable.
pub struct Provider<H, K, M, S, R> {
    hal: H,
    keys: K,
    monitor: M,
    sys: S,
    iocc: Option<Iocc>,
    resources: R,
    initialized: bool,
    owns_exchange: bool,
}

impl<H, K, M, S, R> Provider<H, K, M, S, R> {
    /// Supply the GSA clock, mailbox service, secure monitor and HSI2
    /// aperture. `resources` receives only power and coherence actions.
    pub const fn new(hal: H, keys: K, monitor: M, sys: S, resources: R) -> Self {
        Self {
            hal,
            keys,
            monitor,
            sys,
            iocc: None,
            resources,
            initialized: false,
            owns_exchange: false,
        }
    }

    /// Share the HSI2 system controller between the coherence field and
    /// KDN monitor. This handles [`Action::Coherent`] locally, leaving
    /// only [`Action::PhyPower`] to the external resource provider.
    #[must_use]
    pub const fn with_iocc(mut self, iocc: Iocc) -> Self {
        self.iocc = Some(iocc);
        self
    }

    /// Access the same mailbox between host operations, e.g. to acquire
    /// its wake lease, manage slots, or finish a late reply.
    pub fn keys(&mut self) -> &mut K {
        &mut self.keys
    }

    /// Called after a real loss of secure-processor state. Re-establish
    /// the mailbox separately. Stop the host and invalidate its managed
    /// slots before the next power-up.
    pub fn after_secure_reset(&mut self) {
        self.initialized = false;
        self.owns_exchange = false;
    }

    /// Recover the handles after stopping the controller.
    pub fn into_parts(self) -> (H, K, M, S, R) {
        (self.hal, self.keys, self.monitor, self.sys, self.resources)
    }
}

impl<H: Hal, K: Service, M, S, R> Provider<H, K, M, S, R> {
    async fn exchange(&mut self, op: Operation<'_>) -> Result<()> {
        if self.keys.kdn_pending() {
            return Err(Fault::Busy.into());
        }
        self.owns_exchange = true;
        let result = self.keys.kdn(&self.hal, op).await;
        self.owns_exchange = self.keys.kdn_pending();
        result.map_err(key_service)
    }
}

impl<H: Hal, K: Service, M: Monitor, S: Syscon, R: Resources<Action>> Resources<Action>
    for Provider<H, K, M, S, R>
{
    async fn apply(&mut self, action: Action) -> Result<()> {
        if let Action::Coherent(on) = action
            && let Some(iocc) = self.iocc
        {
            return iocc.apply(&mut self.sys, on);
        }
        match action {
            Action::ConfigureKdn => {
                if !self.initialized {
                    self.exchange(Operation::Configure).await?;
                }
                let value = self
                    .sys
                    .status(regs::HSI2_KDN_CONTROL_MONITOR)
                    .map_err(key_service)?;
                if !configured(value) {
                    return Err(Fault::KdnMode(value).into());
                }
                // CFG_DESCTYPE_3 enables the full 128-byte PRDT format.
                secure(&mut self.monitor, SECURITY, 3)?;
                let op = if self.initialized { RESUME } else { INITIALIZE };
                secure(&mut self.monitor, op, 0)?;
                self.initialized = true;
                Ok(())
            }
            Action::RestoreSlots => self.exchange(Operation::Restore).await,
            other => self.resources.apply(other).await,
        }
    }

    fn needs_recovery(&self, action: Action) -> bool {
        match action {
            Action::ConfigureKdn | Action::RestoreSlots => self.owns_exchange,
            Action::Coherent(_) if self.iocc.is_some() => false,
            other => self.resources.needs_recovery(other),
        }
    }

    async fn recover(&mut self, action: Action) -> Result<()> {
        match action {
            Action::ConfigureKdn | Action::RestoreSlots => {
                // Quiesce this exchange before power removal, retaining
                // the secure mailbox and its staging area throughout.
                if self.owns_exchange && self.keys.kdn_pending() {
                    self.keys.finish_kdn(&self.hal).await.map_err(key_service)?;
                }
                self.owns_exchange = false;
                Ok(())
            }
            Action::Coherent(_) if self.iocc.is_some() => Ok(()),
            other => self.resources.recover(other).await,
        }
    }
}

impl<Host: hw::Mmio, V, H, K, M, S, R> Controller<Host, Exynos<V, Provider<H, K, M, S, R>>> {
    /// Borrow the secure provider while the control path is idle.
    pub fn fmp_provider(&mut self) -> &mut Provider<H, K, M, S, R> {
        &mut self.platform.resources.provider
    }
}
