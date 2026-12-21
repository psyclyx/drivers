//! Shared TSENS reset through secure firmware.
//!
//! linux: tsens2xxx_get_temp. A reset affects every member. Verify
//! each layout before replaying any saved interrupt configuration.
use crate::{
    Controller, Error, Fault, Invalid, Result, State, Unsupported, Wait,
    regs::read,
    regs::{TSENS_TM_CRITICAL_INT_EN, TSENS_TM_INT_EN},
};
use hw::{
    Hal, Mmio,
    error::BusError,
    lifecycle::enter,
    wait::{self, Paced},
};
use scm::{Command, Request, Scm, service};
/// Firmware recovery operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Recovery {
    /// Reinitialize every controller sharing this reset.
    pub command: Command,
}

impl Recovery {
    /// Vendor service ID from __qcom_scm_tsens_reinit.
    pub const LINUX: Self = Self {
        command: service::TSENS_REINIT,
    };
}
async fn attempt<M: Mmio, S: Scm + ?Sized, H: Hal + ?Sized>(
    group: &[Controller<M>],
    source: usize,
    scm_bus: &mut S,
    h: &H,
    policy: Recovery,
) -> Result<()> {
    let source_ctrl = &group[source];
    let timeouts = source_ctrl.cfg.timeouts;
    let request = Request::new(policy.command, []);
    let mut deadline = Paced::start(h, Wait::Reinit, timeouts.reinit);
    loop {
        wait::until(h, Wait::Write, timeouts.write, || {
            source_ctrl
                .tm
                .write(TSENS_TM_INT_EN, TSENS_TM_CRITICAL_INT_EN);
            match read(&source_ctrl.tm, TSENS_TM_INT_EN) {
                Ok(v) if v & TSENS_TM_CRITICAL_INT_EN == 0 => None,
                r => Some(r),
            }
        })
        .await??;
        let status = scm_bus
            .call(h, &request)
            .await
            .map_err(|e| match e.bus_kind() {
                hw::Kind::Gone => Error::Gone,
                k => Error::Device(Fault::Transport(k)),
            })?
            .0[0];
        if status != 0 {
            return Err(Error::Device(Fault::Firmware(status)));
        }
        let mut all = true;
        for member in group {
            match member.discover() {
                Ok(layout) if layout == member.sensors => (),
                Ok(_) => return Err(Error::Device(Fault::Layout)),
                Err(Error::Unsupported(Unsupported::Disabled)) => all = false,
                Err(e) => return Err(e),
            }
        }
        if all {
            for member in group {
                member.restore(h)?;
            }
            return deadline.ready(Ok(()));
        }
        deadline.not_yet_unread().await?;
    }
}
/// Recover a group after a first-round timeout. On cancellation all
/// members stay in `Recovering`. Quiesce IRQ delivery, recover the SCM
/// conduit if needed, and repeat the group operation before sampling.
pub async fn recover<M: Mmio, S: Scm + ?Sized, H: Hal + ?Sized>(
    group: &mut [Controller<M>],
    source: usize,
    scm_bus: &mut S,
    h: &H,
    policy: Recovery,
) -> Result<()> {
    if source >= group.len() || group.iter().any(|member| member.detected().is_none()) {
        return Err(Error::Invalid(Invalid::Group));
    }
    for member in &mut *group {
        member.invalidate_irqs();
        enter(h, &mut member.state, State::Recovering);
    }
    let result = attempt(group, source, scm_bus, h, policy).await;
    for member in group {
        enter(
            h,
            &mut member.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
    }
    result
}
