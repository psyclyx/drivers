//! Clock retention for the application processor's local channels.
//! linux: ipa3_suspend_apps_pipes, _ipa_suspend_resume_pipe,
//! ipa_runtime_suspend and ipa_runtime_resume.
use crate::{
    Controller, Invalid, Result, State,
    error::engine,
    regs::{Causes, STATE_TX_WRAPPER, Wrapper, read},
    row::Version,
};
use hw::{DmaBuffer, Hal, Mmio, lifecycle::enter, wait::delay};
use qcom_gsi::{Controller as Gsi, Group, QueueState};
mod plan;
use plan::Plan;

/// Reason for retaining the active power vote. No interrupt is cleared
/// and no packet, completion or descriptor is consumed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wake {
    /// An event ring still has work or a receiver lacks posted storage.
    Queue(u8),
    /// Open aggregates, one bit per IPA endpoint. Zero when only endpoints
    /// from 32 up are open, which [`Controller::active_wide`] reports.
    Aggregate(u32),
    /// Coalescing engine has open frames.
    Coalescing(u8),
    /// Endpoint wake requests, including acknowledged notifications. Zero
    /// when only endpoints from 32 up asked. [`Controller::waking`] has all.
    Endpoint(u32),
    /// Another enabled interrupt is pending.
    Interrupt(Causes),
    /// Previously acknowledged monitor, firmware or drop work.
    Notification,
}

#[derive(Debug, Default)]
pub(crate) struct Progress {
    plan: Plan,
    paused: u8,
    started: u8,
    settled: bool,
    rollback: Option<Wake>,
}

impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    /// Endpoints requesting wake, including acknowledged notifications.
    pub fn waking(&self) -> Result<u64> {
        self.hardware()?;
        let row = self.row();
        let n = &self.notifications;
        Ok(row.bitmap(&self.m, row.IRQ_SUSPEND_INFO)?
            | u64::from(n.suspended)
            | u64::from(n.suspended_high) << 32)
    }
    fn armed(&self, mask: u64) -> Result<()> {
        let row = self.row();
        if row.bitmap(&self.m, row.IRQ_SUSPEND_EN)? & mask != mask
            || read(&self.m, row.IPA_IRQ_EN)? & Causes::SUSPEND.0 == 0
        {
            return Err(Invalid::Wake.into());
        }
        Ok(())
    }
    fn frames(&self, plan: &Plan) -> Result<Option<Wake>> {
        // IPA 5.5 publishes no open-frame count. Its frames are force closed
        // before the first stop instead, see `suspend`.
        if plan.coalescing != 0 && self.version == Version::V4_11 {
            let open = Wrapper(read(&self.m, STATE_TX_WRAPPER)?).get(Wrapper::OPEN);
            if open != 0 {
                return Ok(Some(Wake::Coalescing(open as u8)));
            }
        }
        let aggregates = self.active_wide()? & plan.consumers;
        Ok((aggregates != 0).then_some(Wake::Aggregate(aggregates as u32)))
    }
    fn wake(&self, plan: &Plan) -> Result<Option<Wake>> {
        if let Some(block) = self.frames(plan)? {
            return Ok(Some(block));
        }
        let pending = self.waking()?;
        if pending != 0 {
            return Ok(Some(Wake::Endpoint(pending as u32)));
        }
        let status =
            read(&self.m, self.row().IPA_IRQ_STTS)? & read(&self.m, self.row().IPA_IRQ_EN)?;
        if status != 0 {
            return Ok(Some(Wake::Interrupt(Causes(status))));
        }
        let n = &self.notifications;
        Ok(
            (n.dropped | n.dropped_high != 0 || n.event.is_some() || n.ring)
                .then_some(Wake::Notification),
        )
    }

    /// Final wake check in the caller's interrupt and clock handoff
    /// critical section. Accesses the IPA aperture, so keep clocks on.
    pub fn pending_wake(&self) -> Result<Option<Wake>> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.armed(self.power.plan.consumers)?;
        self.wake(&self.power.plan)
    }

    /// Stop local GSI channels for a retained clock transition. Supply all
    /// allocated groups, coalescing first, remaining consumers next and
    /// producers last. Arm every receiver with [`Self::interrupts`], stop
    /// submissions and drain producers before calling. External ring owners
    /// must release their contexts first.
    ///
    /// None means all groups are paused. Recheck [`Self::pending_wake`]
    /// before gating. Some means the groups are running and the caller
    /// must handle the reported work. On timeout or cancellation, keep
    /// power and mappings live and retry with the same groups. A cancelled
    /// rollback resumes the rollback. [`Self::resume`] also aborts an
    /// incomplete suspend.
    pub async fn suspend<G: Mmio, X: Mmio, D: DmaBuffer>(
        &mut self,
        h: &impl Hal,
        g: &mut Gsi<G>,
        groups: &mut [Group<'_, '_, X, D>],
    ) -> Result<Option<Wake>> {
        let plan = Plan::new(&self.config, groups)?;
        if matches!(self.state, State::Suspending | State::Resuming)
            && self.power.rollback.is_some()
        {
            let reason = self.power.rollback;
            self.resume(h, g, groups).await?;
            return Ok(reason);
        }
        if self.drain.is_some() || self.control.pending() {
            return Err(Invalid::Busy.into());
        }
        match self.state {
            State::Running => {
                plan.states(groups, 0, 0, true)?;
                g.retention(plan.channels, plan.events).map_err(engine)?;
                self.armed(plan.consumers)?;
                for group in groups.iter() {
                    if !group.quiet().map_err(engine)? {
                        return Ok(Some(Wake::Queue(group.event().id)));
                    }
                }
                if self.version == Version::V5_5 && plan.coalescing != 0 {
                    // linux: ipa3_force_close_coal in the downstream driver.
                    self.close_wide(h, plan.coalescing).await?;
                    if !groups[0].quiet().map_err(engine)? {
                        return Ok(Some(Wake::Queue(groups[0].event().id)));
                    }
                }
                self.power = Progress {
                    plan,
                    ..Progress::default()
                };
                enter(h, &mut self.state, State::Suspending);
            }
            State::Suspending if plan == self.power.plan => {
                plan.states(groups, self.power.paused, 0, false)?;
                self.armed(plan.consumers)?;
            }
            _ => return Err(Invalid::State.into()),
        }
        if let Some(reason) = self.pause(h, g, groups).await? {
            self.power.rollback = Some(reason);
            self.resume(h, g, groups).await?;
            return Ok(Some(reason));
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(None)
    }

    async fn pause<G: Mmio, X: Mmio, D: DmaBuffer>(
        &mut self,
        h: &impl Hal,
        g: &mut Gsi<G>,
        groups: &mut [Group<'_, '_, X, D>],
    ) -> Result<Option<Wake>> {
        let plan = self.power.plan;
        while self.power.paused < plan.total {
            if self.power.paused == plan.rx && !self.power.settled {
                if let Some(reason) = self.frames(&plan)? {
                    return Ok(Some(reason));
                }
                if plan.coalescing != 0 {
                    delay(h, self.config.timeouts.retention).await;
                }
                if let Some(reason) = self.wake(&plan)? {
                    return Ok(Some(reason));
                }
                self.power.settled = true;
            }
            let group = &mut groups[usize::from(self.power.paused)];
            group.pause(g, h).await.map_err(engine)?;
            self.power.paused += 1;
            if !group.quiet().map_err(engine)? {
                return Ok(Some(Wake::Queue(group.event().id)));
            }
        }
        g.retention(plan.channels, plan.events).map_err(engine)?;
        // Recheck all consumers after the last stop. A completion can arrive
        // while a different event ring is in the command engine.
        for group in groups {
            if !group.quiet().map_err(engine)? {
                return Ok(Some(Wake::Queue(group.event().id)));
            }
        }
        self.armed(plan.consumers)?;
        self.wake(&plan)
    }

    /// Restore the retained groups in hardware order after power and
    /// interrupt routing are stable. This never resets a queue, consumes
    /// a wake cause or loses an outstanding receive buffer. Retry on
    /// timeout with the same assignments. After confirmed power loss use
    /// [`Controller::lost`] and notify the GSI engine and each queue.
    pub async fn resume<G: Mmio, X: Mmio, D: DmaBuffer>(
        &mut self,
        h: &impl Hal,
        g: &mut Gsi<G>,
        groups: &mut [Group<'_, '_, X, D>],
    ) -> Result<()> {
        let plan = Plan::new(&self.config, groups)?;
        if plan != self.power.plan
            || !matches!(
                self.state,
                State::Suspending | State::Suspended | State::Resuming
            )
        {
            return Err(Invalid::State.into());
        }
        plan.states(
            groups,
            self.power.paused,
            self.power.started,
            self.state == State::Resuming,
        )?;
        self.check_guards()?;
        if self.state == State::Suspending
            && let Some(group) = groups.get_mut(usize::from(self.power.paused))
            && group.state() == QueueState::Pausing
        {
            // A cancelled STOP must retire before any START is issued.
            group.pause(g, h).await.map_err(engine)?;
            self.power.paused += 1;
        }
        enter(h, &mut self.state, State::Resuming);
        while self.power.started < self.power.paused {
            groups[usize::from(self.power.started)]
                .start(g, h)
                .await
                .map_err(engine)?;
            self.power.started += 1;
        }
        g.retention(plan.channels, plan.events).map_err(engine)?;
        self.alive()?;
        self.power = Progress::default();
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
