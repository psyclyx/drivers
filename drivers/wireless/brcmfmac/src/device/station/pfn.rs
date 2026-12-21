//! Resumable preferred-network scan programming.
//!
//! linux: `dhd_pno.c` dhd_pno_clean, dhd_pno_set_for_ssid and
//! _dhd_pno_enable. Control requests are serialized by the caller.
//! Use [`Session::apply_preferred`] exclusively while a job has a
//! pending command so its response cannot be drained by another client.
use super::{Completion, MAX_REQUEST, MAX_RESPONSE, Session};
use crate::{
    Error, Fault, Invalid, Result,
    wire::wl::{
        Request, code,
        pfn::{PARAM_BYTES, Plan, Version},
    },
};
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

/// Next command or stable state of the schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Disable matching.
    Disable,
    /// Discard the previous table.
    Clear,
    /// Query `pfn_set` version.
    Discover,
    /// Set periodic and adaptive timing.
    Timing,
    /// Add the ordered SSIDs.
    Networks,
    /// Restrict channels.
    Channels,
    /// Arm matching.
    Enable,
    /// Successfully enabled.
    Active,
    /// The disable and clear commands completed.
    Stopped,
    /// Firmware rejected a request or returned an invalid version.
    /// Start cleanup with [`Schedule::stop`].
    Failed,
}
/// One active or interrupted configuration. Keep the same job and
/// control buffers until stopped or the device has been isolated.
#[must_use]
pub struct Schedule<'a> {
    plan: Option<Plan<'a>>,
    step: Step,
    version: Option<Version>,
    scratch: usize,
    owner: Option<(u64, u8)>,
    pending: Option<u16>,
}
impl<'a> Schedule<'a> {
    /// Preflight a plan before disabling any existing firmware scan.
    pub fn new(plan: Plan<'a>) -> Result<Self> {
        Ok(Self {
            plan: Some(plan),
            scratch: plan.validate()?,
            ..Self::cleanup()
        })
    }
    /// Standalone disable and clear for a previously active schedule.
    /// Drain any earlier in-flight request first.
    pub const fn cleanup() -> Self {
        Self {
            plan: None,
            step: Step::Disable,
            version: None,
            scratch: 0,
            owner: None,
            pending: None,
        }
    }
    /// Request teardown. The next [`Session::apply_preferred`] drains
    /// an interrupted command before disabling and clearing the table.
    pub fn stop(&mut self) {
        self.plan = None;
        self.scratch = 0;
        if self.pending.is_none() && self.step != Step::Stopped {
            self.step = Step::Disable;
        }
    }
    /// Largest command scratch requirement, excluding the iovar name.
    pub const fn workspace(&self) -> usize {
        self.scratch
    }
    /// Progress through the command sequence.
    pub const fn step(&self) -> Step {
        self.step
    }
    /// A command has been published but its response is not yet drained.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// Negotiated timing format.
    pub const fn version(&self) -> Option<Version> {
        self.version
    }
    /// Invalidate a job only after reset and [`super::Control::reset_stopped`].
    /// A fresh schedule is required to enable scans on the new firmware.
    pub fn after_reset(&mut self) {
        *self = Self::cleanup();
        self.step = Step::Stopped;
    }
    fn command<'s>(&self, scratch: &'s mut [u8]) -> Result<Request<'s>> {
        match self.step {
            Step::Disable => Ok(Request::set("pfn", &[0; 4])),
            Step::Clear => Ok(Request::set("pfnclear", &[])),
            Step::Discover => Ok(Request::get("pfn_set", &[0; PARAM_BYTES])),
            Step::Timing => {
                let n = self
                    .plan
                    .ok_or(Invalid::State)?
                    .parameters(self.version.ok_or(Invalid::State)?, scratch)?;
                Ok(Request::set("pfn_set", &scratch[..n]))
            }
            Step::Networks => {
                let n = self.plan.ok_or(Invalid::State)?.encode_networks(scratch)?;
                Ok(Request::set("pfn_add", &scratch[..n]))
            }
            Step::Channels => {
                let n = self.plan.ok_or(Invalid::State)?.frequencies(scratch)?;
                Ok(Request::set("pfn_cfg", &scratch[..n]))
            }
            Step::Enable => Ok(Request::set("pfn", &[1, 0, 0, 0])),
            Step::Active | Step::Stopped | Step::Failed => Err(Invalid::State.into()),
        }
    }
    fn received(&mut self, reply: Result<usize>, data: &[u8]) -> Result<Step> {
        if self.plan.is_none() && !matches!(self.step, Step::Disable | Step::Clear) {
            // Teardown was requested while an earlier setting was in flight.
            // The response was consumed. Disable even if firmware rejected it.
            if let Err(e) = reply
                && !matches!(e, Error::Device(Fault::Command { .. }))
            {
                return Err(e);
            }
            return Ok(Step::Disable);
        }
        if self.step == Step::Discover {
            self.version = Some(match reply {
                Ok(n) => Version::parse(&data[..n])?,
                Err(Error::Device(Fault::Command {
                    code: code::GET_VAR,
                    status: -23,
                })) => Version::V2,
                Err(e) => return Err(e),
            });
            return Ok(Step::Timing);
        }
        reply?;
        Ok(match self.step {
            Step::Disable => Step::Clear,
            Step::Clear if self.plan.is_none() => Step::Stopped,
            Step::Clear => Step::Discover,
            Step::Timing => Step::Networks,
            Step::Networks => Step::Channels,
            Step::Channels => Step::Enable,
            Step::Enable => Step::Active,
            _ => return Err(Invalid::State.into()),
        })
    }
}

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Enable or disable the firmware's built-in randomized scan address.
    /// The firmware selects the address. Keep enabled through a scheduled
    /// scan if requested by the host. linux: `wl_cfgscan.c`
    /// wl_cfg80211_scan_mac_enable and wl_cfg80211_scan_mac_disable.
    pub async fn scan_privacy(&mut self, enabled: bool) -> Result<()> {
        self.set(Request::set(
            "scanmac",
            &[0, 0, 4, 0, u8::from(enabled), 0, 0, 0],
        ))
        .await
    }
    fn preferred_owner(&self, schedule: &Schedule<'_>) -> Result<(u64, u8)> {
        let owner = (self.radio.ctrl.epoch, self.interface);
        if self.bss != 0 || schedule.owner.is_some_and(|v| v != owner) {
            return Err(Invalid::State.into());
        }
        Ok(owner)
    }
    /// Publish one command without waiting, or report `false` at a
    /// stable state. Reserve [`Schedule::workspace`] bytes. Reuse the
    /// same job with [`Self::finish_preferred`] before publishing more.
    pub fn begin_preferred(
        &mut self,
        schedule: &mut Schedule<'_>,
        scratch: &mut [u8],
    ) -> Result<bool> {
        let owner = self.preferred_owner(schedule)?;
        if schedule.pending() {
            return Err(Invalid::Busy.into());
        }
        if matches!(schedule.step, Step::Active | Step::Stopped) {
            return Ok(false);
        }
        // The longest setter name is "pfn_add" or "pfn_cfg", plus NUL.
        // Teardown needs nine bytes for "pfnclear" and its terminator.
        let limit = if schedule.plan.is_some() {
            schedule.scratch + 8
        } else {
            9
        };
        if scratch.len() < schedule.scratch {
            return Err(Invalid::Command.into());
        }
        if limit > self.control.input.len().min(MAX_REQUEST)
            || limit > self.control.response.len().min(MAX_RESPONSE)
        {
            return Err(Invalid::Dma.into());
        }
        let command = schedule.command(scratch)?;
        let size = if schedule.step == Step::Discover {
            PARAM_BYTES
        } else {
            0
        };
        let id = self.begin(command, size)?;
        schedule.owner = Some(owner);
        schedule.pending = Some(id);
        Ok(true)
    }
    /// Consume the pending reply. A timeout or cancellation leaves the
    /// published transaction and step reserved for another call.
    pub async fn finish_preferred(&mut self, schedule: &mut Schedule<'_>) -> Result<()> {
        self.preferred_owner(schedule)?;
        let id = schedule.pending.ok_or(Invalid::State)?;
        if self
            .control
            .pending
            .is_none_or(|pending| pending.transaction != id)
        {
            return Err(Invalid::State.into());
        }
        let mut data = [0; PARAM_BYTES];
        let reply = self.finish(&mut data).await;
        if self.control.pending() {
            return reply.map(|_| ());
        }
        schedule.pending = None;
        match schedule.received(reply, &data) {
            Ok(step) => {
                schedule.step = step;
                Ok(())
            }
            Err(e) => {
                schedule.step = Step::Failed;
                Err(e)
            }
        }
    }
    /// Apply or resume a whole PFN schedule. Subscribe to
    /// [`crate::wire::wl::event::Mask::preferred`] and post event buffers
    /// first. The caller must retain event routing until the final
    /// disable and clear are acknowledged.
    pub async fn apply_preferred(
        &mut self,
        schedule: &mut Schedule<'_>,
        scratch: &mut [u8],
    ) -> Result<()> {
        while schedule.pending() || self.begin_preferred(schedule, scratch)? {
            self.finish_preferred(schedule).await?;
        }
        Ok(())
    }
}
