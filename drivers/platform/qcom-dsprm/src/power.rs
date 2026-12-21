//! Reference-counted ADSP low-power inhibition.
//!
//! linux: drivers/soc/qcom/adsp_vote_qmi.c pgs_vote_send_sync_msg.
use crate::{
    Error, Fault, Invalid, Result, Wait,
    error::{STATE, transport},
};
use hw::{Bound, Diag, Sleep};
use ipc::{
    Packet,
    qmi::{Channel, State},
};
use qmi::pgs::{self, Vote};
/// Local host ownership change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    /// Prevent ADSP low-power entry.
    Acquire,
    /// Release this caller's outstanding hold.
    Release,
}
impl Change {
    pub(crate) fn next(self, current: u32) -> Result<u32> {
        match self {
            Self::Acquire => current.checked_add(1),
            Self::Release => current.checked_sub(1),
        }
        .ok_or(Error::Invalid(Invalid::Count))
    }
}
fn channel(e: ipc::qmi::Error) -> Error {
    match e {
        ipc::qmi::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Vote,
            timeout,
        },
        ipc::qmi::Error::Invalid(_) => STATE,
        ipc::qmi::Error::Device(ipc::qmi::Fault::Transport(k)) => transport(k),
        _ => transport(e),
    }
}
/// One host's vote on a bound PGS QMI session. Only transitions
/// between zero and nonzero holds reach the DSP.
#[must_use]
pub struct Votes {
    channel: Channel<[u8; pgs::REQUEST], [u8; pgs::REPLY]>,
    timeout: Bound,
    current: u32,
    target: Option<u32>,
    failed: bool,
}
impl Votes {
    /// Begin with no local holds or pending remote requests.
    pub fn new(timeout: Bound) -> Result<Self> {
        let channel = Channel::new([0; pgs::REQUEST], [0; pgs::REPLY]).map_err(channel)?;
        Ok(Self {
            channel,
            timeout,
            current: 0,
            target: None,
            failed: false,
        })
    }
    /// Number of committed local holds.
    pub const fn count(&self) -> u32 {
        self.current
    }
    /// Pending new count while waiting for the DSP.
    pub const fn target(&self) -> Option<u32> {
        self.target
    }
    /// Exchange phase.
    pub const fn state(&self) -> State {
        if self.failed {
            State::Failed
        } else {
            self.channel.state()
        }
    }
    /// Adjust the count locally or queue a vote. Returns true if
    /// [`Self::finish`] must send a request.
    pub fn begin(&mut self, h: &(impl Diag + ?Sized), change: Change) -> Result<bool> {
        if self.target.is_some() || self.state() != State::Idle {
            return Err(STATE);
        }
        let next = change.next(self.current)?;
        if self.current != 0 && next != 0 {
            self.current = next;
            return Ok(false);
        }
        self.channel
            .begin(h, |dst, id| Vote(next != 0).write(dst, id))
            .map_err(channel)?;
        self.target = Some(next);
        Ok(true)
    }
    /// Cancel an unpublished vote, preserving the active hold count.
    pub fn cancel(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.channel.cancel_unsent(h).map_err(channel)?;
        self.target = None;
        Ok(())
    }
    /// Complete a pending exchange. A remote rejection leaves the old
    /// count unchanged. A timeout leaves the exchange resumable.
    pub async fn finish(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<u32> {
        let target = self.target.ok_or(STATE)?;
        let reply = self
            .channel
            .finish(p, h, self.timeout, &mut |_| {})
            .await
            .map_err(channel)?;
        let status = pgs::status(reply).map_err(|e| {
            self.failed = true;
            Error::Device(Fault::Service(e))
        })?;
        self.target = None;
        if !status.is_ok() {
            return Err(Error::Device(Fault::Vote(status)));
        }
        self.current = target;
        Ok(target)
    }
    /// Change the aggregate vote and return the new hold count.
    pub async fn adjust(
        &mut self,
        p: &mut (impl Packet + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        change: Change,
    ) -> Result<u32> {
        self.channel
            .verify_transport(p.generation(), h)
            .map_err(channel)?;
        if self.begin(h, change)? {
            self.finish(p, h).await
        } else {
            Ok(self.current)
        }
    }
    /// Invalidate all local holds after subsystem reset. Active clients
    /// must acquire their votes again after discovering the new server.
    pub fn reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.channel.reset(h);
        self.current = 0;
        self.target = None;
        self.failed = false;
    }
}
