//! Secure AV1 job ownership.
//!
//! linux: video/gchips/bigo.c bigo_worker_thread wraps each complete
//! hardware job in SMC_PROTECTION_SET. BIGO_IOCX_MISC uses a separate
//! SMC_DRM_GET_PADDING_SIZE call with a mapping base, offset and length.
//!
//! Supply [`video::Protected`] allocator leases for *every* DMA mapping
//! on this controller. Serialize the secure monitor and engine across
//! power, cache and stream changes. Individual frames are authorized
//! only after the scheduler's dispatch has been revalidated. Completion
//! readback and AXI idle precede the matching release.
use crate::{
    Access, Buffer, Completion, Controller, Dispatch, Error, Fault, Invalid, Result, Session,
    State, Token,
};
use hw::{Barrier, Clock, Diag, Fence, Kind, Mmio, Sleep, error::BusError};
use smccc::{
    Function, Monitor, Registers,
    exynos::media::{self, Protection, Resource},
};
use video::{Arena, Memory, Protected, Span};

/// BIGO_SMC_ID, independent of instance or queue priority.
pub const ENGINE: u32 = 13;
/// BIGO_GET_PADDING_SIZE monitor operation.
pub const PADDING: Function = Function::parse(0x8200_211e).unwrap();

pub(crate) struct Frame {
    token: Token,
    lease: Protection,
}

fn failure(e: media::Error) -> Error {
    match e {
        media::Error::Transport(Kind::Gone) => Error::Gone,
        other => Fault::Protection(other).into(),
    }
}

pub(crate) fn request(area: Arena, access: Access, data: Span) -> Result<Registers> {
    if !access.allows(Access::Read) {
        return Err(Invalid::Access.into());
    }
    if area.base() == 0 || data.len == 0 || data.len > i32::MAX as u32 || !data.fits(area.bytes()) {
        return Err(Invalid::Buffer.into());
    }
    Ok(PADDING.frame([
        u64::from(area.base()),
        u64::from(data.offset),
        u64::from(data.len),
        0,
        0,
        0,
        0,
    ]))
}

impl<M: Mmio, D: Memory, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    pub(crate) fn holds(&self, token: Token) -> bool {
        self.protected.as_ref().is_some_and(|p| p.token == token)
    }
}

impl<'a, M: Mmio, L, const S: usize, const N: usize> Controller<'a, M, Protected<L>, S, N> {
    /// Current protection lease. A captured completion remains pinned
    /// until the monitor acknowledges release.
    #[must_use]
    pub fn protection(&self) -> Option<(Token, media::State)> {
        self.protected.as_ref().map(|p| (p.token, p.lease.state()))
    }

    /// Query the monitor's padding result for a range of a readable
    /// secure buffer. The response is W1 verbatim. The caller checks
    /// its meaning against the trusted codec layout before use.
    pub fn padding<B: Barrier + ?Sized, T: Monitor + ?Sized>(
        &self,
        b: &B,
        t: &mut T,
        key: Buffer,
        data: Span,
    ) -> Result<u32> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Running || self.protected.is_some() {
            return Err(Invalid::Busy.into());
        }
        let client = self.session(key.id())?;
        client.idle()?;
        let (area, access) = client.mapping(key)?;
        let frame = request(area, access, data)?;
        b.fence(Fence::DmaWrite);
        let result = t
            .invoke(frame)
            .map_err(|e| failure(media::Error::Transport(e.bus_kind())))?;
        b.fence(Fence::DmaRead);
        let status = result[0] as u32;
        if status != 0 {
            return Err(failure(media::Error::Status(status)));
        }
        Ok(result[1] as u32)
    }

    /// Validate the scheduler snapshot, protect the engine and launch
    /// the hardware job. Keep votes and all mappings live through
    /// [`Self::finish_protected`]. Use [`Self::recover_protected`] or
    /// [`Self::stop_protected`] if a launch failed with a held lease.
    pub fn launch_protected<H: Clock + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
        plan: Dispatch,
    ) -> Result<Token> {
        if self.next_job()? != Some(plan) {
            return Err(Invalid::Dispatch.into());
        }
        let mut frame = Frame {
            token: plan.token(),
            lease: Protection::new(Resource::Engine(ENGINE)),
        };
        h.fence(Fence::DmaWrite);
        if let Err(error) = frame.lease.set(t, true) {
            let err = failure(error);
            if frame.lease.state() == media::State::Free {
                return Err(err);
            }
            self.protected = Some(frame);
            return Err(self.fail(h, err));
        }
        self.protected = Some(frame);
        self.start_job(h, plan).map_err(|e| self.fail(h, e))?;
        Ok(plan.token())
    }

    fn relinquish<B: Barrier + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        b: &B,
        t: &mut T,
    ) -> Result<()> {
        if let Some(frame) = &mut self.protected {
            b.fence(Fence::DmaWrite);
            frame.lease.set(t, false).map_err(failure)?;
            b.fence(Fence::DmaRead);
            self.protected = None;
        }
        Ok(())
    }

    /// Finalize a split-IRQ, waited or aborted frame after the status
    /// bank has been captured and AXI has drained. Only then can the
    /// caller release the completion or dispatch another frame.
    pub fn finish_protected<H: Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
        token: Token,
    ) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Running || self.current.is_some() {
            return Err(Invalid::Busy.into());
        }
        if !self.holds(token)
            || self
                .session(token.id())?
                .result()
                .is_none_or(|(done, _)| done.token != token)
        {
            return Err(Invalid::Token.into());
        }
        self.relinquish(h, t).map_err(|err| self.fail(h, err))
    }

    /// Entire protected transaction, including a timeout's acknowledged
    /// abort. A failed drain or uncertain monitor result retains the job.
    pub async fn execute_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
        plan: Dispatch,
    ) -> Result<Completion> {
        let token = self.launch_protected(h, t, plan)?;
        let result = self.wait(h).await;
        if self.state == State::Running {
            self.finish_protected(h, t, token)?;
        }
        result
    }

    /// Confirm quiescence and engine identity before dropping a held
    /// lease. Pending work and captured results remain with their clients.
    pub async fn recover_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        self.recover_core(h).await?;
        self.relinquish(h, t).map_err(|err| self.fail(h, err))
    }

    /// Abort any active frame, drain the bus, relinquish the IP, then
    /// cancel queued frames. Retry after a failed release.
    pub async fn stop_protected<H: Sleep + Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        if self.state != State::Stopped {
            self.park(h).await?;
            self.relinquish(h, t).map_err(|err| self.fail(h, err))?;
            self.stopped(h);
        }
        Ok(())
    }

    /// Finish cleanup after permanent removal. The caller must have
    /// reset the engine and externally isolated all DMA first. This
    /// operation makes no accesses to the removed register aperture.
    pub fn release_isolated<H: Barrier + Diag + ?Sized, T: Monitor + ?Sized>(
        &mut self,
        h: &H,
        t: &mut T,
    ) -> Result<()> {
        if self.state != State::Gone {
            return Err(Invalid::State.into());
        }
        self.relinquish(h, t)?;
        self.stopped(h);
        Ok(())
    }

    /// Return the sessions and all device-only leases after stopping.
    /// On error the caller receives the intact controller for retry.
    #[allow(
        clippy::result_large_err,
        reason = "the heapless owner must retain every lease"
    )]
    pub fn into_protected_sessions(
        self,
    ) -> core::result::Result<[Option<Session<'a, Protected<L>, N>>; S], Self> {
        if matches!(self.state, State::Stopped | State::Attached | State::Gone)
            && self.protected.is_none()
            && self.current.is_none()
        {
            Ok(self.clients)
        } else {
            Err(self)
        }
    }
}
