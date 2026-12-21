//! UCI work, retained credits and direct inter-IP fence references.
//! linux: gxp-uci.c, gxp-vd.c, gxp-iif.c and gxp.h.
use crate::{
    CREDITS, Client, Controller, Error, Fault, Invalid, Result, State, Unsupported,
    error::{fence, queue},
};
use gcip::{
    extra::{self, Additional, Intermediate},
    uci::{self, Power},
};
use gcip_mailbox::{Event, Ticket};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, Segment};
use iif::{Failure, Fence, Ip, Manager, Submission};

const INPUTS: usize = extra::INPUTS + extra::INTERMEDIATE;
const OUTPUTS: usize = extra::OUTPUTS + extra::INTERMEDIATE;
const REFERENCES: usize = INPUTS + OUTPUTS;

/// A runtime work request. Only credentialed runtime code can supply
/// opaque payloads. Nested addresses in runtime-private bytes remain the
/// caller's responsibility and are bounded by the isolated client domain.
#[derive(Debug, Clone, Copy)]
pub struct Work<'a> {
    command: uci::Command,
    descriptor: Option<(Segment, u8)>,
    /// Supplementary execution timeout in milliseconds.
    pub timeout_ms: u32,
    /// Runtime-private supplementary bytes.
    pub runtime: &'a [u8],
}
impl<'a> Work<'a> {
    /// Command descriptor already mapped with the client's data grants.
    pub fn core(data: Segment, cores: u8, power: Power) -> Result<Self> {
        let command = uci::Command::core(data, cores, power).map_err(Invalid::Data)?;
        Ok(Self {
            command,
            descriptor: Some((data, cores)),
            timeout_ms: 0,
            runtime: &[],
        })
    }
    /// Request power votes with a null command.
    pub const fn wakelock(power: Power) -> Self {
        Self {
            command: uci::Command::wakelock(power),
            descriptor: None,
            timeout_ms: 0,
            runtime: &[],
        }
    }
    /// Trusted runtime-defined core command. The runtime must validate
    /// its format and all pointer-bearing fields against the client grant.
    pub const fn opaque(bytes: [u8; uci::OPAQUE]) -> Self {
        Self {
            command: uci::Command {
                kind: uci::Kind::Core,
                opaque: bytes,
            },
            descriptor: None,
            timeout_ms: 0,
            runtime: &[],
        }
    }
    fn extra(self) -> Additional<'a> {
        Additional {
            timeout_ms: self.timeout_ms,
            runtime: self.runtime,
            ..Additional::default()
        }
    }
}

/// Direct dependencies and runtime handle/fence pairs.
#[derive(Debug, Clone, Copy, Default)]
pub struct Dependencies<'a> {
    /// Input fence handles.
    pub inputs: &'a [Fence],
    /// DSP output fence handles.
    pub outputs: &'a [Fence],
    /// Intermediate waits keyed by runtime handle.
    pub mid_inputs: &'a [(u32, Fence)],
    /// Intermediate signals keyed by runtime handle.
    pub mid_outputs: &'a [(u32, Fence)],
}

/// One UCI completion. Fenced commands retain their references until
/// [Controller::finish] observes every device-published output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Generational host identity.
    pub client: Client,
    /// Original work ticket.
    pub ticket: Ticket,
    /// Raw firmware completion, including runtime errors.
    pub response: uci::Response,
    /// The caller must finish the fence references.
    pub fenced: bool,
}
pub(crate) struct Job {
    ticket: Ticket,
    client: Client,
    fences: Option<Submission<REFERENCES>>,
    done: Option<Completion>,
}
impl Job {
    fn new(client: Client, ticket: Ticket, fences: Option<Submission<REFERENCES>>) -> Self {
        Self {
            client,
            ticket,
            fences,
            done: None,
        }
    }
}
struct References {
    inputs: [Fence; INPUTS],
    outputs: [Fence; OUTPUTS],
    ni: usize,
    no: usize,
    waits: [u16; extra::INPUTS],
    signals: [u16; extra::OUTPUTS],
    mid_waits: [Intermediate; extra::INTERMEDIATE],
    mid_signals: [Intermediate; extra::INTERMEDIATE],
}
impl References {
    fn new(d: Dependencies<'_>) -> Result<Self> {
        if d.inputs.len() > extra::INPUTS
            || d.outputs.len() > extra::OUTPUTS
            || d.mid_inputs.len() > extra::INTERMEDIATE
            || d.mid_outputs.len() > extra::INTERMEDIATE
        {
            return Err(Invalid::Capacity.into());
        }
        let seed = d
            .inputs
            .first()
            .or_else(|| d.outputs.first())
            .or_else(|| d.mid_inputs.first().map(|p| &p.1))
            .or_else(|| d.mid_outputs.first().map(|p| &p.1))
            .copied()
            .ok_or(Invalid::Config)?;
        let mut out = Self {
            inputs: [seed; INPUTS],
            outputs: [seed; OUTPUTS],
            ni: d.inputs.len() + d.mid_inputs.len(),
            no: d.outputs.len() + d.mid_outputs.len(),
            waits: [0; extra::INPUTS],
            signals: [0; extra::OUTPUTS],
            mid_waits: [Intermediate::default(); extra::INTERMEDIATE],
            mid_signals: [Intermediate::default(); extra::INTERMEDIATE],
        };
        out.inputs[..d.inputs.len()].copy_from_slice(d.inputs);
        out.outputs[..d.outputs.len()].copy_from_slice(d.outputs);
        for (i, f) in d.inputs.iter().enumerate() {
            out.waits[i] = f.id();
        }
        for (i, f) in d.outputs.iter().enumerate() {
            out.signals[i] = f.id();
        }
        for (i, &(handle, f)) in d.mid_inputs.iter().enumerate() {
            out.inputs[d.inputs.len() + i] = f;
            out.mid_waits[i] = Intermediate { handle, id: f.id() };
        }
        for (i, &(handle, f)) in d.mid_outputs.iter().enumerate() {
            out.outputs[d.outputs.len() + i] = f;
            out.mid_signals[i] = Intermediate { handle, id: f.id() };
        }
        Ok(out)
    }
    fn extra<'a>(&'a self, work: Work<'a>, d: Dependencies<'_>) -> Additional<'a> {
        Additional {
            inputs: &self.waits[..d.inputs.len()],
            outputs: &self.signals[..d.outputs.len()],
            mid_inputs: &self.mid_waits[..d.mid_inputs.len()],
            mid_outputs: &self.mid_signals[..d.mid_outputs.len()],
            ..work.extra()
        }
    }
}
impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize> Controller<M, D, J, C> {
    /// Number of queued commands plus received replies still retaining fences.
    #[inline]
    pub fn outstanding(&self) -> usize {
        self.jobs.iter().flatten().count()
    }
    /// Outstanding requests for one exact client generation.
    #[inline]
    pub fn in_flight(&self, client: Client) -> usize {
        self.jobs
            .iter()
            .flatten()
            .filter(|j| j.client == client)
            .count()
    }
    /// All retained tickets, including failed doorbell publication attempts.
    pub fn tickets(&self) -> impl Iterator<Item = Ticket> + '_ {
        self.jobs.iter().flatten().map(|j| j.ticket)
    }
    fn job(&self, ticket: Ticket) -> Result<usize> {
        self.jobs
            .iter()
            .position(|x| x.as_ref().is_some_and(|j| j.ticket == ticket))
            .ok_or_else(|| Invalid::Client.into())
    }
    fn admit(&self, client: Client, work: Work<'_>) -> Result<usize> {
        self.running()?;
        let slot = self.slot(client)?;
        if self.signals.fatal() & gs_ssmt::stream(client.id()) != 0 {
            return Err(Invalid::Client.into());
        }
        if let Some((data, cores)) = work.descriptor
            && (cores > client.cores() || !slot.lease.allows(data, false))
        {
            return Err(Invalid::Memory.into());
        }
        if self.in_flight(client) >= CREDITS {
            return Err(Invalid::Credit.into());
        }
        self.jobs
            .iter()
            .position(Option::is_none)
            .ok_or_else(|| Invalid::Credit.into())
    }
    fn unpublished(&self) -> Option<Ticket> {
        self.user
            .tickets()
            .find(|t| self.jobs.iter().flatten().all(|j| j.ticket != *t))
    }
    fn failed_submission(&mut self, h: &(impl Diag + ?Sized), e: Error) -> Error {
        match e {
            Error::Invalid(_) => e,
            _ => self.fail(h, e),
        }
    }
    /// Queue an unfenced command. Credits return only after its matching
    /// completion has been consumed.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: Client,
        work: Work<'_>,
    ) -> Result<Ticket> {
        let index = self.admit(c, work)?;
        let extra = (work.timeout_ms != 0 || !work.runtime.is_empty()).then(|| work.extra());
        match self
            .user
            .submit_uci(h, u32::from(c.id()), work.command, extra)
        {
            Ok(ticket) => {
                self.jobs[index] = Some(Job::new(c, ticket, None));
                Ok(ticket)
            }
            Err(e) => {
                if let Some(ticket) = self.unpublished() {
                    self.jobs[index] = Some(Job::new(c, ticket, None));
                }
                Err(self.failed_submission(h, queue(e)))
            }
        }
    }
    fn tables<W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &self,
        manager: &Manager<W, S, N>,
    ) -> Result<()> {
        let tables = self
            .image
            .as_ref()
            .and_then(|i| i.fences)
            .ok_or(Unsupported::Fences)?;
        if manager.tables().mappings() != tables {
            return Err(Invalid::Memory.into());
        }
        Ok(())
    }
    /// Claim all signalers and waiters before publishing work. If the
    /// queue was full, undo the claims. An ambiguous doorbell failure
    /// retains them for explicit quiescence and abort.
    pub fn submit_fenced<H: Barrier + Diag + ?Sized, W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &H,
        manager: &mut Manager<W, S, N>,
        c: Client,
        work: Work<'_>,
        deps: Dependencies<'_>,
    ) -> Result<Ticket> {
        let index = self.admit(c, work)?;
        self.tables(manager)?;
        let refs = References::new(deps)?;
        let extra = refs.extra(work, deps);
        if extra.layout().map_err(Invalid::Data)?.bytes() > self.cfg.user.extra {
            return Err(Invalid::Memory.into());
        }
        let mut batch = manager
            .submit(
                h,
                Ip::Dsp,
                &refs.inputs[..refs.ni],
                &refs.outputs[..refs.no],
            )
            .map_err(fence)?;
        match self
            .user
            .submit_uci(h, u32::from(c.id()), work.command, Some(extra))
        {
            Ok(ticket) => {
                self.jobs[index] = Some(Job::new(c, ticket, Some(batch)));
                Ok(ticket)
            }
            Err(e) => {
                if let Some(ticket) = self.unpublished() {
                    self.jobs[index] = Some(Job::new(c, ticket, Some(batch)));
                } else {
                    manager.withdraw(&mut batch).map_err(fence)?;
                }
                Err(self.failed_submission(h, queue(e)))
            }
        }
    }
    /// Publish one pending wake notification. On queue pressure the
    /// fence manager retains it for the next attempt.
    pub fn unblock<H: Barrier + Diag + ?Sized, W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &H,
        manager: &mut Manager<W, S, N>,
    ) -> Result<bool> {
        self.running()?;
        self.tables(manager)?;
        let Some(delivery) = manager.delivery(Ip::Dsp) else {
            return Ok(false);
        };
        let id = delivery.fence().id();
        let result = if let Some(dedicated) = &mut self.fences {
            dedicated.unblock(h, id)
        } else {
            self.user.unblock(h, id)
        };
        result.map_err(|e| self.failed_submission(h, queue(e)))?;
        manager.delivered(delivery).map_err(fence)?;
        Ok(true)
    }
    fn retire(&mut self, event: Event) -> Result<Completion> {
        let Event::Uci(ticket, response) = event else {
            return Err(Fault::Response.into());
        };
        let index = self.job(ticket).map_err(|_| Fault::Response)?;
        let job = self.jobs[index].as_mut().ok_or(Fault::Response)?;
        let completion = Completion {
            ticket,
            response,
            client: job.client,
            fenced: job.fences.is_some(),
        };
        if completion.fenced {
            job.done = Some(completion);
        } else {
            self.jobs[index] = None;
        }
        Ok(completion)
    }
    /// Receive one response, preserving raw firmware status.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.running()?;
        let pending = self
            .user
            .poll(h)
            .map_err(queue)
            .and_then(|event| event.map(|e| self.retire(e)).transpose());
        pending.map_err(|e| self.fail(h, e))
    }
    /// Bounded wait for one response. A timeout leaves commands and
    /// mappings live and may be retried.
    pub async fn wait<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        self.running()?;
        let result = self
            .user
            .wait(h)
            .await
            .map_err(queue)
            .and_then(|event| self.retire(event));
        match result {
            Ok(_) | Err(Error::Timeout { .. }) => result,
            Err(e) => Err(self.fail(h, e)),
        }
    }
    /// Account for the output signals of a received reply. A racing
    /// signal may require a retry with the same ticket.
    pub fn finish<W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        manager: &mut Manager<W, S, N>,
        ticket: Ticket,
    ) -> Result<Completion> {
        self.tables(manager)?;
        let index = self.job(ticket)?;
        let job = self.jobs[index].as_mut().ok_or(Invalid::Client)?;
        let done = job.done.ok_or(Invalid::Busy)?;
        let batch = job.fences.as_mut().ok_or(Invalid::Client)?;
        manager
            .finish(h, batch, iif::Completion::Device)
            .map_err(fence)?;
        self.jobs[index] = None;
        Ok(done)
    }
    fn halted(&self) -> Result<()> {
        if self.state == State::Quiesced || self.removed_reset {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Withdraw an unfenced job after confirmed halt.
    pub fn discard(&mut self, ticket: Ticket) -> Result<Client> {
        self.halted()?;
        let index = self.job(ticket)?;
        let job = self.jobs[index].as_ref().ok_or(Invalid::Client)?;
        if job.fences.is_some() {
            return Err(Invalid::Busy.into());
        }
        let client = job.client;
        self.jobs[index] = None;
        Ok(client)
    }
    /// Complete outstanding fence references after confirmed halt.
    /// Account for already-observed successful completions first.
    pub fn abort<W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        manager: &mut Manager<W, S, N>,
        ticket: Ticket,
        failure: Failure,
    ) -> Result<Client> {
        self.halted()?;
        self.tables(manager)?;
        let index = self.job(ticket)?;
        let job = self.jobs[index].as_mut().ok_or(Invalid::Client)?;
        let batch = job.fences.as_mut().ok_or(Invalid::Client)?;
        manager
            .finish(h, batch, iif::Completion::Quiesced(failure))
            .map_err(fence)?;
        let client = job.client;
        self.jobs[index] = None;
        Ok(client)
    }
}
