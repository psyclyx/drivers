//! Standard VII packet and host-fence lifetimes.
//!
//! linux: edgetpu-device-group.c edgetpu_device_group_send_vii_command,
//! edgetpu-ikv.c edgetpu_ikv_send_cmd. Rio has no LiteBuf or dedicated
//! IIF mailbox. The host resolves dependencies before publishing the
//! standard packet and signals outputs only after the matching reply.
use crate::{
    CREDITS, Client, Controller, Error, Fault, Invalid, Result, State, Unsupported,
    error::{fence, queue},
    wire,
};
use gcip::vii;
use gcip_mailbox::{Event, Ticket};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio};
use iif::{Failure, Fence, Ip, Kind, Manager, Submission};

/// An already-mapped standard command. The runtime validates private
/// opcode arguments, nested descriptor addresses and DMA flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Work {
    /// Standard VII command, with identity assigned by the owner.
    pub command: vii::Command,
    /// Require write access to the command's top-level buffer.
    pub writable: bool,
}
/// One received reply. Fenced commands retain their references and
/// credit until [Controller::finish] publishes host output signals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Host client generation.
    pub client: Client,
    /// Host identity of this command.
    pub ticket: Ticket,
    /// Raw firmware response.
    pub response: vii::Response,
    /// Host fencing requested.
    pub fenced: bool,
}

pub(crate) struct Job<const F: usize> {
    client: Client,
    ticket: Ticket,
    done: Option<Completion>,
    batch: Option<Submission<F>>,
}

fn ready<W: DmaBuffer, S: DmaBuffer, const N: usize>(
    h: &(impl Barrier + ?Sized),
    manager: &mut Manager<W, S, N>,
    inputs: &[Fence],
    outputs: &[Fence],
) -> Result<()> {
    if inputs.len() > vii::FENCES
        || outputs.len() > vii::FENCES
        || inputs.is_empty() && outputs.is_empty()
    {
        return Err(Invalid::Capacity.into());
    }
    manager.validate(Ip::Host, inputs, outputs).map_err(fence)?;
    for &f in inputs.iter().chain(outputs) {
        if manager.state(f).map_err(fence)?.definition.kind != Kind::Single {
            return Err(Unsupported::Fence.into());
        }
    }
    let mut waiting = false;
    for &f in inputs {
        let sample = manager.refresh(h, f).map_err(fence)?;
        if let Some(error) = sample.error {
            return Err(Invalid::Dependency(error).into());
        }
        waiting |= !sample.ready(0);
    }
    if waiting {
        return Err(Invalid::Waiting.into());
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    /// Total jobs, including replies awaiting host output signalling.
    #[inline]
    pub fn outstanding(&self) -> usize {
        self.jobs.iter().flatten().count()
    }
    /// Jobs associated with one client generation.
    #[inline]
    pub fn in_flight(&self, c: Client) -> usize {
        self.jobs.iter().flatten().filter(|j| j.client == c).count()
    }
    /// Retained tickets, including uncertain command publication.
    pub fn tickets(&self) -> impl Iterator<Item = Ticket> + '_ {
        self.jobs.iter().flatten().map(|j| j.ticket)
    }
    fn job(&self, t: Ticket) -> Result<usize> {
        self.jobs
            .iter()
            .position(|j| j.as_ref().is_some_and(|v| v.ticket == t))
            .ok_or_else(|| Invalid::Client.into())
    }
    fn admit(&self, c: Client, work: Work) -> Result<usize> {
        self.available(c)?;
        if work.command.clusters & !wire::CLUSTERS != 0 {
            return Err(Invalid::Config.into());
        }
        if let Some(segment) = work.command.buffers
            && !self.slot(c)?.lease.allows(segment, work.writable)
        {
            return Err(Invalid::Memory.into());
        }
        if self.in_flight(c) >= CREDITS {
            return Err(Invalid::Credit.into());
        }
        self.jobs
            .iter()
            .position(Option::is_none)
            .ok_or_else(|| Invalid::Credit.into())
    }
    fn publish<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        index: usize,
        c: Client,
        work: Work,
        batch: &mut Option<Submission<F>>,
    ) -> Result<Ticket> {
        let result = self
            .user
            .submit_vii(h, u32::from(c.pasid()), work.command)
            .map_err(queue);
        // A readback error may leave a submitted entry in the ring.
        // Keep its exact resources until a confirmed processor reset.
        let ticket = match result {
            Ok(t) => Some(t),
            Err(_) => self
                .user
                .tickets()
                .find(|t| self.jobs.iter().flatten().all(|j| j.ticket != *t)),
        };
        if let Some(t) = ticket {
            self.jobs[index] = Some(Job {
                client: c,
                ticket: t,
                done: None,
                batch: batch.take(),
            });
        }
        match result {
            Ok(_) | Err(Error::Invalid(_)) => result,
            Err(e) => Err(self.fail(h, e)),
        }
    }
    /// Submit a command with no host dependencies.
    #[inline]
    pub fn submit<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: Client,
        work: Work,
    ) -> Result<Ticket> {
        let index = self.admit(c, work)?;
        self.publish(h, index, c, work, &mut None)
    }
    /// Submit with single-shot coherent input and host-output fences.
    /// Return [Invalid::Waiting] before claiming any output or queue
    /// entry if an input remains pending. Retry after the host observes
    /// the dependency signal. Failed dependencies are never published.
    pub fn submit_fenced<H: Barrier + Diag + ?Sized, W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &H,
        manager: &mut Manager<W, S, N>,
        c: Client,
        work: Work,
        inputs: &[Fence],
        outputs: &[Fence],
    ) -> Result<Ticket> {
        let index = self.admit(c, work)?;
        if inputs.len() > F || outputs.len() > F - inputs.len() {
            return Err(Invalid::Capacity.into());
        }
        ready(h, manager, inputs, outputs)?;
        let mut batch = Some(
            manager
                .submit(h, Ip::Host, inputs, outputs)
                .map_err(fence)?,
        );
        let result = self.publish(h, index, c, work, &mut batch);
        if let Some(mut claim) = batch {
            manager.withdraw(&mut claim).map_err(fence)?;
        }
        result
    }
    fn retire(&mut self, event: Event) -> Result<Completion> {
        let Event::Vii(ticket, response) = event else {
            return Err(Fault::Response.into());
        };
        let index = self.job(ticket).map_err(|_| Fault::Response)?;
        let job = self.jobs[index].as_mut().ok_or(Fault::Response)?;
        let completion = Completion {
            client: job.client,
            ticket,
            response,
            fenced: job.batch.is_some(),
        };
        if completion.fenced {
            job.done = Some(completion);
        } else {
            self.jobs[index] = None;
        }
        Ok(completion)
    }
    /// Consume one available reply, polling through coalesced interrupts.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Completion>> {
        self.running()?;
        self.user
            .poll(h)
            .map_err(queue)
            .and_then(|v| v.map(|e| self.retire(e)).transpose())
            .map_err(|e| self.fail(h, e))
    }
    /// Wait for one reply. A timeout preserves the ticket for a late
    /// response or quiescent recovery.
    pub async fn wait<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Completion> {
        self.running()?;
        let result = self
            .user
            .wait(h)
            .await
            .map_err(queue)
            .and_then(|v| self.retire(v));
        match result {
            Ok(_) | Err(Error::Timeout { .. }) => result,
            Err(e) => Err(self.fail(h, e)),
        }
    }
    /// Release an acknowledged host-fenced command. Firmware status zero
    /// signals success. The raw completion preserves private error codes.
    pub fn finish<W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        manager: &mut Manager<W, S, N>,
        ticket: Ticket,
    ) -> Result<Completion> {
        let index = self.job(ticket)?;
        let job = self.jobs[index].as_mut().ok_or(Invalid::Client)?;
        let done = job.done.ok_or(Invalid::Busy)?;
        let batch = job.batch.as_mut().ok_or(Invalid::Client)?;
        let failure = (done.response.code != 0).then_some(Failure::Unknown);
        manager
            .finish(h, batch, iif::Completion::Host(failure))
            .map_err(fence)?;
        self.jobs[index] = None;
        Ok(done)
    }
    pub(crate) fn halted(&self) -> Result<()> {
        if self.state == State::Quiesced || self.removed_reset {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    /// Discard an unfenced command after the CPU has halted.
    pub fn discard(&mut self, ticket: Ticket) -> Result<Client> {
        self.halted()?;
        let index = self.job(ticket)?;
        let job = self.jobs[index].as_ref().ok_or(Invalid::Client)?;
        if job.batch.is_some() {
            return Err(Invalid::Busy.into());
        }
        let c = job.client;
        self.jobs[index] = None;
        Ok(c)
    }
    /// Publish an error for a fenced command after confirmed halt.
    /// Use [Self::finish] for already received replies.
    pub fn abort<W: DmaBuffer, S: DmaBuffer, const N: usize>(
        &mut self,
        h: &(impl Barrier + ?Sized),
        manager: &mut Manager<W, S, N>,
        ticket: Ticket,
        failure: Failure,
    ) -> Result<Client> {
        self.halted()?;
        let index = self.job(ticket)?;
        let job = self.jobs[index].as_mut().ok_or(Invalid::Client)?;
        if job.done.is_some() {
            return Err(Invalid::Busy.into());
        }
        let batch = job.batch.as_mut().ok_or(Invalid::Client)?;
        manager
            .finish(h, batch, iif::Completion::Quiesced(failure))
            .map_err(fence)?;
        let c = job.client;
        self.jobs[index] = None;
        Ok(c)
    }
}
