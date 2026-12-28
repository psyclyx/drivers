//! Generic memory allocation, release and size requests.
//!
//! linux: msm_memshare.c handle_alloc_generic_req,
//! handle_free_generic_req and handle_query_size_req.
use crate::{
    Block, Client, Controller, Error, Fault, Owner, Policy, Pool, Result, Wait,
    error::{STATE, STORAGE, endpoint},
};
use hw::{Diag, DmaBuffer, Hal, Sleep, wait::Paced};
use ipc::Datagram;
use qmi::memshare::{self as wire, Allocate, Allocation, Blocks, Capacity, Request, Response};
use qmi::{Builder, Header, Kind, Message, ServiceResult, Status, code};
use scm::Scm;
/// Receive result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// No message.
    Idle,
    /// Invalid header, indication or unrelated response consumed.
    Ignored,
    /// A request or rejection is ready for processing.
    Queued,
}

/// Final disposition of a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Client index, sequence and usable payload.
    Allocated(usize, u32, Block),
    /// Client index whose region was reclaimed.
    Released(usize),
    /// A permanent reservation survived an explicit release.
    Retained(usize),
    /// Client index and configured capacity.
    Capacity(usize, u32),
    /// QMI rejection code.
    Rejected(u16),
}
impl Outcome {
    fn encode(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        match self {
            Self::Allocated(_, sequence, block) => {
                let entries = [block];
                Response::Allocation(Allocation {
                    status: Status::OK,
                    sequence: Some(sequence),
                    blocks: Some(Blocks::new(&entries)?),
                })
                .write(dst, request)
            }
            Self::Released(_) | Self::Retained(_) => Response::Free(Status::OK).write(dst, request),
            Self::Capacity(_, bytes) => Response::Capacity(Capacity {
                status: Status::OK,
                bytes: Some(bytes),
            })
            .write(dst, request),
            Self::Rejected(error) => {
                let mut w = Builder::new(dst, request.response())?;
                w.status(Status::failure(error))?;
                Ok(w.finish()?)
            }
        }
    }
}
#[derive(Clone, Copy)]
enum Operation {
    Grant(usize, Allocate),
    Release(usize),
    Query(usize),
    Reject(u16),
}
#[derive(Clone, Copy)]
pub(crate) struct Exchange<A> {
    peer: A,
    header: Header,
    operation: Operation,
    result: Option<(Outcome, usize)>,
}
fn identify<A: Copy + Eq, D>(
    clients: &[Client<A, D>],
    peer: A,
    request: Request<'_>,
) -> Option<Operation> {
    let mut matched = None;
    for (i, c) in clients.iter().enumerate() {
        let p = c.profile;
        if p.peer != peer {
            continue;
        }
        let op = match request {
            Request::Allocate(a) if a.key == p.key => Operation::Grant(i, a),
            Request::Query(q)
                if q.client == p.key.client && q.processor.is_none_or(|v| v == p.key.processor) =>
            {
                Operation::Query(i)
            }
            Request::Free(r)
                if r.client.is_none_or(|v| v == p.key.client)
                    && r.processor.is_none_or(|v| v == p.key.processor)
                    && r.blocks.len() == 1
                    && c.lease.as_ref().is_some_and(|v| {
                        v.owner == Owner::Remote && r.blocks.get(0) == Some(v.block)
                    }) =>
            {
                Operation::Release(i)
            }
            _ => continue,
        };
        if matched.replace(op).is_some() {
            return None;
        }
    }
    matched
}
fn classify<A: Copy + Eq, D>(clients: &[Client<A, D>], peer: A, raw: &[u8]) -> Option<Exchange<A>> {
    let (header, _) = Header::parse(raw).ok()?;
    if header.kind != Kind::Request {
        return None;
    }
    let operation = if matches!(header.id, wire::ALLOCATE | wire::FREE | wire::QUERY) {
        match Message::parse(raw)
            .ok()
            .and_then(|msg| Request::parse(msg).ok())
        {
            None => Operation::Reject(code::MALFORMED_MSG),
            Some(request) => {
                identify(clients, peer, request).unwrap_or(Operation::Reject(code::INVALID_ID))
            }
        }
    } else {
        Operation::Reject(code::NOT_SUPPORTED)
    };
    Some(Exchange {
        peer,
        header,
        operation,
        result: None,
    })
}
impl<A: Copy + Eq, D: DmaBuffer> Controller<'_, A, D> {
    /// Retire this transport on out-of-band link loss. Retain the pending
    /// identity, leases and uncertain VM transfers. Resolve any monitor
    /// call, disconnect the pending peer and fence each processor with
    /// [Self::before_shutdown] before binding a replacement socket.
    pub fn lost(&mut self) {
        if !self.retired && !matches!(self.state, crate::State::Stopped | crate::State::Attached) {
            self.restarting = 0;
            self.retired = true;
            self.reply.fill(0);
        }
    }
    /// Whether transport recovery is required before serving requests.
    pub const fn retired(&self) -> bool {
        self.retired
    }
    fn verify(&mut self, generation: Option<u64>) -> Result<()> {
        self.check_online()?;
        if self.retired || !self.boot.bind(generation) {
            self.lost();
            return Err(Error::Gone);
        }
        Ok(())
    }
    fn failure(&mut self, e: impl ipc::BusError) -> Error {
        let e = endpoint(e);
        if matches!(e, Error::Gone) {
            self.lost();
        }
        e
    }
    /// Pending peer and request header, including after send backpressure.
    pub fn pending(&self) -> Option<(A, Header)> {
        self.pending.map(|v| (v.peer, v.header))
    }
    /// Try receiving one packet without changing any memory ownership.
    /// The caller may reuse `rx` immediately after this method returns.
    pub fn receive(
        &mut self,
        socket: &mut (impl Datagram<Address = A> + ?Sized),
        rx: &mut [u8],
    ) -> Result<Event> {
        self.check_online()?;
        if self.pending.is_some() {
            return Err(STATE);
        }
        if rx.len() < wire::MAX_REQUEST {
            return Err(STORAGE);
        }
        self.verify(socket.generation())?;
        let Some((peer, n)) = socket.try_recv_from(rx).map_err(|e| self.failure(e))? else {
            return Ok(Event::Idle);
        };
        let raw = rx.get(..n).ok_or(Error::Device(Fault::Length))?;
        self.pending = classify(self.clients, peer, raw);
        Ok(if self.pending.is_some() {
            Event::Queued
        } else {
            Event::Ignored
        })
    }
    /// Wait for one request or an existing pending transaction without
    /// applying a memory change. Useful for a dedicated receive worker.
    pub async fn wait_request(
        &mut self,
        socket: &mut (impl Datagram<Address = A> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rx: &mut [u8],
        bound: hw::Bound,
    ) -> Result<()> {
        self.verify(socket.generation())?;
        let mut wait = Paced::start(h, Wait::Request, bound);
        while self.pending.is_none() && self.receive(socket, rx)? != Event::Queued {
            wait.not_yet_unread().await?;
        }
        wait.ready(Ok(()))
    }
    async fn apply(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
        operation: Operation,
    ) -> Result<Outcome> {
        match operation {
            Operation::Grant(i, a) => {
                if a.bytes == 0 {
                    return Ok(Outcome::Rejected(code::MALFORMED_MSG));
                }
                let block = self.grant(s, pool, h, i, a.bytes).await?;
                self.clients[i].sequence = Some(a.sequence);
                Ok(Outcome::Allocated(i, a.sequence, block))
            }
            Operation::Release(i) => {
                if self.clients[i].profile.policy == Policy::Dynamic {
                    self.reclaim(s, pool, h, i).await?;
                    Ok(Outcome::Released(i))
                } else {
                    Ok(Outcome::Retained(i))
                }
            }
            Operation::Query(i) => {
                let c = &self.clients[i];
                Ok(Outcome::Capacity(i, c.offer.unwrap_or(c.profile.maximum)))
            }
            Operation::Reject(code) => Ok(Outcome::Rejected(code)),
        }
    }
    /// Process the pending command exactly once and retain its encoded
    /// reply. A confirmed SCM rejection becomes a QMI failure. A lost
    /// monitor response instead requires [`Self::resolve`].
    pub async fn answer(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Outcome> {
        self.check_online()?;
        if self.retired {
            return Err(Error::Gone);
        }
        let pending = self.pending.ok_or(STATE)?;
        if let Some((v, _)) = pending.result {
            return Ok(v);
        }
        let result = match self.apply(s, pool, h, pending.operation).await {
            Ok(v) => v,
            Err(Error::Device(Fault::Unavailable)) => Outcome::Rejected(code::NO_MEMORY),
            Err(Error::Device(Fault::Service(_))) => Outcome::Rejected(code::INTERNAL),
            Err(e) => return Err(e),
        };
        let len = result
            .encode(&mut self.reply, pending.header)
            .map_err(|e| Error::Device(Fault::Response(e)))?;
        self.pending.as_mut().ok_or(STATE)?.result = Some((result, len));
        Ok(result)
    }
    /// Publish an already processed reply once. Pending data survives a
    /// blocked sender or endpoint error.
    pub fn try_send(
        &mut self,
        socket: &mut (impl Datagram<Address = A> + ?Sized),
    ) -> Result<Option<Outcome>> {
        self.check_online()?;
        let q = self.pending.ok_or(STATE)?;
        let (result, n) = q.result.ok_or(STATE)?;
        self.verify(socket.generation())?;
        if socket
            .try_send_to(q.peer, &self.reply[..n])
            .map_err(|e| self.failure(e))?
        {
            self.pending = None;
            Ok(Some(result))
        } else {
            Ok(None)
        }
    }
    /// Wait for publication of the processed response.
    pub async fn flush(
        &mut self,
        socket: &mut (impl Datagram<Address = A> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Outcome> {
        let mut wait = Paced::start(h, Wait::Reply, self.cfg.reply);
        loop {
            if let Some(result) = self.try_send(socket)? {
                return wait.ready(Ok(result));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Process one message or finish an interrupted operation. Returns
    /// `None` if no request is pending after the receive attempt.
    pub async fn service(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        socket: &mut (impl Datagram<Address = A> + ?Sized),
        h: &(impl Hal + ?Sized),
        rx: &mut [u8],
    ) -> Result<Option<Outcome>> {
        self.verify(socket.generation())?;
        if self.pending.is_none() && self.receive(socket, rx)? != Event::Queued {
            return Ok(None);
        }
        self.answer(s, pool, h).await?;
        self.flush(socket, h).await.map(Some)
    }
    /// Forget a request only after the specified peer has disconnected
    /// and all old packets have been discarded. Keep existing leases until
    /// restart reconciliation or shutdown, even if a reply was lost.
    pub fn disconnect(&mut self, peer: A) -> Result<()> {
        self.check_online()?;
        if self.pending.is_some_and(|q| q.peer == peer) {
            self.pending = None;
            self.reply.fill(0);
        }
        Ok(())
    }
}
