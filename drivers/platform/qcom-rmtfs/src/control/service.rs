//! One authenticated, ordered remote storage session.
//! Reference: linux-msm/rmtfs rmtfs_open, rmtfs_alloc_buf, rmtfs_iovec,
//! rmtfs_get_dev_error, rmtfs_close.
use super::{Controller, Transfer};
use crate::{
    Completion, Delivery, Error, Fault, Invalid, Job, Operation, Progress, Result, Sector, Slot,
    State, Storage, Wait,
    error::{CALLER, JOB, PACKET, STATE, codec, transport},
};
use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Sleep, lifecycle::enter, wait::Paced};
use ipc::Datagram;
use qmi::{
    Header, Kind, Message,
    rmtfs::{
        self, Direction, Entry, MAX_INDICATION, MAX_REQUEST, MAX_RESPONSE, Request, Response,
        SECTOR, Vector,
    },
};
use qrtr::Address;
const REFUSED: Response = Response::Refused(rmtfs::INTERNAL);
const MALFORMED: Response = Response::Refused(rmtfs::MALFORMED);

impl Transfer {
    fn select(&mut self, e: Entry, offset: usize) {
        self.left = e.count;
        self.sector = e.sector;
        self.offset = offset;
    }
    fn operation(self) -> Operation {
        if self.left == 0 {
            Operation::Sync
        } else if self.direction == Direction::Read {
            Operation::Read(self.sector)
        } else {
            Operation::Write(self.sector)
        }
    }
    fn needs_sync(self) -> bool {
        self.direction == Direction::Write || self.force
    }
}

impl<'names, D: DmaBuffer, S: DmaBuffer> Controller<'_, 'names, D, S> {
    /// Fence a withdrawn service. Retain an outstanding storage job for
    /// exactly-once completion. Stop accessing the shared payload and
    /// discard the rest of the vector. If [Self::state] remains
    /// [State::Work] after completing any pending job, issue only the
    /// required storage sync with [Self::begin] and [Self::complete].
    /// Once the remote is quiescent, [Self::disconnect] clears the grant
    /// contents, caller IDs, cached reply and transport identity.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        if self.retired || !matches!(self.state, State::Ready | State::Work | State::Reply) {
            return;
        }
        self.retired = true;
        if let Some(t) = &mut self.transfer {
            t.left = 0;
            if self.job.is_none() && !t.needs_sync() {
                self.respond(h, REFUSED);
            }
        }
    }
    /// True until the retired transport is explicitly disconnected or
    /// the grant has been returned and all callers released.
    pub const fn retired(&self) -> bool {
        self.retired
    }
    fn verify(&mut self, h: &(impl Diag + ?Sized), generation: Option<u64>) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Work | State::Reply) {
            return Err(STATE);
        }
        if self.retired || !self.boot.bind(generation) {
            self.lost(h);
            return Err(Error::Gone);
        }
        Ok(())
    }
    fn failure(&mut self, h: &(impl Diag + ?Sized), e: impl ipc::BusError) -> Error {
        let e = transport(e);
        if matches!(e, Error::Gone) {
            self.lost(h);
        }
        e
    }
    fn respond(&mut self, h: &(impl Diag + ?Sized), reply: Response) {
        self.reply = Some(reply);
        self.transfer = None;
        enter(h, &mut self.state, State::Reply);
    }
    fn caller(&mut self, id: u32) -> Option<&mut Slot<'names>> {
        self.slots.get_mut(id as usize).filter(|s| s.opened)
    }
    fn visible(&self, id: u32) -> Option<u32> {
        let s = self.slot(id)?;
        if self.cfg.require_allocation {
            s.bytes
        } else {
            Some(self.window().region().size as u32)
        }
    }
    fn open(&mut self, name: &[u8]) -> Response {
        let Some((id, s)) = self
            .slots
            .iter_mut()
            .enumerate()
            .find(|(_, s)| s.name == name)
        else {
            return REFUSED;
        };
        s.opened = true;
        Response::Opened(id as u32)
    }
    fn allocate(&mut self, id: u32, bytes: u32) -> Response {
        let region = self.window().region();
        let Some(slot) = self.caller(id) else {
            return REFUSED;
        };
        if bytes == 0 || u64::from(bytes) > region.size {
            return REFUSED;
        }
        slot.bytes = Some(bytes);
        Response::Buffer(region.base)
    }
    fn transfer(
        &self,
        id: u32,
        direction: Direction,
        entries: Vector<'_>,
        force: bool,
    ) -> Option<Transfer> {
        let slot = self.slot(id)?;
        if !slot.permits(direction) {
            return None;
        }
        let window = self.window();
        let visible = self.visible(id)?;
        // Reject any invalid extent before even the first backing operation.
        if !entries.iter().all(|e| slot.check(window, visible, e)) {
            return None;
        }
        let mut t = Transfer {
            caller: id,
            direction,
            force,
            vectors: entries.len(),
            index: 0,
            left: 0,
            offset: 0,
            sector: 0,
            failure: 0,
        };
        if let Some(first) = entries.get(0) {
            t.select(first, window.locate(first, visible)?);
        }
        Some(t)
    }
    fn dispatch(&mut self, h: &(impl Diag + ?Sized), request: Request<'_>) {
        let reply = match request {
            Request::Open(name) => self.open(name),
            Request::Close(id) => {
                if let Some(s) = self.caller(id) {
                    s.close();
                    Response::Done
                } else {
                    REFUSED
                }
            }
            Request::DeviceError(id) => self
                .caller(id)
                .map_or(REFUSED, |s| Response::Device(s.error)),
            Request::Allocate { caller, bytes } => self.allocate(caller, bytes),
            Request::Transfer {
                caller,
                direction,
                entries,
                force,
            } => {
                if let Some(t) = self.transfer(caller, direction, entries, force) {
                    if t.left != 0 || t.needs_sync() {
                        self.transfer = Some(t);
                        enter(h, &mut self.state, State::Work);
                        return;
                    }
                    Response::Done
                } else {
                    REFUSED
                }
            }
        };
        self.respond(h, reply);
    }

    /// Consume one request if available. A recognized peer always gets a
    /// response for a request header with a malformed payload. The incoming
    /// packet and the last accepted transaction use independent buffers.
    pub fn accept(
        &mut self,
        socket: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Diag + ?Sized),
        rx: &mut [u8],
    ) -> Result<bool> {
        if self.state != State::Ready {
            return Err(STATE);
        }
        if rx.len() < MAX_REQUEST {
            return Err(PACKET);
        }
        self.verify(h, socket.generation())?;
        let Some((peer, n)) = socket.try_recv_from(rx).map_err(|e| self.failure(h, e))? else {
            return Ok(false);
        };
        if peer != self.cfg.peer {
            return Err(Error::Invalid(Invalid::Peer));
        }
        let bytes = rx.get(..n).ok_or(Error::Device(Fault::Length))?;
        let (header, _) = Header::parse(bytes).map_err(|_| Error::Invalid(Invalid::Message))?;
        if header.kind != Kind::Request {
            return Err(Error::Invalid(Invalid::Message));
        }
        if self.header == Some(header) && self.packet[..self.len] == *bytes {
            self.replay = true;
            enter(h, &mut self.state, State::Reply);
            return Ok(true);
        }
        self.forget();
        self.header = Some(header);
        if n > self.packet.len() {
            self.respond(h, MALFORMED);
            return Ok(true);
        }
        self.packet[..n].copy_from_slice(bytes);
        self.len = n;
        match Message::parse(bytes)
            .ok()
            .and_then(|m| Request::parse(m).ok())
        {
            Some(request) => self.dispatch(h, request),
            None => self.respond(h, MALFORMED),
        }
        Ok(true)
    }

    /// Wait for one request. Resume an interrupted exchange with
    /// [`Self::service`] once the state changes.
    pub async fn wait_request(
        &mut self,
        socket: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        rx: &mut [u8],
        bound: Bound,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(STATE);
        }
        let mut wait = Paced::start(h, Wait::Request, bound);
        while !self.accept(socket, h, rx)? {
            wait.not_yet_unread().await?;
        }
        wait.ready(Ok(()))
    }

    /// Take exactly one sector job. For a write, `data` receives a
    /// snapshot from the grant. For a read, fill it from the authorized
    /// device before completing. Complete every issued job exactly once.
    pub fn begin(&mut self, h: &(impl Barrier + ?Sized), data: &mut Sector) -> Result<Job> {
        if self.state != State::Work || self.job.is_some() {
            return Err(STATE);
        }
        let t = self.transfer.ok_or(STATE)?;
        let job = Job {
            caller: t.caller,
            operation: t.operation(),
            transaction: self.header.ok_or(STATE)?.transaction,
            force: t.force,
            ticket: self.next,
        };
        self.next = self.next.wrapping_add(1);
        if matches!(job.operation, Operation::Write(_)) {
            self.memory.read(h, t.offset, data);
        } else {
            data.fill(0);
        }
        self.job = Some(job);
        Ok(job)
    }

    fn next_extent(&self, t: &mut Transfer) -> Result<()> {
        let msg = Message::parse(&self.packet[..self.len]).map_err(|_| STATE)?;
        let Request::Transfer { entries, .. } = Request::parse(msg).map_err(codec)? else {
            return Err(STATE);
        };
        let e = entries.get(t.index).ok_or(STATE)?;
        let offset = self
            .window()
            .locate(e, self.visible(t.caller).ok_or(STATE)?)
            .ok_or(STATE)?;
        t.select(e, offset);
        Ok(())
    }

    /// Record a known backend outcome. For successful reads, publish the
    /// full sector into the validated extent. Return true once a reply can
    /// be sent. A write error still schedules a final backend sync.
    pub fn complete(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        job: Job,
        data: &Sector,
        result: Completion,
    ) -> Result<bool> {
        if self.state != State::Work || self.job != Some(job) {
            return Err(JOB);
        }
        let mut t = self.transfer.ok_or(STATE)?;
        let flush = job.operation == Operation::Sync;
        if let Err(error) = result {
            if t.failure == 0 {
                t.failure = error.get();
            }
            t.left = 0;
        } else if !flush && !self.retired {
            if t.direction == Direction::Read {
                self.memory.write(h, t.offset, data);
            }
            t.left -= 1;
            if t.left != 0 {
                t.offset += SECTOR;
                t.sector += 1;
            } else {
                t.index += 1;
                if t.index < t.vectors {
                    self.next_extent(&mut t)?;
                }
            }
        }
        self.job = None;
        if t.left != 0 || (!flush && t.needs_sync()) {
            self.transfer = Some(t);
            return Ok(false);
        }
        self.caller(t.caller).ok_or(STATE)?.error = t.failure;
        h.fence(Fence::DmaWrite);
        self.respond(
            h,
            if t.failure == 0 && !self.retired {
                Response::Done
            } else {
                REFUSED
            },
        );
        Ok(true)
    }

    async fn send(
        &mut self,
        socket: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        data: &[u8],
    ) -> Result<()> {
        let mut wait = Paced::start(h, Wait::Reply, self.cfg.reply);
        loop {
            self.verify(h, socket.generation())?;
            if socket
                .try_send_to(self.cfg.peer, data)
                .map_err(|e| self.failure(h, e))?
            {
                return wait.ready(Ok(()));
            }
            wait.not_yet_unread().await?;
        }
    }
    /// Publish the pending reply. Backpressure, cancellation or a
    /// transport error leaves the reply ready for a retry.
    pub async fn flush(
        &mut self,
        socket: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Delivery> {
        if self.state != State::Reply {
            return Err(STATE);
        }
        let request = self.header.ok_or(STATE)?;
        let response = self.reply.ok_or(STATE)?;
        let mut bytes = [0; MAX_RESPONSE];
        let n = response.encode(&mut bytes, request).map_err(codec)?;
        self.send(socket, h, &bytes[..n]).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(Delivery {
            request,
            response,
            replayed: self.replay,
        })
    }
    /// Emit a force-sync indication for a nonempty, distinct set of
    /// open caller IDs. The peer submits ordinary storage requests.
    pub async fn force_sync(
        &mut self,
        socket: &mut (impl Datagram<Address = Address> + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        callers: &[u32],
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(STATE);
        }
        if callers.is_empty()
            || callers.len() > usize::from(rmtfs::MAX_SYNC)
            || callers.iter().enumerate().any(|(i, &id)| {
                callers[..i].contains(&id) || !self.slot(id).is_some_and(Slot::opened)
            })
        {
            return Err(CALLER);
        }
        let mut bytes = [0; MAX_INDICATION];
        let tx = self.indications.indication(rmtfs::FORCE_SYNC).transaction;
        let n = rmtfs::force_sync(&mut bytes, tx, callers).map_err(codec)?;
        self.send(socket, h, &bytes[..n]).await
    }
    /// Accept a packet if idle, execute at most one storage job, and send
    /// a response when complete. On cancellation, check [`Self::pending`]
    /// before continuing. If a job is outstanding, supply its confirmed
    /// result with [`Self::complete`].
    pub async fn service(
        &mut self,
        socket: &mut (impl Datagram<Address = Address> + ?Sized),
        storage: &mut (impl Storage + ?Sized),
        h: &(impl Hal + ?Sized),
        rx: &mut [u8],
        data: &mut Sector,
    ) -> Result<Progress> {
        self.verify(h, socket.generation())?;
        if self.state == State::Ready && !self.accept(socket, h, rx)? {
            return Ok(Progress::Idle);
        }
        if self.state == State::Work {
            let job = self.begin(h, data)?;
            let result = storage.perform(h, job, data).await;
            let live = self.verify(h, socket.generation());
            let ready = self.complete(h, job, data, result)?;
            data.fill(0);
            live?;
            if !ready {
                return Ok(Progress::More);
            }
        }
        Ok(Progress::Replied(self.flush(socket, h).await?))
    }
}
