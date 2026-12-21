//! Direct invocation and callback sequencing. linux:
//! prepare_send_scm_msg, qcomtee_object_do_invoke_internal.
use crate::{
    Binding, Config, Error, Fault, Handle, Invalid, Listener, Received, References, Result, Slot,
    error::{self, HANDLE, POLICY, REFERENCE, SIZE, STATE, TABLE, input, message},
    registry::{Objects, Table},
    wire::{self, Messages, Tx},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Instant, lifecycle::enter, wait::delay};
use qtee::{
    Arguments, Class, Counts, FEATURE_VERSION, Kind, MAX_PER_KIND, Mapping, Message, Object,
    Operation, Response, Role, Status, Version,
};
use scm::{Reply, Scm, qtee::Service};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Dedicated memory available without a kernel environment.
    Attached,
    /// Kernel client environment active.
    Running,
    /// Direct invocation or callback response ready to submit.
    Prepared,
    /// Monitor request in flight or outcome unknown.
    Pending,
    /// Kernel callback awaiting a reply.
    Callback,
    /// Invocation blocked on a QSEE listener.
    Listener,
    /// Environment and all kernel registrations released.
    Stopped,
    /// Untrusted or inconsistent result requires secure reset.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Prepared => Configured,
        Pending => Handoff,
        Callback => Handoff,
        Listener => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Caller arguments for a policy-approved method. Output object count
/// and authority derive from the configured method signature.
#[derive(Clone, Copy, Debug, Default)]
pub struct Call<'a> {
    /// Input buffers in declaration order.
    pub input: &'a [&'a [u8]],
    /// Output capacities in bytes.
    pub output: &'a [u32],
    /// Input references, with `None` for the null object.
    pub objects: &'a [Option<Handle>],
}
/// Boundary at which a trusted kernel caller regains control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Direct invocation complete, including a service-specific status.
    Complete(Status),
    /// Read inputs with [`Controller::callback_input`] and reply through
    /// [`Controller::answer`] or [`Controller::reject`].
    Callback {
        /// Live local callback object.
        handle: Handle,
        /// Authorized method.
        operation: Operation,
    },
    /// Dispatch the listener through QSEE and supply its final result
    /// through [`Controller::listener_done`].
    Listener(Listener),
    /// Reschedule the kernel thread, then call [`Controller::drive`].
    Yield,
}
#[derive(Clone, Copy)]
pub(super) enum Action<'a> {
    Register,
    Open(u32),
    Invoke(&'a [Received]),
    Retain(Handle),
    Release(Handle),
    Stop,
}
impl Action<'_> {
    pub(super) fn reserve(self) -> usize {
        match self {
            Self::Open(_) => 1,
            Self::Invoke(classes) => classes
                .iter()
                .filter(|r| matches!(r, Received::Remote(_)))
                .count(),
            _ => 0,
        }
    }
    fn prior(self) -> State {
        if matches!(self, Self::Register) {
            State::Attached
        } else {
            State::Running
        }
    }
}
/// One kernel client with an exclusive command area and bounded object table.
#[must_use]
pub struct Controller<'a, D> {
    pub(super) cfg: Config<'a>,
    pub(super) data: Messages<D>,
    pub(super) table: Table<'a>,
    pub(super) env: Object,
    pub(super) state: State,
    pub(super) action: Option<Action<'a>>,
    pub(super) tx: Tx,
    pub(super) event: Option<Event>,
    pub(super) objects: Objects,
    pub(super) wake: Option<Instant>,
    rounds: u16,
}
impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Attach a registered contiguous communication buffer and an empty
    /// slot table. Does not make a monitor call or touch DMA contents.
    pub fn new(mem: D, slots: &'a mut [Slot], cfg: Config<'a>) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            data: Messages::new(mem, cfg.split)?,
            table: Table::new(slots)?,
            env: Object::NULL,
            state: State::Attached,
            action: None,
            tx: Tx::Direct,
            event: None,
            objects: [None; MAX_PER_KIND],
            wake: None,
            rounds: 0,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configured signatures and retry budgets.
    pub const fn config(&self) -> Config<'a> {
        self.cfg
    }
    /// Most recent completion or client event, until the next submission.
    pub const fn event(&self) -> Option<Event> {
        self.event
    }
    /// Inventory for kernel resource management. Do not reclaim storage
    /// while a command is pending or the controller has failed.
    pub fn bindings(&self) -> impl Iterator<Item = (Handle, Binding, References)> + '_ {
        self.table.bindings()
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    /// Export a region whose physical mapping and exact access have
    /// already been authorized by the bridge. The caller keeps it pinned
    /// until all secure references and map holds have been released.
    pub fn bind_region(&mut self, mapping: Mapping) -> Result<Handle> {
        self.running()?;
        self.table.region(mapping, self.data.region())
    }
    /// Bind a kernel callback object using a configured server signature.
    pub fn bind(&mut self, server: u16) -> Result<Handle> {
        self.running()?;
        self.cfg.server(server)?;
        self.table.bind(server)
    }
    /// Remove an unreferenced host object.
    pub fn unbind(&mut self, handle: Handle) -> Result<()> {
        self.running()?;
        self.table.unbind(handle)
    }
    fn prepare(
        &mut self,
        h: &(impl Diag + ?Sized),
        target: Object,
        op: Operation,
        args: Call<'_>,
        returned: usize,
        action: Action<'a>,
    ) -> Result<()> {
        if self.table.available() < action.reserve() {
            return Err(TABLE);
        }
        let lengths = wire::lengths(args.input)?;
        let ids = self.table.outgoing(args.objects)?;
        let msg = Message::plan(
            Kind::Direct,
            target,
            op,
            Arguments {
                input: &lengths[..args.input.len()],
                output: args.output,
                objects: &ids[..args.objects.len()],
                returned,
            },
        )
        .map_err(input)?;
        self.data.prepare(msg, args.input)?;
        self.table.lend(args.objects)?;
        self.event = None;
        self.objects.fill(None);
        self.action = Some(action);
        self.rounds = 0;
        self.tx = Tx::Direct;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Request a trusted kernel client environment. The root operation
    /// and its null kernel credential input follow qcomtee_object_get_client_env.
    pub async fn start(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Event> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.prepare(
            h,
            Object::ROOT,
            Operation::REGISTER,
            Call {
                objects: &[None],
                ..Call::default()
            },
            1,
            Action::Register,
        )?;
        self.drive(s, h).await
    }
    /// Open a permitted service. On success [`Self::object`] at index
    /// zero yields the service capability.
    pub async fn open(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        uid: u32,
    ) -> Result<Event> {
        self.running()?;
        self.cfg.service(uid)?;
        self.prepare(
            h,
            self.env,
            Operation::OPEN,
            Call {
                input: &[&uid.to_le_bytes()],
                ..Call::default()
            },
            1,
            Action::Open(uid),
        )?;
        self.drive(s, h).await
    }
    /// Invoke a configured operation on a live secure handle. The
    /// response stays accessible until the next prepared operation.
    pub async fn invoke(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        handle: Handle,
        op: Operation,
        args: Call<'_>,
    ) -> Result<Event> {
        self.running()?;
        let (id, uid, _) = self.table.remote(handle)?;
        let method = self
            .cfg
            .service(uid)?
            .methods
            .iter()
            .find(|m| m.operation == op)
            .ok_or(POLICY)?;
        let n = method.received.len();
        let counts = Counts::new(args.input.len(), args.output.len(), args.objects.len(), n)
            .map_err(input)?;
        if counts != method.counts {
            return Err(POLICY);
        }
        self.prepare(h, id, op, args, n, Action::Invoke(method.received))?;
        self.drive(s, h).await
    }
    /// Issue the standard feature-version query on an opened version
    /// object. Read the successful response with [`Self::version`].
    pub async fn feature(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        handle: Handle,
        id: u32,
    ) -> Result<Event> {
        if self.table.remote(handle)?.1 != FEATURE_VERSION {
            return Err(HANDLE);
        }
        self.invoke(
            s,
            h,
            handle,
            Operation::VERSION,
            Call {
                input: &[&id.to_le_bytes()],
                output: &[4],
                objects: &[],
            },
        )
        .await
    }
    /// Read one complete feature-version response.
    pub fn version(&self) -> Result<Version> {
        self.successful()?;
        let h = self.data.direct()?.header();
        if h.operation != Operation::VERSION
            || h.counts != Counts::packed(0x11)
            || !self.table.service(h.object, FEATURE_VERSION)
        {
            return Err(STATE);
        }
        let mut bytes = [0; 4];
        if self.output(0, &mut bytes)? != 4 {
            return Err(SIZE);
        }
        Ok(Version(u32::from_le_bytes(bytes)))
    }
    /// Acquire an extra trusted-world reference.
    pub async fn retain(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        handle: Handle,
    ) -> Result<Event> {
        self.running()?;
        let (id, _, refs) = self.table.remote(handle)?;
        if refs.object == u32::MAX {
            return Err(HANDLE);
        }
        self.prepare(
            h,
            id,
            Operation::RETAIN,
            Call::default(),
            0,
            Action::Retain(handle),
        )?;
        self.drive(s, h).await
    }
    /// Return one remote reference. Only a successful reply changes the
    /// registry. The last release invalidates every copy of the handle.
    pub async fn release(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        handle: Handle,
    ) -> Result<Event> {
        self.running()?;
        let id = self.table.remote(handle)?.0;
        self.prepare(
            h,
            id,
            Operation::RELEASE,
            Call::default(),
            0,
            Action::Release(handle),
        )?;
        self.drive(s, h).await
    }
    /// Close the environment after returning every secure reference and
    /// unbinding every kernel object.
    pub async fn stop(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Event> {
        self.running()?;
        if self.table.bindings().next().is_some() {
            return Err(Error::Invalid(Invalid::Active));
        }
        self.prepare(
            h,
            self.env,
            Operation::RELEASE,
            Call::default(),
            0,
            Action::Stop,
        )?;
        self.drive(s, h).await
    }
    fn successful(&self) -> Result<()> {
        if self.event == Some(Event::Complete(Status::OK)) && self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    /// Actual byte count of one direct output.
    pub fn output_size(&self, index: usize) -> Result<usize> {
        self.successful()?;
        Ok(self
            .data
            .direct()?
            .buffer(Class::Output, index)
            .map_err(input)?
            .size as usize)
    }
    /// Copy one checked output without exposing other payloads.
    pub fn output(&self, index: usize, dst: &mut [u8]) -> Result<usize> {
        self.successful()?;
        self.data.read(Class::Output, index, dst)
    }
    /// Return a capability produced by the last successful call. The
    /// environment itself is private. `None` denotes a null reference.
    pub fn object(&self, index: usize) -> Result<Option<Handle>> {
        self.successful()?;
        self.data
            .direct()?
            .header()
            .counts
            .index(Class::Returned, index)
            .map_err(input)?;
        Ok(self.objects[index])
    }
    fn acknowledge(&mut self, action: Action<'a>) -> Result<()> {
        self.data.returned()?;
        let msg = self.data.direct()?;
        match action {
            Action::Register => {
                let id = msg.object(Class::Returned, 0).map_err(message)?;
                if id.role() != Role::Remote {
                    return Err(REFERENCE);
                }
                self.env = id;
            }
            Action::Open(uid) => {
                let id = msg.object(Class::Returned, 0).map_err(message)?;
                if id == self.env {
                    return Err(REFERENCE);
                }
                self.objects[0] = Some(self.table.returned(id, uid)?);
            }
            Action::Invoke(classes) => {
                self.objects = self
                    .table
                    .receive(self.env, msg, Class::Returned, classes)?;
            }
            Action::Retain(handle) => self.table.adjust(handle, true)?,
            Action::Release(handle) => self.table.adjust(handle, false)?,
            Action::Stop => self.env = Object::NULL,
        }
        Ok(())
    }
    fn process(&mut self, h: &(impl Hal + ?Sized), reply: Reply) -> Result<()> {
        self.data.acquire(h);
        self.event = None;
        self.objects.fill(None);
        let action = self.action.ok_or(STATE)?;
        let response = Response::parse(reply.0).map_err(message)?;
        if matches!(response, Response::Callback | Response::Listener { .. }) {
            if self.rounds >= self.cfg.rounds {
                return Err(Error::Device(Fault::Rounds));
            }
            self.rounds += 1;
        }
        match response {
            Response::Failed(status) => return Err(Error::Device(Fault::Service(status.0))),
            Response::Listener {
                blocked,
                context,
                listener,
            } => {
                self.event = Some(Event::Listener(Listener {
                    blocked,
                    context,
                    id: listener,
                }));
                enter(h, &mut self.state, State::Listener);
            }
            Response::Callback => {
                self.data.receive(true, |id| self.table.release(id))?;
                self.dispatch(h)?;
            }
            Response::Complete(status) => {
                if status.success() {
                    self.acknowledge(action)?;
                }
                self.data.receive(false, |id| self.table.release(id))?;
                self.action = None;
                let next = if !status.success() {
                    action.prior()
                } else if matches!(action, Action::Stop) {
                    self.data.clear(h);
                    State::Stopped
                } else {
                    State::Running
                };
                self.event = Some(Event::Complete(status));
                enter(h, &mut self.state, next);
            }
        }
        Ok(())
    }
    fn received(&mut self, h: &(impl Hal + ?Sized), reply: Reply) -> Result<Option<Event>> {
        if let Err(e) = self.process(h, reply) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        Ok(self.event)
    }
    /// Submit a prepared invocation, answer or acknowledged yield. A
    /// busy deadline leaves this request prepared. Other transport errors
    /// leave it pending until authoritative resolution.
    pub async fn drive(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<Event> {
        if self.state != State::Prepared {
            return Err(STATE);
        }
        self.event = None;
        loop {
            if let Some(wake) = self.wake {
                delay(h, wake.since(h.now())).await;
                self.wake = None;
            }
            let request = self.data.publish(h, self.tx, self.cfg.legacy)?;
            enter(h, &mut self.state, State::Pending);
            let result = Service::Object
                .call(s, h, request, self.cfg.timeouts.busy)
                .await;
            let reply = match result {
                Ok(r) => r,
                Err(e) => {
                    if matches!(e, scm::Error::Timeout { .. }) {
                        enter(h, &mut self.state, State::Prepared);
                    }
                    return Err(error::monitor(e));
                }
            };
            if let Some(event) = self.received(h, reply)? {
                return Ok(event);
            }
        }
    }
    /// Continue a lost monitor reply after obtaining authoritative
    /// evidence. Use `None` only when the request was never accepted.
    /// A `None` return indicates [`Self::drive`] can continue.
    pub fn resolve(
        &mut self,
        h: &(impl Hal + ?Sized),
        reply: Option<Reply>,
    ) -> Result<Option<Event>> {
        if self.state != State::Pending {
            return Err(STATE);
        }
        if let Some(reply) = reply {
            self.received(h, reply)
        } else {
            enter(h, &mut self.state, State::Prepared);
            Ok(None)
        }
    }
    /// Complete listener handling with the final service registers from
    /// the same trusted QSEE transaction. Further callbacks are allowed.
    pub async fn listener_done(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        reply: Reply,
    ) -> Result<Event> {
        if self.state != State::Listener {
            return Err(STATE);
        }
        if let Some(event) = self.received(h, reply)? {
            return Ok(event);
        }
        self.drive(s, h).await
    }
    /// Discard a direct call known to have been rejected before delivery.
    /// This is never permitted after a callback or listener handoff.
    pub fn cancel(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Prepared || self.tx != Tx::Direct || self.rounds != 0 {
            return Err(STATE);
        }
        let action = self.action.ok_or(STATE)?;
        let msg = self.data.direct()?;
        for i in 0..msg.header().counts.count(Class::Object) {
            let id = msg.object(Class::Object, i).map_err(message)?;
            if id.local() {
                self.table.release(id)?;
            }
        }
        self.action = None;
        self.data.clear(h);
        enter(h, &mut self.state, action.prior());
        Ok(())
    }
    /// Invalidate all capabilities only after a platform-secured reset
    /// destroyed the environment, revoked every client and drained DMA.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        self.table.clear();
        self.objects.fill(None);
        self.action = None;
        self.event = None;
        self.wake = None;
        self.env = Object::NULL;
        h.fence(Fence::Full);
        self.data.clear(h);
        enter(h, &mut self.state, State::Stopped);
    }
    /// Reclaim the registered buffer after stop or confirmed reset.
    pub fn into_buffers(self) -> D {
        self.data.into_buffers()
    }
}
