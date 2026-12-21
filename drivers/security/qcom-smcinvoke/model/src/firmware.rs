//! Root registration, service handles and scripted callbacks.
use hw::BusAddr;
use qtee::{
    ASYNC_VERSION, Arguments, Class, FEATURE_VERSION, Header, Kind, Message, Object, Operation,
    Status, encode_release,
};
use scm::{
    Reply, Request,
    service::{INVOKE, INVOKE_CALLBACK, INVOKE_LEGACY},
};
use sim::Bus;
use std::collections::VecDeque;
/// Reference source for firmware responses or callback parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reference {
    /// A specific wire identifier.
    Id(Object),
    /// An object passed to the direct invocation.
    Input(usize),
    /// An object returned in an earlier callback response.
    Callback(usize, usize),
    /// A newly allocated synthetic service of this class.
    New(u32),
}
/// One callback to the host.
#[derive(Clone, Debug)]
pub struct Callback {
    /// Callback object.
    pub target: Reference,
    /// Method number.
    pub operation: Operation,
    /// Input buffers.
    pub input: Vec<Vec<u8>>,
    /// Output capacities.
    pub output: Vec<u32>,
    /// Object parameters.
    pub objects: Vec<Reference>,
    /// Number of outputs.
    pub returned: usize,
    /// Asynchronously released local references.
    pub releases: Vec<Reference>,
}
impl Callback {
    /// Empty call to a local object.
    pub fn new(target: Reference, operation: Operation) -> Self {
        Self {
            target,
            operation,
            input: Vec::new(),
            output: Vec::new(),
            objects: Vec::new(),
            returned: 0,
            releases: Vec::new(),
        }
    }
    /// Kernel reference management, sleep, yield or mapping request.
    pub fn kernel(operation: Operation) -> Self {
        Self::new(Reference::Id(Object::KERNEL), operation)
    }
    /// Ask for a map of the specified input object.
    pub fn map(index: usize) -> Self {
        Self {
            output: vec![24],
            objects: vec![Reference::Input(index)],
            returned: 1,
            ..Self::kernel(Operation::MAP_REGION)
        }
    }
}
/// Firmware action following a submitted direct request or callback reply.
#[derive(Clone, Debug)]
pub enum Step {
    /// Normal registration, open, retain, release or feature query.
    Automatic,
    /// Invoke a kernel endpoint and await its response.
    Callback(Callback),
    /// Hand off to a simulated QSEE listener.
    Listener {
        /// Listener temporarily blocked.
        blocked: bool,
        /// Session or discriminator.
        context: u32,
        /// Listener number.
        id: u32,
    },
    /// Finish with a service result, payloads and optional releases.
    Finish {
        /// Operation status.
        status: Status,
        /// Returned buffers.
        values: Vec<Vec<u8>>,
        /// Returned objects.
        objects: Vec<Reference>,
        /// Released local references.
        releases: Vec<Reference>,
    },
}
impl Step {
    /// Empty operation response.
    pub const fn result(status: Status) -> Self {
        Self::Finish {
            status,
            values: Vec::new(),
            objects: Vec::new(),
            releases: Vec::new(),
        }
    }
    /// Successful command returning only asynchronous releases.
    pub fn release(releases: Vec<Reference>) -> Self {
        Self::Finish {
            status: Status::OK,
            values: Vec::new(),
            objects: Vec::new(),
            releases,
        }
    }
}
/// Direct invocation observed at the secure boundary.
#[derive(Debug, Clone)]
pub struct Command {
    /// Operation, target and count fields.
    pub header: Header,
    /// Published input data.
    pub values: Vec<Vec<u8>>,
    /// Published references.
    pub objects: Vec<Object>,
}
/// Host callback reply.
#[derive(Debug, Clone)]
pub struct Answer {
    /// Host callback status.
    pub status: Status,
    /// Returned payloads.
    pub values: Vec<Vec<u8>>,
    /// Returned object identifiers.
    pub objects: Vec<Object>,
}
#[derive(Clone, Copy)]
struct Area {
    base: BusAddr,
    len: usize,
}
impl Area {
    fn at(args: &[u64]) -> Self {
        let base = BusAddr(args[0]);
        let len = usize::try_from(args[1]).unwrap();
        assert!(base.is_aligned(4096) && len > 0 && len.is_multiple_of(4096));
        Self { base, len }
    }
    fn read(self, bus: &Bus) -> Vec<u8> {
        let mut bytes = vec![0; self.len];
        bus.read(self.base, &mut bytes);
        bytes
    }
}
struct Active {
    input: Area,
    output: Area,
    direct: Message,
    callback: Option<Message>,
    listener: bool,
}
#[derive(Clone, Copy)]
struct Service {
    id: Object,
    uid: u32,
    refs: u32,
}
/// Synthetic secure object service including accepted direct commands.
pub struct Firmware {
    /// Ordered script, defaulting to [`Step::Automatic`].
    pub script: VecDeque<Step>,
    /// Direct requests, with data read at submission.
    pub commands: Vec<Command>,
    /// Callback replies.
    pub answers: Vec<Answer>,
    /// Version word returned for a feature query.
    pub version: u32,
    /// Change a metadata word after the next successful direct reply.
    pub corrupt: Option<(usize, u32)>,
    /// Next remote object ID.
    pub next: u32,
    active: Option<Active>,
    env: Option<Object>,
    services: Vec<Service>,
}
impl Default for Firmware {
    fn default() -> Self {
        Self {
            script: VecDeque::new(),
            commands: Vec::new(),
            answers: Vec::new(),
            version: 0x00c0_2007,
            corrupt: None,
            next: 2,
            active: None,
            env: None,
            services: Vec::new(),
        }
    }
}
fn objects(msg: &Message, class: Class) -> Vec<Object> {
    (0..msg.header().counts.count(class))
        .map(|i| msg.object(class, i).unwrap())
        .collect()
}
fn values(msg: &Message, class: Class, bytes: &[u8]) -> Vec<Vec<u8>> {
    (0..msg.header().counts.count(class))
        .map(|i| {
            let b = msg.buffer(class, i).unwrap();
            let start = b.offset as usize;
            bytes[start..start + b.size as usize].to_vec()
        })
        .collect()
}
fn write(msg: &Message, class: Class, values: &[Vec<u8>], bytes: &mut [u8]) {
    msg.encode(bytes).unwrap();
    for (i, v) in values.iter().enumerate() {
        let b = msg.buffer(class, i).unwrap();
        let start = b.offset as usize;
        bytes[start..start + b.size as usize].copy_from_slice(v);
    }
}
impl Firmware {
    /// Whether any trusted objects or suspended transactions remain.
    pub fn idle(&self) -> bool {
        self.env.is_none() && self.services.is_empty() && self.active.is_none()
    }
    fn new_service(&mut self, uid: u32) -> Object {
        let id = Object(self.next);
        self.next += 1;
        self.services.push(Service { id, uid, refs: 1 });
        id
    }
    fn reference(&mut self, r: Reference) -> Object {
        match r {
            Reference::Id(id) => id,
            Reference::Input(i) => self.commands.last().unwrap().objects[i],
            Reference::Callback(i, j) => self.answers[i].objects[j],
            Reference::New(uid) => self.new_service(uid),
        }
    }
    fn resolve(&mut self, list: &[Reference]) -> Vec<Object> {
        list.iter().map(|&r| self.reference(r)).collect()
    }
    fn automatic(&mut self) -> Step {
        let cmd = self.commands.last().unwrap();
        let Header {
            object: id,
            operation: op,
            ..
        } = cmd.header;
        let mut returned = Vec::new();
        let mut payload = Vec::new();
        if id == Object::ROOT {
            assert_eq!(op, Operation::REGISTER);
            assert_eq!(cmd.objects, [Object::NULL]);
            assert!(self.env.is_none());
            self.env = Some(Object(self.next));
            self.next += 1;
            returned.push(Reference::Id(self.env.unwrap()));
        } else if self.env == Some(id) {
            if op == Operation::RELEASE {
                assert_eq!(self.services.len(), 0);
                self.env = None;
            } else {
                assert_eq!(op, Operation::OPEN);
                let uid = u32::from_le_bytes(cmd.values[0].as_slice().try_into().unwrap());
                returned.push(Reference::New(uid));
            }
        } else {
            let i = self
                .services
                .iter()
                .position(|s| s.id == id)
                .expect("live remote reference");
            let service = &mut self.services[i];
            match op {
                Operation::RETAIN => service.refs += 1,
                Operation::RELEASE => {
                    service.refs -= 1;
                    if service.refs == 0 {
                        self.services.remove(i);
                    }
                }
                Operation::VERSION if service.uid == FEATURE_VERSION => {
                    assert_eq!(cmd.values[0].len(), 4);
                    payload.push(self.version.to_le_bytes().to_vec());
                }
                _ => return Step::result(Status::INVALID),
            }
        }
        Step::Finish {
            status: Status::OK,
            values: payload,
            objects: returned,
            releases: Vec::new(),
        }
    }
    fn advance(&mut self, bus: &mut Bus, mut active: Active) -> Reply {
        let mut outbound = vec![0; active.output.len];
        let action = match self.script.pop_front().unwrap_or(Step::Automatic) {
            Step::Automatic => self.automatic(),
            other => other,
        };
        let out = active.output;
        let reply = match action {
            Step::Automatic => unreachable!(),
            Step::Callback(cb) => {
                let ib: Vec<_> = cb
                    .input
                    .iter()
                    .map(|b| u32::try_from(b.len()).unwrap())
                    .collect();
                let ids = self.resolve(&cb.objects);
                let msg = Message::plan(
                    Kind::Callback,
                    self.reference(cb.target),
                    cb.operation,
                    Arguments {
                        input: &ib,
                        output: &cb.output,
                        objects: &ids,
                        returned: cb.returned,
                    },
                )
                .unwrap();
                write(&msg, Class::Input, &cb.input, &mut outbound);
                if !cb.releases.is_empty() {
                    encode_release(
                        &mut outbound[msg.used()..],
                        ASYNC_VERSION,
                        &self.resolve(&cb.releases),
                    )
                    .unwrap();
                }
                active.callback = Some(msg);
                self.active = Some(active);
                Reply([3, 0, 0])
            }
            Step::Listener {
                blocked,
                context,
                id,
            } => {
                active.listener = true;
                self.active = Some(active);
                Reply([
                    if blocked { 2 } else { 1 },
                    u64::from(context),
                    u64::from(id),
                ])
            }
            Step::Finish {
                status,
                values,
                objects,
                releases,
            } => {
                if status.success() {
                    let lengths: Vec<_> = values
                        .iter()
                        .map(|b| u32::try_from(b.len()).unwrap())
                        .collect();
                    let ids = self.resolve(&objects);
                    let mut bytes = active.input.read(bus);
                    active.direct.answer(&lengths, &ids).unwrap();
                    write(&active.direct, Class::Output, &values, &mut bytes);
                    if let Some((word, v)) = self.corrupt.take() {
                        bytes[4 * word..4 * word + 4].copy_from_slice(&v.to_le_bytes());
                    }
                    bus.write(active.input.base, &bytes);
                }
                if !releases.is_empty() {
                    encode_release(&mut outbound, ASYNC_VERSION, &self.resolve(&releases)).unwrap();
                }
                Reply([0, u64::from(status.0.cast_unsigned()), 0])
            }
        };
        bus.write(out.base, &outbound);
        reply
    }
    /// Finish a pending listener request and continue its original call.
    pub fn listener_done(&mut self, bus: &mut Bus) -> Reply {
        let mut a = self.active.take().unwrap();
        assert!(a.listener);
        a.listener = false;
        self.advance(bus, a)
    }
    /// Respond through a real SCM adapter, leaving unrelated commands
    /// to other secure-service models.
    pub fn reply(&mut self, bus: &mut Bus, r: &Request) -> Option<Reply> {
        let args = r.words();
        let active = match r.command {
            INVOKE | INVOKE_LEGACY => {
                assert!(self.active.is_none());
                assert_eq!(r.arginfo(), 0x224);
                let input = Area::at(args);
                let output = Area::at(&args[2..]);
                assert!(
                    input.base.0 + input.len as u64 <= output.base.0
                        || output.base.0 + output.len as u64 <= input.base.0
                );
                let bytes = input.read(bus);
                let direct = Message::read(Kind::Direct, &bytes[..]).unwrap();
                assert_eq!(direct.used().next_multiple_of(4096), input.len);
                self.commands.push(Command {
                    header: direct.header(),
                    values: values(&direct, Class::Input, &bytes),
                    objects: objects(&direct, Class::Object),
                });
                Active {
                    input,
                    output,
                    direct,
                    callback: None,
                    listener: false,
                }
            }
            INVOKE_CALLBACK => {
                assert_eq!(r.arginfo(), 0x22);
                let mut a = self.active.take().expect("suspended invocation");
                let expected = a.callback.take().unwrap();
                assert_eq!(Area::at(args).base, a.output.base);
                assert_eq!(Area::at(args).len, a.output.len);
                let bytes = a.output.read(bus);
                let msg = expected.read_reply(&bytes[..]).unwrap();
                self.answers.push(Answer {
                    status: msg.status(),
                    values: values(&msg, Class::Output, &bytes),
                    objects: objects(&msg, Class::Returned),
                });
                a
            }
            _ => return None,
        };
        Some(self.advance(bus, active))
    }
}
