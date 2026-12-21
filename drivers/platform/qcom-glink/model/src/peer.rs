//! Independent GLINK v1 responder. Messages in the log exclude padding
//! but include command-specific dwords.
use hw::BusAddr;
use qcom_glink::wire::Command;
use sim::Ctx;
use std::collections::{BTreeMap, VecDeque};

/// Message seen by the peer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    /// Operation code.
    pub command: Command,
    /// Version or sender-local ID.
    pub id: u16,
    /// Argument.
    pub arg: u32,
    /// Bytes following the eight-byte command.
    pub body: Vec<u8>,
}
fn word(data: &[u8]) -> u32 {
    u32::from_le_bytes(data[..4].try_into().unwrap())
}
impl Message {
    /// Simple command.
    pub fn control(command: Command, id: u16, arg: u32) -> Self {
        Self {
            command,
            id,
            arg,
            body: vec![],
        }
    }
    /// OPEN including a terminated channel name.
    pub fn open(id: u16, name: &[u8]) -> Self {
        let mut body = name.to_vec();
        body.push(0);
        Self {
            command: Command::Open,
            id,
            arg: body.len() as u32,
            body,
        }
    }
    /// One advertisement with arbitrarily many remote intents.
    pub fn intents(id: u16, offers: &[(u32, u32)]) -> Self {
        let mut msg = Self::control(Command::Intent, id, offers.len() as u32);
        for &(size, key) in offers {
            msg.body.extend(size.to_le_bytes());
            msg.body.extend(key.to_le_bytes());
        }
        msg
    }
    /// A data fragment.
    pub fn data(id: u16, key: u32, start: bool, bytes: &[u8], left: u32) -> Self {
        let mut msg = Self::control(
            if start {
                Command::Data
            } else {
                Command::Continuation
            },
            id,
            key,
        );
        msg.body.extend((bytes.len() as u32).to_le_bytes());
        msg.body.extend(left.to_le_bytes());
        msg.body.extend(bytes);
        msg
    }
    /// Encoded, eight-byte aligned wire data.
    pub fn encode(&self) -> Vec<u8> {
        let mut b = (self.command as u16).to_le_bytes().to_vec();
        b.extend(self.id.to_le_bytes());
        b.extend(self.arg.to_le_bytes());
        b.extend(&self.body);
        b.resize(b.len().next_multiple_of(8), 0);
        b
    }
    fn decode(input: &[u8]) -> (Self, usize) {
        let command =
            Command::try_from(u16::from_le_bytes(input[..2].try_into().unwrap())).unwrap();
        let id = u16::from_le_bytes(input[2..4].try_into().unwrap());
        let arg = word(&input[4..]);
        let len = match command {
            Command::Open => arg as usize & 0xffff,
            Command::Intent => arg as usize * 8,
            Command::Data | Command::Continuation => 8 + word(&input[8..]) as usize,
            _ => 0,
        };
        let end = 8 + len;
        let next = end.next_multiple_of(8);
        assert!(input[end..next].iter().all(|&byte| byte == 0));
        (
            Self {
                command,
                id,
                arg,
                body: input[8..end].to_vec(),
            },
            next,
        )
    }
}
/// Ring view used by the remote.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Ring {
    pub(crate) tail: usize,
    pub(crate) data: usize,
    pub(crate) len: usize,
}
impl Ring {
    fn read(self, ram: &mut [u8]) -> Vec<Message> {
        let head = word(&ram[self.tail + 4..]) as usize;
        let tail = word(&ram[self.tail..]) as usize;
        assert!(head < self.len && tail < self.len);
        let available = (head + self.len - tail) % self.len;
        let bytes = (0..available)
            .map(|i| ram[self.data + (tail + i) % self.len])
            .collect::<Vec<_>>();
        let mut i = 0;
        let mut messages = vec![];
        while i < available {
            let (msg, k) = Message::decode(&bytes[i..]);
            messages.push(msg);
            i += k;
        }
        ram[self.tail..self.tail + 4].copy_from_slice(&(head as u32).to_le_bytes());
        messages
    }
    fn write(self, ram: &mut [u8], bytes: &[u8]) -> bool {
        let head = word(&ram[self.tail + 4..]) as usize;
        let tail = word(&ram[self.tail..]) as usize;
        let free = if tail > head {
            tail - head
        } else {
            self.len + tail - head
        };
        if bytes.len() + 8 > free {
            return false;
        }
        let mut cursor = head;
        for &v in bytes {
            ram[self.data + cursor] = v;
            cursor = (cursor + 1) % self.len;
        }
        ram[self.tail + 4..self.tail + 8].copy_from_slice(&(cursor as u32).to_le_bytes());
        true
    }
}
/// Per-peer protocol behavior.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Maximum echo fragment size.
    pub fragment: usize,
    /// Initial remote intent size, zero withholds initial credits.
    pub offer: u32,
    /// Support intent reuse.
    pub reuse: bool,
    /// Echo the complete datagram using an advertised receive intent.
    pub echo: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            fragment: 64,
            offer: 8192,
            reuse: true,
            echo: true,
        }
    }
}
type Responder = dyn FnMut(&mut Ctx, u16, &[u8]) -> Vec<Vec<u8>> + Send;

/// Replies and independent channel state.
pub struct Peer {
    responder: Option<Box<Responder>>,
    cfg: ModelConfig,
    reuse: bool,
    /// Do not drain outgoing messages until resumed.
    pub paused: bool,
    /// Drain and record, but do not generate automatic responses.
    pub silent: bool,
    /// Refuse remote receive intent requests.
    pub deny: bool,
    /// Every outgoing packet, in order.
    pub log: Vec<Message>,
    /// Complete datagrams from the application.
    pub received: Vec<(u16, Vec<u8>)>,
    /// Responses awaiting space or manual injection.
    pub queued: VecDeque<Vec<u8>>,
    credits: BTreeMap<(u16, u32), usize>,
    assembly: BTreeMap<(u16, u32), Vec<u8>>,
    in_use: BTreeMap<(u16, u32), usize>,
    echoes: VecDeque<(u16, Vec<u8>)>,
    next_id: u32,
}
impl Peer {
    /// Initialize a remote endpoint.
    pub fn new(cfg: ModelConfig) -> Self {
        assert!(cfg.fragment != 0);
        Self {
            cfg,
            responder: None,
            reuse: false,
            paused: false,
            silent: false,
            deny: false,
            log: vec![],
            received: vec![],
            queued: VecDeque::new(),
            credits: BTreeMap::new(),
            assembly: BTreeMap::new(),
            in_use: BTreeMap::new(),
            echoes: VecDeque::new(),
            next_id: 40,
        }
    }
    /// Install a protocol peer in place of echo. The callback receives
    /// the local channel ID and the complete reassembled payload. Replies
    /// go through the normal fragmentation and receive-credit path.
    pub fn respond_with(
        &mut self,
        mut f: impl FnMut(u16, &[u8]) -> Option<Vec<u8>> + Send + 'static,
    ) {
        self.respond_with_bus(move |_, id, bytes| f(id, bytes));
    }
    /// Install a protocol peer that can access the same DMA allocations
    /// as the host. The packet is fully reassembled and no FIFO slice is
    /// held across the callback. Service memory accesses use the supplied
    /// simulator context directly, without reentering the simulator.
    pub fn respond_with_bus(
        &mut self,
        mut f: impl FnMut(&mut Ctx, u16, &[u8]) -> Option<Vec<u8>> + Send + 'static,
    ) {
        self.responder = Some(Box::new(move |cx, id, bytes| {
            f(cx, id, bytes).into_iter().collect()
        }));
    }
    /// Deliver a response and any subsequent indications in order. Each
    /// datagram requires an advertised intent. Responses beyond the current
    /// credit window wait for RX_DONE_REUSE or a fresh advertisement.
    pub fn respond_many(&mut self, mut f: impl FnMut(u16, &[u8]) -> Vec<Vec<u8>> + Send + 'static) {
        self.responder = Some(Box::new(move |_, id, bytes| f(id, bytes)));
    }
    /// Behavior at construction.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Peer-side channel ID deliberately unrelated to the local ID.
    pub const fn remote_id(local: u16) -> u16 {
        local.wrapping_add(0x30)
    }
    /// Inject a reply or an unsolicited message.
    pub fn queue(&mut self, m: &Message) {
        self.queued.push_back(m.encode());
    }
    fn control(&mut self, command: Command, id: u16, arg: u32) {
        self.queue(&Message::control(command, id, arg));
    }
    fn offer(&mut self, id: u16, n: u32) {
        let key = self.next_id;
        self.next_id += 1;
        self.queue(&Message::intents(id, &[(n, key)]));
    }
    fn echo(&mut self, id: u16, bytes: &[u8], rpm: bool) {
        let key = if rpm {
            0
        } else {
            let Some((&(_, key), _)) = self
                .credits
                .iter()
                .find(|&(&(ch, _), &n)| ch == id && n >= bytes.len())
            else {
                self.echoes.push_back((id, bytes.to_vec()));
                return;
            };
            let capacity = self.credits.remove(&(id, key)).unwrap();
            self.in_use.insert((id, key), capacity);
            key
        };
        let mut left = bytes.len();
        for (i, chunk) in bytes.chunks(self.cfg.fragment).enumerate() {
            left -= chunk.len();
            self.queue(&Message::data(
                Self::remote_id(id),
                key,
                i == 0,
                chunk,
                left as u32,
            ));
        }
    }
    fn accept(&mut self, cx: &mut Ctx, msg: &Message, rpm: bool) {
        let id = msg.id;
        let peer = Self::remote_id(id);
        match msg.command {
            Command::Version => {
                let features = msg.arg & u32::from(self.cfg.reuse);
                self.reuse = features != 0;
                self.control(Command::VersionAck, 1, features);
            }
            Command::Open => {
                self.control(Command::OpenAck, id, 0);
                self.queue(&Message::open(peer, &msg.body[..msg.body.len() - 1]));
                if !rpm && self.cfg.offer != 0 {
                    self.offer(peer, self.cfg.offer);
                }
            }
            Command::Close => {
                self.control(Command::CloseAck, id, 0);
                self.control(Command::Close, peer, 0);
            }
            Command::Intent => {
                for pair in msg.body.as_chunks::<8>().0 {
                    self.credits
                        .insert((id, word(&pair[4..])), word(pair) as usize);
                }
            }
            Command::IntentRequest => {
                if !self.deny {
                    self.offer(peer, msg.arg);
                }
                self.control(Command::IntentRequestAck, peer, u32::from(!self.deny));
            }
            Command::Data | Command::Continuation => {
                let slot = (id, msg.arg);
                let data = self.assembly.entry(slot).or_default();
                assert_eq!(data.is_empty(), msg.command == Command::Data);
                data.extend(&msg.body[8..]);
                if word(&msg.body[4..]) == 0 {
                    let bytes = self.assembly.remove(&slot).unwrap();
                    if !rpm {
                        self.control(
                            if self.reuse {
                                Command::RxDoneReuse
                            } else {
                                Command::RxDone
                            },
                            peer,
                            msg.arg,
                        );
                    }
                    if let Some(f) = self.responder.as_mut() {
                        for reply in f(cx, id, &bytes) {
                            self.echo(id, &reply, rpm);
                        }
                    } else if self.cfg.echo {
                        self.echo(id, &bytes, rpm);
                    }
                    self.received.push((id, bytes));
                }
            }
            Command::Signals => self.control(Command::Signals, peer, msg.arg),
            Command::RxDone | Command::RxDoneReuse => {
                let key = (id, msg.arg);
                if let Some(n) = self.in_use.remove(&key)
                    && msg.command == Command::RxDoneReuse
                {
                    self.credits.insert(key, n);
                } else if msg.command == Command::RxDone {
                    self.credits.remove(&key);
                }
            }
            _ => (),
        }
        if matches!(msg.command, Command::RxDoneReuse | Command::Intent) {
            for _ in 0..self.echoes.len() {
                let (key, bytes) = self.echoes.pop_front().unwrap();
                self.echo(key, &bytes, false);
            }
        }
    }
    pub(crate) fn service(
        &mut self,
        cx: &mut Ctx,
        shared: Option<BusAddr>,
        window: &mut [u8],
        tx: Ring,
        rx: Ring,
    ) -> bool {
        let rpm = shared.is_none();
        let mut response = false;
        if !self.paused {
            let ram = memory(cx, shared, window);
            for msg in tx.read(ram) {
                if !self.silent {
                    if msg.command == Command::ReadNotify {
                        response = true;
                    }
                    self.accept(cx, &msg, rpm);
                }
                self.log.push(msg);
            }
        }
        let ram = memory(cx, shared, window);
        while let Some(msg) = self.queued.front() {
            if !rx.write(ram, msg) {
                break;
            }
            self.queued.pop_front();
            response = true;
        }
        response
    }
}

fn memory<'a>(cx: &'a mut Ctx, shared: Option<BusAddr>, window: &'a mut [u8]) -> &'a mut [u8] {
    match shared {
        Some(addr) => cx.bus().region_mut(addr),
        None => window,
    }
}
