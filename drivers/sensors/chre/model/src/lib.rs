//! Context hub peer with per-fragment loading, inventory, settings,
//! sessions, reliable delivery reports and programmable failure modes.
#![forbid(unsafe_code)]
use chre::{
    Code, Envelope, Message,
    wire::{
        App, Delivery, Directory, DumpResult, HubInfo, Load, LoadResult, Reason, Rpc, Sequence,
        SessionClosed, SessionDelivery, SocketResult, UnloadResult,
    },
};
use hw::Kind;
use ipc::Packet;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

type Result<T> = core::result::Result<T, Kind>;

/// One application in the synthetic inventory.
#[derive(Clone, Debug, Default)]
pub struct Application {
    /// Application version.
    pub version: u32,
    /// Declared permissions.
    pub permissions: u32,
    /// Protected system application.
    pub system: bool,
    /// RPC service directory.
    pub rpc: Vec<Rpc>,
    /// Binary received from the host.
    pub binary: Vec<u8>,
}
#[derive(Debug)]
struct Transfer {
    app: u64,
    transaction: u32,
    next: u32,
    total: usize,
    data: Application,
}
/// Hub policy.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Largest complete transport frame.
    pub mtu: usize,
    /// Maximum nanoapp payload advertised by the runtime.
    pub payload: u32,
    /// Advertise reliable delivery.
    pub reliable: bool,
    /// Initial backpressure attempts.
    pub busy: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            mtu: 1020,
            payload: 768,
            reliable: true,
            busy: 0,
        }
    }
}
/// Context hub state and programmable faults.
pub struct Model {
    /// Current policy.
    pub cfg: ModelConfig,
    /// Installed application IDs.
    pub apps: BTreeMap<u64, Application>,
    /// Connected legacy endpoint IDs.
    pub endpoints: BTreeSet<u16>,
    /// Open session IDs.
    pub sessions: BTreeSet<u16>,
    /// Open socket IDs.
    pub sockets: BTreeSet<i64>,
    /// Last published clock offset.
    pub clock: Option<i64>,
    /// Last published setting states.
    pub settings: BTreeMap<u8, bool>,
    /// Debug dump frames in order.
    pub debug: Vec<Vec<u8>>,
    /// Host packet history.
    pub sent: Vec<Vec<u8>>,
    /// Number of transport accesses.
    pub accesses: usize,
    /// Suppress all automatic responses.
    pub silent: bool,
    /// Drop this many reliable delivery statuses.
    pub drop_status: usize,
    /// Next delivery code, then success for subsequent traffic.
    pub status: Option<Code>,
    /// Reject a specific fragment number.
    pub reject: Option<u32>,
    /// Reject the next session open.
    pub reject_session: Option<Reason>,
    /// Replace the next dump count.
    pub dump_count: Option<u32>,
    transfer: Option<Transfer>,
    queue: VecDeque<Vec<u8>>,
    removal: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start with no active applications, endpoints or sessions.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            apps: BTreeMap::new(),
            endpoints: BTreeSet::new(),
            sessions: BTreeSet::new(),
            sockets: BTreeSet::new(),
            clock: None,
            settings: BTreeMap::new(),
            debug: vec![],
            sent: vec![],
            accesses: 0,
            silent: false,
            drop_status: 0,
            status: None,
            reject: None,
            reject_session: None,
            dump_count: None,
            transfer: None,
            queue: VecDeque::new(),
            removal: None,
        }
    }
    /// Remove on the given one-based packet access.
    pub fn vanish_at(&mut self, at: usize) {
        self.removal = Some(at);
    }
    /// Enqueue a raw datagram.
    pub fn raw(&mut self, data: &[u8]) {
        self.queue.push_back(data.to_vec());
    }
    /// Enqueue a hub-generated message.
    pub fn inject(&mut self, client: u16, message: Message<'_>) -> Result<()> {
        self.queue.push_back(encode(self.cfg.mtu, client, message)?);
        Ok(())
    }
    /// Inspect a published host packet.
    pub fn request(&self, index: usize) -> Envelope<'_> {
        Envelope::parse(&self.sent[index]).unwrap()
    }
    fn access(&mut self) -> Result<()> {
        self.accesses += 1;
        if self.removal.is_some_and(|at| self.accesses >= at) {
            Err(Kind::Gone)
        } else {
            Ok(())
        }
    }
    fn fragment(&mut self, r: Load<'_>) -> bool {
        if self.reject == Some(r.fragment) {
            self.transfer = None;
            return false;
        }
        if r.fragment == 0 {
            self.transfer = None;
            let binary = if let Some(name) = r.file {
                name.to_bytes()
            } else {
                r.binary
            };
            self.apps.insert(
                r.app,
                Application {
                    version: r.version,
                    binary: binary.to_vec(),
                    ..Application::default()
                },
            );
            return true;
        }
        if r.fragment == 1 {
            self.transfer = Some(Transfer {
                app: r.app,
                transaction: r.transaction,
                next: 1,
                total: r.total as usize,
                data: Application {
                    version: r.version,
                    ..Application::default()
                },
            });
        }
        let Some(current) = &mut self.transfer else {
            return false;
        };
        if current.transaction != r.transaction
            || current.next != r.fragment
            || current.app != r.app
            || r.binary.is_empty()
            || r.binary.len() > current.total - current.data.binary.len()
        {
            return false;
        }
        current.data.binary.extend_from_slice(r.binary);
        if current.data.binary.len() == current.total {
            let job = self.transfer.take().unwrap();
            self.apps.insert(job.app, job.data);
        } else {
            current.next += 1;
        }
        true
    }
    fn delivery(&mut self, client: u16, session: Option<u16>, sequence: u32) -> Result<()> {
        if self.drop_status != 0 {
            self.drop_status -= 1;
            return Ok(());
        }
        let delivery = Delivery {
            sequence,
            code: self.status.take().unwrap_or(Code::OK),
        };
        if let Some(id) = session {
            self.inject(
                client,
                Message::SessionDelivery(SessionDelivery { id, delivery }),
            )
        } else {
            self.inject(0, Message::Delivery(delivery))
        }
    }
    fn process(&mut self, envelope: Envelope<'_>) -> Result<()> {
        let client = envelope.client;
        match envelope.message {
            Message::QueryHub => self.inject(
                client,
                Message::Hub(HubInfo {
                    name: Some(c"Example runtime"),
                    vendor: Some(c"Example"),
                    toolchain: Some(c"Toolchain"),
                    platform_id: 19,
                    version: 0x010a_0002,
                    max_message: self.cfg.payload,
                    reliable: self.cfg.reliable,
                    ..HubInfo::default()
                }),
            )?,
            Message::ListApps => {
                let apps = self
                    .apps
                    .iter()
                    .map(|(&id, app)| App {
                        id,
                        version: app.version,
                        enabled: true,
                        system: app.system,
                        permissions: app.permissions,
                        rpc: Sequence::new(&app.rpc),
                    })
                    .collect::<Vec<_>>();
                self.queue.push_back(encode(
                    self.cfg.mtu,
                    client,
                    Message::Apps(Sequence::new(&apps)),
                )?);
            }
            Message::Load(r) => {
                let success = self.fragment(r);
                self.inject(
                    client,
                    Message::Loaded(LoadResult {
                        transaction: r.transaction,
                        fragment: r.fragment,
                        success,
                    }),
                )?;
            }
            Message::Unload(r) => {
                let allowed = self
                    .apps
                    .get(&r.app)
                    .is_some_and(|a| !a.system || r.allow_system);
                if allowed {
                    self.apps.remove(&r.app);
                }
                self.inject(
                    client,
                    Message::Unloaded(UnloadResult {
                        transaction: r.transaction,
                        success: allowed,
                    }),
                )?;
            }
            Message::Pulse => self.inject(0, Message::PulseResponse)?,
            Message::SelfTest => self.inject(client, Message::Tested(true))?,
            Message::Dump => {
                for data in &self.debug {
                    self.queue
                        .push_back(encode(self.cfg.mtu, client, Message::DumpData(data))?);
                }
                let count = self.dump_count.take().unwrap_or(self.debug.len() as u32);
                self.inject(
                    client,
                    Message::DumpResult(DumpResult {
                        success: true,
                        count,
                    }),
                )?;
            }
            Message::Setting(c) => {
                self.settings.insert(c.setting.0, c.enabled);
            }
            Message::Connected(c) => {
                self.endpoints.insert(c.endpoint);
            }
            Message::Disconnected(id) => {
                self.endpoints.remove(&id);
            }
            Message::Time(offset) => self.clock = Some(offset),
            Message::Nanoapp(n) if n.reliable => self.delivery(client, None, n.sequence)?,
            Message::OpenSocket(socket) => {
                let status = u8::from(!self.sockets.insert(socket.id));
                self.inject(
                    client,
                    Message::SocketResult(SocketResult {
                        id: socket.id,
                        status,
                        reason: None,
                    }),
                )?;
            }
            Message::SocketClosed(id) => {
                self.sockets.remove(&id);
            }
            Message::Discover => self.inject(
                client,
                Message::Directory(Directory {
                    hubs: Sequence::default(),
                    endpoints: Sequence::default(),
                }),
            )?,
            Message::OpenSession(r) => {
                let rejection = self.reject_session.take();
                if let Some(reason) = rejection {
                    self.inject(
                        client,
                        Message::SessionClosed(SessionClosed { id: r.id, reason }),
                    )?;
                } else {
                    self.sessions.insert(r.id);
                    self.inject(client, Message::SessionOpened(r.id))?;
                }
            }
            Message::SessionOpened(id) => {
                self.sessions.insert(id);
            }
            Message::SessionClosed(r) => {
                self.sessions.remove(&r.id);
            }
            Message::SessionMessage(m) if m.reliable() => {
                if self.sessions.contains(&m.id) {
                    self.delivery(client, Some(m.id), m.sequence)?;
                } else {
                    self.inject(
                        client,
                        Message::SessionClosed(SessionClosed {
                            id: m.id,
                            reason: Reason::INVALID,
                        }),
                    )?;
                }
            }
            _ => {}
        }
        Ok(())
    }
}
fn encode(mtu: usize, client: u16, message: Message<'_>) -> Result<Vec<u8>> {
    let mut data = vec![0; mtu];
    let size = Envelope { client, message }
        .encode(&mut data)
        .map_err(|e| e.kind())?;
    data.truncate(size);
    Ok(data)
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.access()?;
        if self.cfg.busy != 0 {
            self.cfg.busy -= 1;
            return Ok(false);
        }
        if bytes.len() > self.cfg.mtu {
            return Err(Kind::Invalid);
        }
        let packet = Envelope::parse(bytes).map_err(|e| e.kind())?;
        self.sent.push(bytes.to_vec());
        if !self.silent {
            self.process(packet)?;
        }
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>> {
        self.access()?;
        let Some(frame) = self.queue.front() else {
            return Ok(None);
        };
        let n = frame.len();
        dst.get_mut(..n)
            .ok_or(Kind::Invalid)?
            .copy_from_slice(frame);
        self.queue.pop_front();
        Ok(Some(n))
    }
}
